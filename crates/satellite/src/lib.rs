//! Satellite links worked out from real or generated orbits.
//!
//! A packet travels drone → satellite → operator's gateway → ground station, or the reverse.
//! Between two drones it goes up from one, through the gateway, and up again to the other.
mod sky;
pub use sky::Sky;

use anyhow::Result;
use chrono::Timelike;
use dm_config::{Handover, Loaded, SatelliteCfg};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::rng::Rng;
use dm_core::{from_secs, secs, Delivery, Loss, NodeId, NodeState, Reason, Satellite, SatelliteView, Step, Time, Traffic, World, GROUND, SECOND};
use std::collections::HashMap;
use std::sync::Arc;

const LIGHT: f64 = 299_792_458.0;
const UPDATE_EVERY: Time = SECOND / 2;

/// Distance in metres and angle above the horizon in degrees.
pub fn look(from: Geo, sat: Vec3) -> (f64, f64) {
    let d = sat - from.ecef();
    let r = d.norm();
    (r, (d.dot(from.up()) / r).clamp(-1.0, 1.0).asin().to_degrees())
}

/// Direction to a satellite as north, east and down.
fn direction(from: Geo, sat: Vec3) -> Vec3 {
    let d = sat - from.ecef();
    let d = d * (1.0 / d.norm());
    let (sp, cp) = from.lat_deg.to_radians().sin_cos();
    let (sl, cl) = from.lon_deg.to_radians().sin_cos();
    v3(d.dot(v3(-sp * cl, -sp * sl, cp)), d.dot(v3(-sl, cl, 0.0)), -d.dot(from.up()))
}

/// Share of the clear-sky data rate left when it rains.
pub fn rain_factor(mm_h: f64, ghz: f64, elevation_deg: f64) -> f64 {
    if mm_h <= 0.0 || ghz < 4.0 {
        return 1.0;
    }
    // Loss per km at 12 GHz from ITU-R P.838, scaled by frequency squared. Rain is taken to
    // fill the lowest 3 km, and the slanted path through it is capped at 10 km.
    let per_km = 0.0239 * mm_h.powf(1.18) * (ghz / 12.0).powi(2);
    let db = per_km * (3.0 / elevation_deg.to_radians().sin().max(0.1)).min(10.0);
    // An assumed 12 dB of signal above noise on a clear day.
    let rate = |snr_db: f64| (1.0 + 10f64.powf(snr_db / 10.0)).log2();
    rate(12.0 - db) / rate(12.0)
}

struct Serving {
    index: usize,
    view: SatelliteView,
    rain: f64,
}

/// Interruptions for one drone.
#[derive(Default)]
struct Breaks {
    gap_until: Time,
    next_beam: Time,
    next_outage: Time,
}

/// One queue: when it empties, and how much may wait.
#[derive(Clone, Copy, Default)]
struct Queue {
    free: Time,
}

impl Queue {
    /// Returns when the packet has been sent, or `None` if there is no room.
    fn push(&mut self, at: Time, bytes: u16, kbps: f64, limit_kb: f64) -> Option<Time> {
        let waiting_kb = secs(self.free.saturating_sub(at)) * kbps / 8.0;
        if waiting_kb > limit_kb {
            return None;
        }
        self.free = self.free.max(at) + (bytes as f64 * 8.0 / kbps * 1e6) as Time;
        Some(self.free)
    }
}

pub struct OrbitLinks {
    c: SatelliteCfg,
    sky: Sky,
    world: Arc<dyn World>,
    site: Geo,
    gateway: Geo,
    rng: Rng,
    next_update: Time,
    cycle: i64,
    /// Seconds from the last scheduled change to time zero.
    phase_s: f64,
    /// Local solar hour at time zero.
    hour: f64,
    wander: f64,
    load: f64,
    serving: HashMap<NodeId, Serving>,
    breaks: HashMap<NodeId, Breaks>,
    /// Drone and direction (true = from the drone).
    queues: HashMap<(NodeId, bool), Queue>,
    shared: [Queue; 2],
    /// Keeps each stream in order. Real links do not reorder packets.
    last_out: HashMap<(NodeId, NodeId), Time>,
    flying: Vec<Delivery>,
    changes: Vec<(Time, NodeId, String)>,
}

impl OrbitLinks {
    pub fn new(l: &Loaded, world: Arc<dyn World>) -> Result<OrbitLinks> {
        let (c, s) = (l.scenario.satellite.clone(), &l.scenario.site);
        let sky = Sky::new(l)?;
        let t = sky.start.time();
        let day_s = t.num_seconds_from_midnight() as f64 + t.nanosecond() as f64 * 1e-9;
        Ok(OrbitLinks {
            site: Geo { lat_deg: s.latitude, lon_deg: s.longitude, alt_m: s.altitude_m },
            gateway: Geo { lat_deg: c.gateway[0], lon_deg: c.gateway[1], alt_m: 0.0 },
            rng: Rng::new(l.scenario.seed, 200),
            next_update: 0,
            cycle: i64::MIN,
            phase_s: (day_s - c.schedule_offset_s).rem_euclid(c.schedule_s),
            hour: (day_s / 3600.0 + s.longitude / 15.0).rem_euclid(24.0),
            wander: 0.0,
            load: 0.0,
            serving: HashMap::new(),
            breaks: HashMap::new(),
            queues: HashMap::new(),
            shared: Default::default(),
            last_out: HashMap::new(),
            flying: vec![],
            changes: vec![],
            sky,
            world,
            c,
        })
    }

    pub fn sky(&self) -> &Sky {
        &self.sky
    }

    /// Every satellite above the horizon limit from one place, for drawing: name, direction as
    /// azimuth and elevation in degrees, whether something hides it, and whether it is in use.
    pub fn above(&self, at: &[Option<Vec3>], node: &NodeState) -> Vec<(String, f64, f64, bool, bool)> {
        let here = self.site.offset(node.pos);
        let used = self.serving.get(&node.id).map(|s| s.index);
        at.iter()
            .enumerate()
            .filter_map(|(i, p)| {
                let p = (*p)?;
                let up = look(here, p).1;
                if up < self.c.min_elevation_deg {
                    return None;
                }
                let d = direction(here, p);
                let hidden = self.world.sky_blocked(node.pos, d);
                Some((self.sky.name(i).to_string(), d.y.atan2(d.x).to_degrees().rem_euclid(360.0), up, hidden, Some(i) == used))
            })
            .collect()
    }

    /// Satellite changes since the last call: time, drone and new satellite.
    pub fn take_changes(&mut self) -> Vec<(Time, NodeId, String)> {
        std::mem::take(&mut self.changes)
    }

    fn exponential(&mut self, mean_s: f64) -> Time {
        from_secs(-(1.0 - self.rng.uniform()).ln() * mean_s)
    }

    /// Share of the area's capacity used by other people.
    fn update_load(&mut self, now: Time, dt_s: f64) {
        let g = &self.c.congestion;
        let hour = self.hour + secs(now) / 3600.0;
        let daily = if g.daily_pattern { 0.6 + 0.4 * ((hour - 20.0) / 24.0 * std::f64::consts::TAU).cos() } else { 1.0 };
        // Wanders over about a minute.
        let keep = (-dt_s / 60.0).exp();
        self.wander = self.wander * keep + self.rng.normal() * g.variation * (1.0 - keep * keep).sqrt();
        self.load = (g.background_load * daily + self.wander).clamp(0.0, 0.99);
    }

    fn update(&mut self, now: Time, nodes: &[NodeState], scheduled: bool) {
        let min = self.c.min_elevation_deg;
        let at = self.sky.positions(now);
        let down: Vec<(usize, f64)> = at
            .iter()
            .enumerate()
            .filter_map(|(i, p)| {
                let (r, up) = look(self.gateway, (*p)?);
                (up >= min).then_some((i, r))
            })
            .collect();
        let usable: Vec<(usize, Vec3, f64)> = if self.c.cross_links {
            let far = self.sky.distances(&at, &down);
            (0..at.len()).filter(|&i| far[i].is_finite()).filter_map(|i| Some((i, at[i]?, far[i]))).collect()
        } else {
            down.iter().filter_map(|&(i, r)| Some((i, at[i]?, r))).collect()
        };
        for n in nodes.iter().filter(|n| n.id != GROUND) {
            let here = self.site.offset(n.pos);
            let seen: Vec<_> = usable
                .iter()
                .filter(|_| n.satellite_on)
                .map(|&(i, p, down)| (i, p, look(here, p), down))
                .filter(|(_, p, (_, up), _)| *up >= min && !self.world.sky_blocked(n.pos, direction(here, *p)))
                .collect();
            let before = self.serving.get(&n.id).map(|s| s.index);
            let highest = || seen.iter().max_by(|a, b| a.2 .1.total_cmp(&b.2 .1));
            let same = seen.iter().find(|s| Some(s.0) == before);
            let pick = if self.c.handover == Handover::Scheduled && (scheduled || same.is_none()) {
                // The operator's choice is not published. Measurements show that high satellites
                // are preferred but not always chosen.
                let total: f64 = seen.iter().map(|s| (s.2 .1 - min + 1.0).powi(2)).sum();
                let mut x = self.rng.uniform() * total;
                seen.iter().find(|s| {
                    x -= (s.2 .1 - min + 1.0).powi(2);
                    x <= 0.0
                })
            } else {
                same.or_else(highest)
            };
            let gap = now + from_secs(self.c.handover_ms / 1000.0);
            let Some(&(index, _, (range, up), down)) = pick else {
                if self.serving.remove(&n.id).is_some() {
                    self.changes.push((now, n.id, "none".into()));
                }
                continue;
            };
            let b = self.breaks.entry(n.id).or_default();
            if before != Some(index) {
                self.changes.push((now, n.id, self.sky.name(index).to_string()));
            }
            // A scheduled change interrupts service even if the satellite stays the same.
            if before.is_some() && (before != Some(index) || scheduled) {
                b.gap_until = b.gap_until.max(gap);
            }
            let view = SatelliteView {
                name: self.sky.name(index).to_string(),
                elevation_deg: up,
                delay_ms: (range + down) / LIGHT * 1000.0 + self.c.processing_ms,
            };
            let rain = rain_factor(self.c.rain_mm_h, self.c.frequency_ghz, up);
            self.serving.insert(n.id, Serving { index, view, rain });
        }
        self.update_breaks(now, nodes);
    }

    fn update_breaks(&mut self, now: Time, nodes: &[NodeState]) {
        let (beam_s, every_s, length_s) = (self.c.beam_change_s, self.c.outage_every_s, self.c.outage_s);
        for n in nodes.iter().filter(|n| n.id != GROUND) {
            let mut b = self.breaks.remove(&n.id).unwrap_or_default();
            if beam_s > 0.0 && now >= b.next_beam {
                if b.next_beam > 0 {
                    b.gap_until = b.gap_until.max(now + from_secs(self.c.handover_ms / 1000.0));
                }
                b.next_beam = now + self.exponential(beam_s).max(1);
            }
            if every_s > 0.0 && now >= b.next_outage {
                if b.next_outage > 0 {
                    let length = length_s * (0.6 + 0.8 * self.rng.uniform());
                    b.gap_until = b.gap_until.max(now + from_secs(length));
                    self.changes.push((now, n.id, format!("outage of {length:.0} s")));
                }
                b.next_outage = now + self.exponential(every_s).max(1);
            }
            self.breaks.insert(n.id, b);
        }
    }

    /// Extra delay around scheduled changes.
    fn spike(&mut self, t: Time) -> f64 {
        if self.c.handover != Handover::Scheduled || self.c.spike_ms == 0.0 {
            return 0.0;
        }
        let into = (self.phase_s + secs(t)).rem_euclid(self.c.schedule_s) * 1000.0;
        let near = into < self.c.spike_after_ms || self.c.schedule_s * 1000.0 - into < self.c.spike_before_ms;
        if near { self.c.spike_ms * self.rng.uniform() } else { 0.0 }
    }

    /// Carry a packet over one drone's link. Returns when it gets to the other side.
    fn cross(&mut self, drone: NodeId, up: bool, at: Time, bytes: u16) -> Result<Time, Reason> {
        let Some(s) = self.serving.get(&drone).filter(|s| s.rain > 0.1) else { return Err(Reason::NoSatellite) };
        let (rain, delay) = (s.rain, s.view.delay_ms);
        let rate = if up || self.c.down_kbps == 0.0 { self.c.rate_kbps } else { self.c.down_kbps };
        let limit = self.c.congestion.queue_kb;
        let ready = at.max(self.breaks.get(&drone).map_or(0, |b| b.gap_until));
        // Data that arrives during a gap still has to fit in the queue.
        let q = self.queues.entry((drone, up)).or_default();
        if ready > at && q.free < ready {
            q.free = ready;
        }
        let mut t = if q.free > at && ready > at {
            // Only the part beyond the gap is data.
            q.push(ready, bytes, rate * rain, limit)
        } else {
            q.push(at, bytes, rate * rain, limit)
        }
        .ok_or(Reason::QueueFull)?;
        let total = self.c.congestion.capacity_kbps;
        if total > 0.0 {
            t = self.shared[up as usize].push(t, bytes, total * (1.0 - self.load), limit).ok_or(Reason::QueueFull)?;
        }
        let jitter = if self.c.jitter_ms > 0.0 { (self.rng.normal() * self.c.jitter_ms).abs() } else { 0.0 };
        let extra = jitter + self.spike(t);
        Ok(t + ((delay + extra) * 1e6) as Time)
    }
}

impl Satellite for OrbitLinks {
    fn name(&self) -> &str {
        "orbits"
    }

    fn advance(&mut self, s: &Step) -> Result<Traffic> {
        let cycle = ((self.phase_s + secs(s.until)) / self.c.schedule_s).floor() as i64;
        let scheduled = self.c.handover == Handover::Scheduled && cycle != self.cycle;
        if s.until >= self.next_update || scheduled {
            self.update_load(s.until, secs(UPDATE_EVERY));
            self.update(s.until, s.nodes, scheduled);
            self.next_update = s.until + UPDATE_EVERY;
            self.cycle = cycle;
        }
        let mut out = Traffic::default();
        for p in s.send {
            let lost = self.rng.uniform() < self.c.loss;
            // Events act at once; the orbit update above runs only twice a second.
            let on = |id: NodeId| id == GROUND || s.nodes.iter().any(|n| n.id == id && n.satellite_on);
            let mut result = if !on(p.src) || !on(p.dst) {
                Err(Reason::NoSatellite)
            } else if lost {
                Err(Reason::Random)
            } else {
                Ok(p.sent)
            };
            if p.src != GROUND {
                result = result.and_then(|t| self.cross(p.src, true, t, p.bytes));
            }
            if p.dst != GROUND {
                result = result.and_then(|t| self.cross(p.dst, false, t, p.bytes));
            }
            match result {
                Ok(at) => {
                    let last = self.last_out.entry((p.src, p.dst)).or_insert(0);
                    *last = at.max(*last);
                    self.flying.push(Delivery { id: p.id, at: *last, to: p.dst, relays: vec![] });
                }
                Err(reason) => out.lost.push(Loss { id: p.id, reason, node: p.src }),
            }
        }
        let (mut done, rest): (Vec<_>, Vec<_>) = self.flying.drain(..).partition(|d| d.at <= s.until);
        self.flying = rest;
        done.sort_by_key(|d| (d.at, d.id));
        out.delivered = done;
        Ok(out)
    }

    fn view(&self, node: NodeId) -> Option<SatelliteView> {
        self.serving.get(&node).filter(|s| s.rain > 0.1).map(|s| s.view.clone())
    }
}

#[cfg(test)]
mod tests;
