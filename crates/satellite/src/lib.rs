//! Satellite links worked out from real or generated orbits.
//!
//! A packet travels drone → satellite → operator's gateway → ground station, or the reverse.
//! Both the drone and the gateway must see the same satellite.
use anyhow::{ensure, Context, Result};
use chrono::{DateTime, NaiveDateTime, TimeDelta};
use dm_config::{Loaded, SatelliteCfg};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::rng::Rng;
use dm_core::{from_secs, secs, Delivery, NodeId, NodeState, PacketMeta, Satellite, SatelliteView, Time, GROUND, SECOND};
use std::collections::HashMap;
use std::f64::consts::TAU;

const LIGHT: f64 = 299_792_458.0;
const MU: f64 = 3.986_004_418e14;
const EARTH_MEAN: f64 = 6_371_000.0;

enum Orbits {
    Tle(Vec<(String, sgp4::Elements, sgp4::Constants)>),
    /// name, tilt of the plane, starting longitude, starting angle; one radius and speed for all
    Circular { sats: Vec<(String, f64, f64)>, radius: f64, speed: f64, tilt: f64 },
}

pub struct Sky {
    orbits: Orbits,
    start: NaiveDateTime,
}

impl Sky {
    pub fn new(l: &Loaded) -> Result<Sky> {
        let c = &l.scenario.satellite;
        let start = DateTime::parse_from_rfc3339(&c.start_utc)?.naive_utc();
        if let Some(file) = &c.orbits {
            let path = l.file(file);
            let text = std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))?;
            return Sky::from_tle(&text, start).with_context(|| format!("in {}", path.display()));
        }
        let k = &c.constellation;
        let (p, s) = (k.planes as f64, k.satellites_per_plane as f64);
        let sats = (0..k.planes)
            .flat_map(|i| (0..k.satellites_per_plane).map(move |j| (i, j)))
            .map(|(i, j)| {
                let node = TAU * i as f64 / p;
                let angle = TAU * (j as f64 / s + k.phasing as f64 * i as f64 / (p * s));
                (format!("P{:02}-S{:02}", i + 1, j + 1), node, angle)
            })
            .collect();
        let radius = EARTH_MEAN + k.altitude_km * 1000.0;
        Ok(Sky {
            orbits: Orbits::Circular { sats, radius, speed: (MU / radius.powi(3)).sqrt(), tilt: k.inclination_deg.to_radians() },
            start,
        })
    }

    pub fn from_tle(text: &str, start: NaiveDateTime) -> Result<Sky> {
        // Works with or without name lines, and with Windows line endings.
        let (mut name, mut first, mut sats) = (None, None, vec![]);
        for line in text.lines().map(str::trim_end).filter(|l| !l.is_empty()) {
            if line.starts_with("1 ") && line.len() >= 68 {
                first = Some(line);
            } else if let (true, Some(one)) = (line.starts_with("2 ") && line.len() >= 68, first) {
                let e = sgp4::Elements::from_tle(None, one.as_bytes(), line.as_bytes())
                    .map_err(|e| anyhow::anyhow!("bad orbit data near `{line}`: {e}"))?;
                let k = sgp4::Constants::from_elements(&e).map_err(|e| anyhow::anyhow!("bad orbit near `{line}`: {e}"))?;
                sats.push((name.take().unwrap_or_else(|| e.norad_id.to_string()), e, k));
                first = None;
            } else {
                name = Some(line.trim_start_matches("0 ").trim().to_string());
            }
        }
        ensure!(!sats.is_empty(), "no two-line orbit data found");
        Ok(Sky { orbits: Orbits::Tle(sats), start })
    }

    pub fn len(&self) -> usize {
        match &self.orbits {
            Orbits::Tle(s) => s.len(),
            Orbits::Circular { sats, .. } => sats.len(),
        }
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn sat_name(&self, i: usize) -> &str {
        match &self.orbits {
            Orbits::Tle(s) => &s[i].0,
            Orbits::Circular { sats, .. } => &sats[i].0,
        }
    }

    /// Every satellite's Earth-fixed position in metres. `None` where the orbit data has expired.
    pub fn positions(&self, t: Time) -> Vec<Option<Vec3>> {
        let now = self.start + TimeDelta::nanoseconds(t as i64);
        let (s, c) = sgp4::iau_epoch_to_sidereal_time(sgp4::julian_years_since_j2000(&now)).sin_cos();
        let fixed = |v: Vec3| v3(c * v.x + s * v.y, -s * v.x + c * v.y, v.z);
        match &self.orbits {
            Orbits::Tle(sats) => sats
                .iter()
                .map(|(_, e, k)| {
                    let m = e.datetime_to_minutes_since_epoch(&now).ok()?;
                    let p = k.propagate(m).ok()?.position;
                    Some(fixed(v3(p[0], p[1], p[2]) * 1000.0)).filter(|p| p.is_finite())
                })
                .collect(),
            Orbits::Circular { sats, radius, speed, tilt } => {
                let (st, ct) = tilt.sin_cos();
                sats.iter()
                    .map(|(_, node, angle)| {
                        let (su, cu) = (angle + speed * secs(t)).sin_cos();
                        let (sn, cn) = node.sin_cos();
                        Some(fixed(v3(cn * cu - sn * su * ct, sn * cu + cn * su * ct, su * st) * *radius))
                    })
                    .collect()
            }
        }
    }
}

/// Distance in metres and angle above the horizon in degrees.
pub fn look(from: Geo, sat: Vec3) -> (f64, f64) {
    let d = sat - from.ecef();
    let r = d.norm();
    (r, (d.dot(from.up()) / r).clamp(-1.0, 1.0).asin().to_degrees())
}

struct Serving {
    index: usize,
    view: SatelliteView,
    /// No service until this time, while changing satellite.
    gap_until: Time,
}

pub struct OrbitLinks {
    c: SatelliteCfg,
    sky: Sky,
    site: Geo,
    gateway: Geo,
    rng: Rng,
    next_update: Time,
    serving: HashMap<NodeId, Serving>,
    /// Drone and direction (true = from the drone) to when that link is next free.
    busy_until: HashMap<(NodeId, bool), Time>,
    flying: Vec<Delivery>,
}

const UPDATE_EVERY: Time = SECOND / 2;

impl OrbitLinks {
    pub fn new(l: &Loaded) -> Result<OrbitLinks> {
        let (c, s) = (l.scenario.satellite.clone(), &l.scenario.site);
        Ok(OrbitLinks {
            sky: Sky::new(l)?,
            site: Geo { lat_deg: s.latitude, lon_deg: s.longitude, alt_m: s.altitude_m },
            gateway: Geo { lat_deg: c.gateway[0], lon_deg: c.gateway[1], alt_m: 0.0 },
            rng: Rng::new(l.scenario.seed, 200),
            next_update: 0,
            serving: HashMap::new(),
            busy_until: HashMap::new(),
            flying: vec![],
            c,
        })
    }

    fn update(&mut self, now: Time, nodes: &[NodeState]) {
        let min = self.c.min_elevation_deg;
        let usable: Vec<(usize, Vec3, f64)> = self
            .sky
            .positions(now)
            .into_iter()
            .enumerate()
            .filter_map(|(i, p)| {
                let p = p?;
                let (r, up) = look(self.gateway, p);
                (up >= min).then_some((i, p, r))
            })
            .collect();
        for n in nodes.iter().filter(|n| n.id != GROUND) {
            let here = self.site.offset(n.pos);
            let seen: Vec<_> = usable
                .iter()
                .map(|&(i, p, down)| (i, look(here, p), down))
                .filter(|(_, (_, up), _)| *up >= min && n.satellite_on)
                .collect();
            let before = self.serving.get(&n.id);
            // Keep the current satellite while it is usable, then take the highest one.
            let pick = seen
                .iter()
                .find(|s| before.is_some_and(|b| b.index == s.0))
                .or_else(|| seen.iter().max_by(|a, b| a.1 .1.total_cmp(&b.1 .1)));
            match pick {
                None => {
                    self.serving.remove(&n.id);
                }
                Some(&(index, (range, up), down)) => {
                    let gap_until = match before {
                        Some(b) if b.index == index => b.gap_until,
                        Some(_) => now + from_secs(self.c.handover_ms / 1000.0),
                        None => now,
                    };
                    let view = SatelliteView {
                        name: self.sky.sat_name(index).to_string(),
                        elevation_deg: up,
                        delay_ms: (range + down) / LIGHT * 1000.0 + self.c.processing_ms,
                    };
                    self.serving.insert(n.id, Serving { index, view, gap_until });
                }
            }
        }
    }
}

impl Satellite for OrbitLinks {
    fn name(&self) -> &str {
        "orbits"
    }

    fn advance(&mut self, until: Time, nodes: &[NodeState], send: &[PacketMeta]) -> Result<Vec<Delivery>> {
        if until >= self.next_update {
            self.update(until, nodes);
            self.next_update = until + UPDATE_EVERY;
        }
        for p in send {
            let up = p.dst == GROUND;
            let drone = if up { p.src } else { p.dst };
            let lost = self.rng.uniform() < self.c.loss;
            // Events act at once; the orbit update above runs only twice a second.
            let on = nodes.iter().any(|n| n.id == drone && n.satellite_on);
            let Some(s) = self.serving.get(&drone).filter(|_| on && !lost) else { continue };
            let free = self.busy_until.entry((drone, up)).or_insert(0);
            let sent = p.sent.max(*free).max(s.gap_until) + (p.bytes as f64 * 8.0 / self.c.rate_kbps * 1e6) as Time;
            *free = sent;
            self.flying.push(Delivery { id: p.id, at: sent + (s.view.delay_ms * 1e6) as Time, relays: vec![] });
        }
        let (mut done, rest): (Vec<_>, Vec<_>) = self.flying.drain(..).partition(|d| d.at <= until);
        self.flying = rest;
        done.sort_by_key(|d| (d.at, d.id));
        Ok(done)
    }

    fn view(&self, node: NodeId) -> Option<SatelliteView> {
        self.serving.get(&node).map(|s| s.view.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Compared with Skyfield, an independent satellite tracker (see scripts/satellite_check.py).
    #[test]
    fn matches_skyfield() {
        let tle = include_str!("../testdata/check.tle");
        let site = Geo { lat_deg: -35.363262, lon_deg: 149.165237, alt_m: 584.0 };
        let mut n = 0;
        for line in include_str!("../testdata/skyfield.csv").lines().skip(1) {
            let f: Vec<&str> = line.split(',').collect();
            let start = DateTime::parse_from_rfc3339(f[1]).unwrap().naive_utc();
            let sky = Sky::from_tle(tle, start).unwrap();
            let i = (0..sky.len()).find(|&i| sky.sat_name(i) == f[0]).unwrap();
            let (range, up) = look(site, sky.positions(0)[i].unwrap());
            let (want_up, want_km): (f64, f64) = (f[2].parse().unwrap(), f[3].parse().unwrap());
            assert!((up - want_up).abs() < 0.05, "{line}: elevation {up}");
            assert!((range / 1000.0 - want_km).abs() < 1.0, "{line}: range {range}");
            n += 1;
        }
        assert!(n >= 10);
    }

    fn links(extra: &str) -> OrbitLinks {
        let text = format!("schema=1\n[[vehicles]]\nkind='path'\nroute=[[1,1,9]]\n[satellite]\nenabled=true\nloss=0.0\n{extra}");
        OrbitLinks::new(&Loaded { scenario: dm_config::parse(&text, &[]).unwrap(), dir: ".".into() }).unwrap()
    }
    fn nodes(on: bool) -> [NodeState; 2] {
        [0, 1].map(|id| NodeState { id, pos: Vec3::ZERO, vel: Vec3::ZERO, antenna: v3(0.0, 0.0, -1.0), radio_on: true, satellite_on: on })
    }

    #[test]
    fn delay_is_distance_over_light_speed() {
        let mut s = links("processing_ms = 0.0");
        s.advance(1, &nodes(true), &[]).unwrap();
        let v = s.view(1).expect("a dense constellation always has cover");
        // Up and down at 550 km: from 3.7 ms overhead to about 7.6 ms at 25 degrees.
        assert!(v.delay_ms > 3.6 && v.delay_ms < 7.8, "{v:?}");
        let p = PacketMeta { id: 9, src: 1, dst: 0, bytes: 125, sent: 1 };
        assert!(s.advance(2_000_000, &nodes(true), &[p]).unwrap().is_empty());
        let d = s.advance(20_000_000, &nodes(true), &[]).unwrap();
        let want = 1.0 + v.delay_ms; // 125 bytes at 1000 kbit/s takes 1 ms
        assert!((d[0].at as f64 / 1e6 - want).abs() < 0.01);
    }
    #[test]
    fn switched_off_means_lost() {
        let mut s = links("");
        s.advance(1, &nodes(true), &[]).unwrap();
        let p = PacketMeta { id: 9, src: 1, dst: 0, bytes: 125, sent: 1 };
        assert!(s.advance(SECOND, &nodes(false), &[p]).unwrap().is_empty());
        assert!(s.view(1).is_none());
    }
    #[test]
    fn sparse_constellation_has_gaps() {
        let mut s = links("[satellite.constellation]\nplanes = 2\nsatellites_per_plane = 2");
        let seen = (0..200).filter(|i| {
            s.advance(i * 30 * SECOND, &nodes(true), &[]).unwrap();
            s.view(1).is_some()
        });
        assert!(seen.count() < 60);
    }
}
