//! Writes a run's results: CSV files for detail and summary.json for totals.
use anyhow::{Context, Result};
use dm_core::{secs, NodeId, Reason, Time, VehicleState, SECOND};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

type Csv = BufWriter<File>;

pub struct Recorder {
    dir: PathBuf,
    trajectory: Csv,
    packets: Option<Csv>,
    events: Csv,
    pings: Csv,
    neighbours: Option<Csv>,
    following: Option<Csv>,
    links: BTreeMap<&'static str, LinkCount>,
    round_trips: Vec<f64>,
    broadcasts: (u64, u64),
    ages: Vec<f64>,
    errors: BTreeMap<NodeId, Vec<f64>>,
    /// Recent events, kept only when someone is watching.
    marks: Option<Vec<Mark>>,
}

/// Time, node, kind and detail.
pub type Mark = (f64, NodeId, String, String);

#[derive(Default)]
struct LinkCount {
    sent: u64,
    delivered: u64,
    lost: u64,
    relayed: u64,
    latency_ms: Vec<f32>,
    settled: (u64, u64),
    lost_because: BTreeMap<&'static str, u64>,
}

/// Packets sent before this are left out of the "settled" share, because routes are still forming.
const SETTLED: Time = 5 * SECOND;

#[derive(Clone, Copy, Debug)]
pub struct PacketRow<'a> {
    pub id: u64,
    pub sent: Time,
    pub src: NodeId,
    pub dst: NodeId,
    pub bytes: usize,
    pub kind: &'a str,
    pub link: &'static str,
}

#[derive(Clone, Copy, Debug)]
pub enum Outcome<'a> {
    Delivered { at: Time, relays: &'a [NodeId] },
    /// Why, and at which node, where known.
    Lost(Option<(Reason, NodeId)>),
    /// A broadcast, and how many heard it.
    Heard(&'a [NodeId]),
    /// Still travelling when the run ended.
    Unfinished,
}

#[derive(Debug, Default, Serialize)]
pub struct LinkSummary {
    pub sent: u64,
    pub delivered: u64,
    pub lost: u64,
    pub delivered_share: Option<f64>,
    /// The same, leaving out the first 5 seconds while routes form.
    pub delivered_share_settled: Option<f64>,
    pub lost_because: BTreeMap<String, u64>,
    /// Share of delivered packets that another drone passed on.
    pub relayed_share: Option<f64>,
    pub latency_ms_mean: Option<f64>,
    pub latency_ms_median: Option<f64>,
    pub latency_ms_p95: Option<f64>,
}

#[derive(Debug, Default, Serialize)]
pub struct RoundTrips {
    pub count: usize,
    pub mean_ms: Option<f64>,
    pub p95_ms: Option<f64>,
}

/// How well drones know where the others are.
#[derive(Debug, Default, Serialize)]
pub struct PositionSharing {
    pub broadcasts: u64,
    pub heard_by_mean: Option<f64>,
    /// Age of the latest position from each neighbour heard in the last 10 seconds.
    pub age_s_mean: Option<f64>,
    pub age_s_p95: Option<f64>,
}

#[derive(Debug, Default, Serialize)]
pub struct Following {
    pub drone: NodeId,
    /// Distance from where it should be, once it had caught up.
    pub error_m_mean: Option<f64>,
    pub error_m_p95: Option<f64>,
    pub error_m_max: Option<f64>,
}

fn create(dir: &Path, name: &str, header: &str) -> Result<Csv> {
    let p = dir.join(name);
    let mut f = BufWriter::new(File::create(&p).with_context(|| format!("cannot create {}", p.display()))?);
    writeln!(f, "{header}")?;
    Ok(f)
}

fn quote(s: &str) -> String {
    if s.contains([',', '"', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn mean(v: &[f64]) -> Option<f64> {
    (!v.is_empty()).then(|| round(v.iter().sum::<f64>() / v.len() as f64))
}

fn percentile(sorted: &[f64], p: f64) -> Option<f64> {
    (!sorted.is_empty()).then(|| round(sorted[((sorted.len() - 1) as f64 * p).round() as usize]))
}

impl Recorder {
    pub fn new(dir: &Path, packets: bool, sharing: bool, following: bool) -> Result<Recorder> {
        std::fs::create_dir_all(dir)?;
        Ok(Recorder {
            trajectory: create(
                dir,
                "trajectory.csv",
                "time_s,drone,north_m,east_m,height_m,speed_ms,roll_deg,pitch_deg,yaw_deg,battery_v,armed,mode",
            )?,
            packets: packets
                .then(|| create(dir, "packets.csv", "id,sent_s,from,to,bytes,kind,link,result,latency_ms,relays,reason,lost_at,heard_by"))
                .transpose()?,
            events: create(dir, "events.csv", "time_s,node,event,detail")?,
            pings: create(dir, "round_trips.csv", "time_s,drone,round_trip_ms")?,
            neighbours: sharing.then(|| create(dir, "neighbours.csv", "time_s,drone,heard_recently,age_s_mean,age_s_max")).transpose()?,
            following: following.then(|| create(dir, "following.csv", "time_s,drone,leader,error_m,age_s")).transpose()?,
            broadcasts: (0, 0),
            ages: vec![],
            errors: BTreeMap::new(),
            marks: None,
            dir: dir.to_path_buf(),
            links: BTreeMap::new(),
            round_trips: vec![],
        })
    }

    pub fn trajectory(&mut self, t: Time, id: NodeId, s: &VehicleState) -> Result<()> {
        let (r, p, y) = s.attitude.euler();
        writeln!(
            self.trajectory,
            "{:.3},{id},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2},{:.3},{},{}",
            secs(t),
            s.pos.x,
            s.pos.y,
            -s.pos.z + 0.0,
            s.vel.norm(),
            r.to_degrees(),
            p.to_degrees(),
            y.to_degrees(),
            s.battery_v,
            s.armed as u8,
            s.mode
        )?;
        Ok(())
    }

    pub fn event(&mut self, t: f64, node: NodeId, event: &str, detail: &str) -> Result<()> {
        writeln!(self.events, "{t:.3},{node},{event},{}", quote(detail))?;
        if let Some(m) = &mut self.marks {
            m.push((t.max(0.0), node, event.into(), detail.into()));
        }
        Ok(())
    }

    pub fn keep_marks(&mut self, yes: bool) {
        self.marks = yes.then(Vec::new);
    }
    pub fn take_marks(&mut self) -> Vec<Mark> {
        self.marks.as_mut().map(std::mem::take).unwrap_or_default()
    }

    pub fn round_trip(&mut self, t: Time, id: NodeId, ms: f64) -> Result<()> {
        self.round_trips.push(ms);
        writeln!(self.pings, "{:.3},{id},{ms:.3}", secs(t))?;
        Ok(())
    }

    pub fn packet(&mut self, p: PacketRow, outcome: Outcome) -> Result<()> {
        if let Outcome::Heard(n) = outcome {
            self.broadcasts = (self.broadcasts.0 + 1, self.broadcasts.1 + n.len() as u64);
            if let Some(f) = &mut self.packets {
                let list = n.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(" ");
                writeln!(f, "{},{:.6},{},all,{},{},{},broadcast,,,,,{list}", p.id, secs(p.sent), p.src, p.bytes, p.kind, p.link)?;
            }
            return Ok(());
        }
        let c = self.links.entry(p.link).or_default();
        c.sent += 1;
        if p.sent >= SETTLED {
            c.settled.0 += matches!(outcome, Outcome::Delivered { .. }) as u64;
            c.settled.1 += matches!(outcome, Outcome::Lost(_)) as u64;
        }
        let (mut reason, mut place) = ("", String::new());
        let (result, latency, relays) = match outcome {
            Outcome::Delivered { at, relays } => {
                let ms = at.saturating_sub(p.sent) as f64 / 1e6;
                c.delivered += 1;
                c.relayed += !relays.is_empty() as u64;
                c.latency_ms.push(ms as f32);
                let list = relays.iter().map(|r| r.to_string()).collect::<Vec<_>>().join(">");
                ("delivered", format!("{ms:.3}"), list)
            }
            Outcome::Heard(_) => unreachable!("handled above"),
            Outcome::Lost(why) => {
                c.lost += 1;
                reason = why.map_or("unknown", |w| w.0.as_str());
                place = why.map_or(String::new(), |w| w.1.to_string());
                *c.lost_because.entry(reason).or_default() += 1;
                ("lost", String::new(), String::new())
            }
            Outcome::Unfinished => ("unfinished", String::new(), String::new()),
        };
        if let Some(f) = &mut self.packets {
            writeln!(
                f,
                "{},{:.6},{},{},{},{},{},{result},{latency},{relays},{reason},{place},",
                p.id,
                secs(p.sent),
                p.src,
                p.dst,
                p.bytes,
                p.kind,
                p.link
            )?;
        }
        Ok(())
    }

    pub fn link_summary(&self) -> BTreeMap<String, LinkSummary> {
        let share = |a: u64, b: u64| (b > 0).then(|| (a as f64 / b as f64 * 1e5).round() / 1e5);
        self.links
            .iter()
            .map(|(name, c)| {
                let mut l: Vec<f64> = c.latency_ms.iter().map(|&x| x as f64).collect();
                l.sort_by(f64::total_cmp);
                let s = LinkSummary {
                    sent: c.sent,
                    delivered: c.delivered,
                    lost: c.lost,
                    delivered_share: share(c.delivered, c.delivered + c.lost),
                    delivered_share_settled: share(c.settled.0, c.settled.0 + c.settled.1),
                    lost_because: c.lost_because.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
                    relayed_share: share(c.relayed, c.delivered),
                    latency_ms_mean: mean(&l),
                    latency_ms_median: percentile(&l, 0.5),
                    latency_ms_p95: percentile(&l, 0.95),
                };
                (name.to_string(), s)
            })
            .collect()
    }

    pub fn round_trip_summary(&self) -> RoundTrips {
        let mut v = self.round_trips.clone();
        v.sort_by(f64::total_cmp);
        RoundTrips { count: v.len(), mean_ms: mean(&v), p95_ms: percentile(&v, 0.95) }
    }

    /// Ages in seconds of what one drone knows about its neighbours.
    pub fn neighbours(&mut self, t: Time, id: NodeId, ages: &[f64], recent_s: f64) -> Result<()> {
        self.ages.extend(ages);
        if let Some(f) = &mut self.neighbours {
            let near: Vec<f64> = ages.iter().copied().filter(|a| *a <= recent_s).collect();
            let oldest = near.iter().copied().fold(0.0, f64::max);
            let average = near.iter().sum::<f64>() / near.len().max(1) as f64;
            writeln!(f, "{:.3},{id},{},{average:.3},{oldest:.3}", secs(t), near.len())?;
        }
        Ok(())
    }

    pub fn following(&mut self, t: Time, id: NodeId, leader: NodeId, error_m: f64, age_s: f64) -> Result<()> {
        let e = self.errors.entry(id).or_default();
        // Catching up at the start does not count.
        if !e.is_empty() || error_m < 5.0 {
            e.push(error_m);
        }
        if let Some(f) = &mut self.following {
            writeln!(f, "{:.3},{id},{leader},{error_m:.3},{age_s:.3}", secs(t))?;
        }
        Ok(())
    }

    pub fn sharing_summary(&self) -> Option<PositionSharing> {
        let (n, heard) = self.broadcasts;
        (n > 0).then(|| {
            let mut a = self.ages.clone();
            a.sort_by(f64::total_cmp);
            PositionSharing { broadcasts: n, heard_by_mean: Some(round(heard as f64 / n as f64)), age_s_mean: mean(&a), age_s_p95: percentile(&a, 0.95) }
        })
    }

    pub fn following_summary(&self) -> Vec<Following> {
        self.errors
            .iter()
            .map(|(id, e)| {
                let mut v = e.clone();
                v.sort_by(f64::total_cmp);
                Following { drone: *id, error_m_mean: mean(&v), error_m_p95: percentile(&v, 0.95), error_m_max: percentile(&v, 1.0) }
            })
            .collect()
    }

    /// Times when two flying drones came close: start, the two drones, closest distance, when, and
    /// whether they hit.
    pub fn encounters(&self, list: impl Iterator<Item = (f64, NodeId, NodeId, f64, f64, bool)>) -> Result<()> {
        let mut f = create(&self.dir, "encounters.csv", "start_s,drone_a,drone_b,closest_m,closest_at_s,collided")?;
        for (t, a, b, d, at, hit) in list {
            writeln!(f, "{t:.3},{a},{b},{d:.2},{at:.3},{hit}")?;
        }
        Ok(())
    }

    pub fn write_json<T: Serialize>(&self, name: &str, v: &T) -> Result<()> {
        std::fs::write(self.dir.join(name), serde_json::to_string_pretty(v)? + "\n")?;
        Ok(())
    }

    pub fn flush(&mut self) -> Result<()> {
        self.trajectory.flush()?;
        self.events.flush()?;
        self.pings.flush()?;
        for f in [&mut self.packets, &mut self.neighbours, &mut self.following].into_iter().flatten() {
            f.flush()?;
        }
        Ok(())
    }
}
