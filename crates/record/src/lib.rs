//! Writes a run's results: CSV files for detail and summary.json for totals.
use anyhow::{Context, Result};
use dm_core::{secs, NodeId, Time, VehicleState};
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
    links: BTreeMap<&'static str, LinkCount>,
    round_trips: Vec<f64>,
}

#[derive(Default)]
struct LinkCount {
    sent: u64,
    delivered: u64,
    lost: u64,
    relayed: u64,
    latency_ms: Vec<f32>,
}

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
    Lost,
    /// Still travelling when the run ended.
    Unfinished,
}

#[derive(Debug, Default, Serialize)]
pub struct LinkSummary {
    pub sent: u64,
    pub delivered: u64,
    pub lost: u64,
    pub delivered_share: Option<f64>,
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
    pub fn new(dir: &Path, packets: bool) -> Result<Recorder> {
        std::fs::create_dir_all(dir)?;
        Ok(Recorder {
            trajectory: create(
                dir,
                "trajectory.csv",
                "time_s,drone,north_m,east_m,height_m,speed_ms,roll_deg,pitch_deg,yaw_deg,battery_v,armed,mode",
            )?,
            packets: packets
                .then(|| create(dir, "packets.csv", "id,sent_s,from,to,bytes,kind,link,result,latency_ms,relays"))
                .transpose()?,
            events: create(dir, "events.csv", "time_s,node,event,detail")?,
            pings: create(dir, "round_trips.csv", "time_s,drone,round_trip_ms")?,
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
        Ok(())
    }

    pub fn round_trip(&mut self, t: Time, id: NodeId, ms: f64) -> Result<()> {
        self.round_trips.push(ms);
        writeln!(self.pings, "{:.3},{id},{ms:.3}", secs(t))?;
        Ok(())
    }

    pub fn packet(&mut self, p: PacketRow, outcome: Outcome) -> Result<()> {
        let c = self.links.entry(p.link).or_default();
        c.sent += 1;
        let (result, latency, relays) = match outcome {
            Outcome::Delivered { at, relays } => {
                let ms = at.saturating_sub(p.sent) as f64 / 1e6;
                c.delivered += 1;
                c.relayed += !relays.is_empty() as u64;
                c.latency_ms.push(ms as f32);
                let list = relays.iter().map(|r| r.to_string()).collect::<Vec<_>>().join(">");
                ("delivered", format!("{ms:.3}"), list)
            }
            Outcome::Lost => {
                c.lost += 1;
                ("lost", String::new(), String::new())
            }
            Outcome::Unfinished => ("unfinished", String::new(), String::new()),
        };
        if let Some(f) = &mut self.packets {
            writeln!(
                f,
                "{},{:.6},{},{},{},{},{},{result},{latency},{relays}",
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

    pub fn write_json<T: Serialize>(&self, name: &str, v: &T) -> Result<()> {
        std::fs::write(self.dir.join(name), serde_json::to_string_pretty(v)? + "\n")?;
        Ok(())
    }

    pub fn flush(&mut self) -> Result<()> {
        self.trajectory.flush()?;
        self.events.flush()?;
        self.pings.flush()?;
        if let Some(p) = &mut self.packets {
            p.flush()?;
        }
        Ok(())
    }
}
