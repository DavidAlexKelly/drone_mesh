//! Where every satellite is, from real orbit data or an evenly spread constellation.
use anyhow::{bail, ensure, Context, Result};
use chrono::{DateTime, NaiveDateTime, TimeDelta};
use dm_config::{Constellation, Loaded};
use dm_core::math::{v3, Vec3};
use dm_core::{secs, Time};
use std::collections::BinaryHeap;
use std::f64::consts::{PI, TAU};

const MU: f64 = 3.986_004_418e14;
const EARTH_MEAN: f64 = 6_371_000.0;

enum Orbits {
    Real(Vec<(sgp4::Elements, sgp4::Constants)>),
    Circular { angles: Vec<f64>, radius: f64, speed: f64, tilt: f64 },
}

pub struct Sky {
    orbits: Orbits,
    names: Vec<String>,
    /// Direction of each orbit's plane, in radians.
    nodes: Vec<f64>,
    pub start: NaiveDateTime,
}

fn time(text: &str) -> Result<NaiveDateTime> {
    Ok(DateTime::parse_from_rfc3339(text)?.naive_utc())
}

impl Sky {
    pub fn new(l: &Loaded) -> Result<Sky> {
        let c = &l.scenario.satellite;
        let Some(file) = &c.orbits else {
            return Ok(Sky::spread(&c.constellation, time(&c.start_utc)?));
        };
        let path = l.file(file);
        let text = std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))?;
        let mut sky = Sky::from_text(&text).with_context(|| format!("in {}", path.display()))?;
        if c.start_utc != "orbits" {
            sky.start = time(&c.start_utc)?;
        }
        Ok(sky)
    }

    fn spread(k: &Constellation, start: NaiveDateTime) -> Sky {
        let (p, s) = (k.planes as f64, k.satellites_per_plane as f64);
        let turn = if k.polar { PI } else { TAU };
        let (mut names, mut nodes, mut angles) = (vec![], vec![], vec![]);
        for i in 0..k.planes {
            for j in 0..k.satellites_per_plane {
                names.push(format!("P{:02}-S{:02}", i + 1, j + 1));
                nodes.push(turn * i as f64 / p);
                let step = if k.polar { 0.5 / s * (i % 2) as f64 } else { k.phasing as f64 * i as f64 / (p * s) };
                angles.push(TAU * (j as f64 / s + step));
            }
        }
        let radius = EARTH_MEAN + k.altitude_km * 1000.0;
        let orbits = Orbits::Circular { angles, radius, speed: (MU / radius.powi(3)).sqrt(), tilt: k.inclination_deg.to_radians() };
        Sky { orbits, names, nodes, start }
    }

    /// Reads CelesTrak's CSV or the older two-line format. Starts at the time the data describes.
    pub fn from_text(text: &str) -> Result<Sky> {
        let first = text.lines().next().unwrap_or("");
        let all = if first.contains("MEAN_MOTION") { from_csv(text)? } else { from_tle(text)? };
        let (mut names, mut nodes, mut kept) = (vec![], vec![], vec![]);
        for (name, e) in all {
            // A few satellites in any large file are falling out of orbit and cannot be predicted.
            if let Ok(k) = sgp4::Constants::from_elements(&e) {
                names.push(name);
                nodes.push(e.right_ascension.to_radians());
                kept.push((e, k));
            }
        }
        ensure!(!kept.is_empty(), "no usable orbit data found");
        let mut times: Vec<NaiveDateTime> = kept.iter().map(|k| k.0.datetime).collect();
        times.sort_unstable();
        let start = times[times.len() / 2];
        Ok(Sky { orbits: Orbits::Real(kept), names, nodes, start })
    }

    pub fn len(&self) -> usize {
        self.names.len()
    }
    pub fn is_empty(&self) -> bool {
        self.names.is_empty()
    }
    pub fn name(&self, i: usize) -> &str {
        &self.names[i]
    }

    /// Typical gap between the orbit data and the start of the run, in days.
    pub fn data_age_days(&self) -> f64 {
        let Orbits::Real(k) = &self.orbits else { return 0.0 };
        let mut gaps: Vec<i64> = k.iter().map(|(e, _)| (self.start - e.datetime).num_seconds().abs()).collect();
        gaps.sort_unstable();
        gaps[gaps.len() / 2] as f64 / 86_400.0
    }

    /// Every satellite's Earth-fixed position in metres. `None` where the orbit data has expired.
    pub fn positions(&self, t: Time) -> Vec<Option<Vec3>> {
        let now = self.start + TimeDelta::nanoseconds(t as i64);
        let (s, c) = sgp4::iau_epoch_to_sidereal_time(sgp4::julian_years_since_j2000(&now)).sin_cos();
        let fixed = |v: Vec3| v3(c * v.x + s * v.y, -s * v.x + c * v.y, v.z);
        match &self.orbits {
            Orbits::Real(sats) => sats
                .iter()
                .map(|(e, k)| {
                    let m = e.datetime_to_minutes_since_epoch(&now).ok()?;
                    let p = k.propagate(m).ok()?.position;
                    Some(fixed(v3(p[0], p[1], p[2]) * 1000.0)).filter(|p| p.is_finite())
                })
                .collect(),
            Orbits::Circular { angles, radius, speed, tilt } => {
                let (st, ct) = tilt.sin_cos();
                self.nodes
                    .iter()
                    .zip(angles)
                    .map(|(node, angle)| {
                        let (su, cu) = (angle + speed * secs(t)).sin_cos();
                        let (sn, cn) = node.sin_cos();
                        Some(fixed(v3(cn * cu - sn * su * ct, sn * cu + cn * su * ct, su * st) * *radius))
                    })
                    .collect()
            }
        }
    }

    /// Links between satellites: to the next ones ahead and behind in the same orbit, and to
    /// the nearest one in the orbits either side.
    fn neighbours(&self, at: &[Option<Vec3>]) -> Vec<Vec<(usize, f64)>> {
        const FAR: f64 = 5_500_000.0;
        let n = at.len();
        let mut out = vec![vec![]; n];
        for i in 0..n {
            let Some(p) = at[i] else { continue };
            // Two in the same plane, then the nearest to each side.
            let mut same: Vec<(f64, usize)> = vec![];
            let mut side: [Option<(f64, usize)>; 2] = [None, None];
            for (j, q) in at.iter().enumerate() {
                let Some(q) = q.filter(|_| j != i) else { continue };
                let d = (q - p).norm();
                if d > FAR {
                    continue;
                }
                let turn = (self.nodes[j] - self.nodes[i] + PI).rem_euclid(TAU) - PI;
                if turn.abs() < 0.044 {
                    same.push((d, j));
                } else if turn.abs() < 1.05 {
                    let s = &mut side[(turn > 0.0) as usize];
                    if s.is_none_or(|b| d < b.0) {
                        *s = Some((d, j));
                    }
                }
            }
            same.sort_by(|a, b| a.0.total_cmp(&b.0));
            for (d, j) in same.into_iter().take(2).chain(side.into_iter().flatten()) {
                out[i].push((j, d));
                out[j].push((i, d));
            }
        }
        out
    }

    /// Shortest distance from each satellite to the ground, through other satellites.
    /// `down` lists those the gateway can see, with their distances.
    pub fn distances(&self, at: &[Option<Vec3>], down: &[(usize, f64)]) -> Vec<f64> {
        let links = self.neighbours(at);
        let mut best = vec![f64::INFINITY; at.len()];
        // Whole metres, so that the heap can sort them.
        let mut todo = BinaryHeap::new();
        for &(i, d) in down {
            best[i] = d;
            todo.push((std::cmp::Reverse(d as u64), i));
        }
        while let Some((std::cmp::Reverse(d), i)) = todo.pop() {
            if d > best[i] as u64 {
                continue;
            }
            for &(j, more) in &links[i] {
                if best[i] + more < best[j] {
                    best[j] = best[i] + more;
                    todo.push((std::cmp::Reverse(best[j] as u64), j));
                }
            }
        }
        best
    }
}

fn from_tle(text: &str) -> Result<Vec<(String, sgp4::Elements)>> {
    // Works with or without name lines, and with Windows line endings.
    let (mut name, mut first, mut sats) = (None, None, vec![]);
    for line in text.lines().map(str::trim_end).filter(|l| !l.is_empty()) {
        if line.starts_with("1 ") && line.len() >= 68 {
            first = Some(line);
        } else if let (true, Some(one)) = (line.starts_with("2 ") && line.len() >= 68, first) {
            let e = sgp4::Elements::from_tle(None, one.as_bytes(), line.as_bytes())
                .map_err(|e| anyhow::anyhow!("bad orbit data near `{line}`: {e}"))?;
            sats.push((name.take().unwrap_or_else(|| e.norad_id.to_string()), e));
            first = None;
        } else {
            name = Some(line.trim_start_matches("0 ").trim().to_string());
        }
    }
    Ok(sats)
}

/// CelesTrak's CSV: standard orbit messages (OMM), one satellite per line.
fn from_csv(text: &str) -> Result<Vec<(String, sgp4::Elements)>> {
    let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
    let head: Vec<&str> = lines.next().unwrap_or("").split(',').map(|h| h.trim_matches('"')).collect();
    let find = |k: &str| head.iter().position(|h| *h == k);
    let col = |k: &str| find(k).with_context(|| format!("column {k} is missing"));
    let (name, epoch, id) = (col("OBJECT_NAME")?, col("EPOCH")?, col("NORAD_CAT_ID")?);
    let keys = ["MEAN_MOTION", "ECCENTRICITY", "INCLINATION", "RA_OF_ASC_NODE", "ARG_OF_PERICENTER", "MEAN_ANOMALY", "BSTAR", "MEAN_MOTION_DOT", "MEAN_MOTION_DDOT"];
    let cols: Vec<usize> = keys.iter().map(|k| col(k)).collect::<Result<_>>()?;
    let mut out = vec![];
    for (n, line) in lines.enumerate() {
        let f: Vec<&str> = line.split(',').map(|x| x.trim_matches('"')).collect();
        if f.len() < head.len() {
            bail!("line {}: expected {} columns, found {}", n + 2, head.len(), f.len());
        }
        let bad = |k: &str| format!("line {}: bad {k}", n + 2);
        let mut v = [0.0; 9];
        for (i, c) in cols.iter().enumerate() {
            v[i] = f[*c].parse().with_context(|| bad(keys[i]))?;
        }
        let datetime = f[epoch].trim_end_matches('Z').parse::<NaiveDateTime>().with_context(|| bad("EPOCH"))?;
        let e = sgp4::Elements {
            object_name: Some(f[name].to_string()),
            international_designator: None,
            norad_id: f[id].parse().with_context(|| bad("NORAD_CAT_ID"))?,
            classification: sgp4::Classification::Unclassified,
            datetime,
            mean_motion_dot: v[7],
            mean_motion_ddot: v[8],
            drag_term: v[6],
            element_set_number: 999,
            inclination: v[2],
            right_ascension: v[3],
            eccentricity: v[1],
            argument_of_perigee: v[4],
            mean_anomaly: v[5],
            mean_motion: v[0],
            revolution_number: 0,
            ephemeris_type: 0,
        };
        out.push((f[name].to_string(), e));
    }
    Ok(out)
}
