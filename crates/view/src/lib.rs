//! Shows a run in the browser, while it happens or afterwards.
//!
//! The simulation only ever adds text to a list; a small web server on this computer reads from it.
//! So a slow page, or no page, cannot change or hold up a run.
mod replay;
mod serve;
pub use replay::load;

use dm_core::mavlink as mav;
use dm_core::{secs, NodeId, Time, VehicleState};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Pictures per simulated second.
pub const HZ: f64 = 10.0;

/// What the server hands out.
#[derive(Default)]
pub struct Board {
    /// Names and settings, as JSON.
    about: Mutex<String>,
    map: Mutex<String>,
    frames: Mutex<Vec<Arc<str>>>,
    over: AtomicBool,
}

impl Board {
    pub fn start(&self, about: String, map: String) {
        *self.about.lock().unwrap() = about;
        *self.map.lock().unwrap() = map;
    }
    pub fn add(&self, frame: &str) {
        self.frames.lock().unwrap().push(frame.into());
    }
    pub fn finish(&self) {
        self.over.store(true, Ordering::Relaxed);
    }
    fn state(&self) -> (usize, bool) {
        (self.frames.lock().unwrap().len(), self.over.load(Ordering::Relaxed))
    }
}

pub use serve::serve;

/// A satellite as seen from one node.
#[derive(Clone, Debug)]
pub struct Dot {
    pub name: String,
    /// Clockwise from north, and up from the horizon, in degrees.
    pub azimuth: f64,
    pub elevation: f64,
    pub hidden: bool,
    pub in_use: bool,
}

/// Collects what happened since the last picture, then writes it as one line of JSON.
#[derive(Default)]
pub struct Artist {
    /// Packets passed directly between two radios, and those lost, by pair.
    hops: BTreeMap<(NodeId, NodeId), (u32, u32)>,
    /// How each drone's packets last travelled, and how long they took in ms.
    links: BTreeMap<NodeId, (&'static str, f64)>,
    notes: Vec<(f64, NodeId, String, String)>,
    /// More JSON for the next picture, starting with a comma.
    pub extra: String,
}

impl Artist {
    pub fn delivered(&mut self, link: &'static str, src: NodeId, relays: &[NodeId], dst: NodeId, ms: f64) {
        if link == "mesh" {
            let mut from = src;
            for &to in relays.iter().chain([&dst]) {
                self.hops.entry((from.min(to), from.max(to))).or_default().0 += 1;
                from = to;
            }
        }
        for id in [src, dst].into_iter().filter(|i| *i != 0) {
            self.links.insert(id, (link, ms));
        }
    }

    /// A broadcast that reached a neighbour.
    pub fn heard(&mut self, src: NodeId, to: NodeId) {
        self.hops.entry((src.min(to), src.max(to))).or_default().0 += 1;
    }

    /// A packet lost on its way out of `at`. The next hop is not known, only where it was going.
    pub fn lost(&mut self, at: NodeId, dst: NodeId) {
        if at != dst {
            self.hops.entry((at.min(dst), at.max(dst))).or_default().1 += 1;
        }
    }

    pub fn note(&mut self, t: f64, node: NodeId, kind: &str, text: &str) {
        self.notes.push((t, node, kind.into(), text.into()));
    }

    /// `sky` is sent now and then; pictures without it keep the last.
    pub fn draw(&mut self, now: Time, drones: &[(VehicleState, bool)], sky: Option<&[(NodeId, Vec<Dot>)]>) -> String {
        let mut s = format!("{{\"t\":{:.2},\"d\":[", secs(now));
        for (i, (v, crashed)) in drones.iter().enumerate() {
            let (r, p, y) = v.attitude.euler();
            let _ = write!(
                s,
                "{}[{:.2},{:.2},{:.2},{:.1},{:.1},{:.1},{:.1},{:.2},\"{}\",{},{}]",
                if i > 0 { "," } else { "" },
                v.pos.x,
                v.pos.y,
                -v.pos.z + 0.0,
                r.to_degrees(),
                p.to_degrees(),
                y.to_degrees(),
                v.vel.norm(),
                v.battery_v,
                mode_name(v.mode),
                v.armed as u8,
                *crashed as u8
            );
        }
        s += "],\"l\":[";
        for (i, ((a, b), (ok, lost))) in std::mem::take(&mut self.hops).iter().enumerate() {
            let _ = write!(s, "{}[{a},{b},{ok},{lost}]", if i > 0 { "," } else { "" });
        }
        s += "],\"r\":[";
        for (i, (id, (link, ms))) in std::mem::take(&mut self.links).iter().enumerate() {
            let _ = write!(s, "{}[{id},\"{link}\",{ms:.1}]", if i > 0 { "," } else { "" });
        }
        s += "]";
        if let Some(sky) = sky {
            s += ",\"s\":[";
            for (i, (id, dots)) in sky.iter().enumerate() {
                let _ = write!(s, "{}[{id},[", if i > 0 { "," } else { "" });
                for (k, d) in dots.iter().enumerate() {
                    let _ = write!(s, "{}[{},{:.1},{:.1},{},{}]", if k > 0 { "," } else { "" }, quote(&d.name), d.azimuth, d.elevation, d.hidden as u8, d.in_use as u8);
                }
                s += "]]";
            }
            s += "]";
        }
        if !self.notes.is_empty() {
            s += ",\"x\":[";
            for (i, (t, n, kind, text)) in std::mem::take(&mut self.notes).iter().enumerate() {
                let _ = write!(s, "{}[{t:.2},{n},{},{}]", if i > 0 { "," } else { "" }, quote(kind), quote(text));
            }
            s += "]";
        }
        s += &std::mem::take(&mut self.extra);
        s += "}";
        s
    }
}

/// Whether an event is worth a mark on the time line.
pub fn worth_marking(kind: &str, text: &str) -> bool {
    match kind {
        "crashed" | "gps_lost" | "flying_on" | "backing_out" | "heading_home" | "search_over" | "near_miss" | "avoiding" | "route_change" | "scheduled" | "warning" => true,
        "autopilot" => ["ailsafe", "Glitch", "Thrust Loss"].iter().any(|w| text.contains(w)),
        _ => false,
    }
}

fn quote(s: &str) -> String {
    serde_json::Value::from(s).to_string()
}

pub fn mode_name(mode: u32) -> &'static str {
    match mode {
        0 => "Stabilise",
        mav::MODE_AUTO => "Auto",
        mav::MODE_GUIDED => "Guided",
        5 => "Loiter",
        mav::MODE_RTL => "Return home",
        9 => "Land",
        mav::MODE_AVOID => "Avoiding",
        mav::MODE_FOLLOW => "Follow",
        _ => "Other",
    }
}
