//! Drones that look for a jammer together. Everything here uses only what a real drone would have:
//! its own position and noise meter, and whatever reached it over the mesh.
use crate::avoid::read;
use crate::belief::{Band, Estimate, Guess, Report, Squares, Store};
use crate::jam::{add_db, Jammers, Loss, GPS_NOISE};
use anyhow::Result;
use dm_config::{Loaded, SearchMethod};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::rng::Rng;
use dm_core::{from_secs, mavlink as mav, secs, NodeId, Time, World, GROUND, RADIO_NOISE, SECOND};
use dm_world::Map;
use serde::Serialize;
use std::collections::BTreeMap;
use std::io::Write as _;
use std::path::Path;
use std::sync::Arc;

/// Distance between the crossings of the flying grid.
const PITCH: f64 = 40.0;
/// Room kept from buildings, at the side and above.
const SIDE: f64 = 10.0;
const ABOVE: f64 = 8.0;
/// How many possible jammers each decision is checked against.
const DRAWS: usize = 16;
/// Signal over noise that a packet needs, plus room for fading. And the weakest that radios notice.
const MARGIN_DB: f64 = 8.0;
const WEAKEST_DBM: f64 = -78.0;
/// Seconds kept in hand when flying out of contact.
const RESERVE_S: f64 = 10.0;
const TICK: Time = SECOND / 5;
const TALK: Time = SECOND;
/// A new reading is sent after this distance or time.
const REPORT_M: f64 = 15.0;
const REPORT_S: f64 = 5.0;
const REPORTS_IN_PACKET: usize = 20;
/// Teammates not heard for this long are not counted on.
const STALE: Time = 5 * SECOND;
/// How far around a place where contact broke a careful drone keeps away.
const BAD_SPOT_M: f64 = 60.0;
/// Room kept below the jamming that breaks a GPS fix: when planning, and before turning back.
const GPS_ROOM_DB: f64 = 7.0;
const GPS_TURN_DB: f64 = 4.0;
/// Largest accepted chance that GPS fails at a place.
const GPS_RISK: f64 = 0.1;
/// Lowest height at which a drone that has its fix back stops landing and flies on.
const STILL_UP_M: f64 = 15.0;

/// Where drones may fly: a grid of crossings, without the ways that meet a building.
struct Grid {
    at: Vec<(f64, f64)>,
    ways: Vec<Vec<(usize, f64)>>,
    /// Crossings inside the area to search come first.
    inside: usize,
    /// Height of the lowest drone, as "down".
    z: f64,
}

fn clear(map: Option<&Map>, a: (f64, f64), b: (f64, f64), height: f64) -> bool {
    let Some(m) = map else { return true };
    let (dn, de) = (b.0 - a.0, b.1 - a.1);
    let length = dn.hypot(de).max(0.1);
    let (sn, se) = (-de / length, dn / length);
    let k = (length / 4.0).ceil();
    (0..=k as usize).all(|i| {
        let t = i as f64 / k;
        [-SIDE, -SIDE / 2.0, 0.0, SIDE / 2.0, SIDE].iter().all(|s| m.top(a.0 + dn * t + sn * s, a.1 + de * t + se * s) < height - ABOVE)
    })
}

impl Grid {
    fn new(centre: [f64; 2], size: f64, homes: &[(f64, f64)], z: f64, map: Option<&Map>) -> Grid {
        let half = size / 2.0;
        let reach = |i: usize, sign: f64| {
            let far = homes.iter().map(|h| (if i == 0 { h.0 } else { h.1 } - centre[i]) * sign).fold(half, f64::max);
            (far / PITCH).ceil() as i64
        };
        let spot = |r: i64, c: i64| (centre[0] + r as f64 * PITCH, centre[1] + c as f64 * PITCH);
        let mut at: Vec<(f64, f64)> =
            (-reach(0, -1.0)..=reach(0, 1.0)).flat_map(|r| (-reach(1, -1.0)..=reach(1, 1.0)).map(move |c| spot(r, c))).filter(|p| clear(map, *p, *p, -z)).collect();
        let within = |p: &(f64, f64)| (p.0 - centre[0]).abs() <= half && (p.1 - centre[1]).abs() <= half;
        at.sort_by_key(|p| !within(p));
        let inside = at.iter().filter(|p| within(p)).count();
        at.extend(homes);
        let mut ways = vec![vec![]; at.len()];
        for a in 0..at.len() {
            for b in 0..a {
                let d = (at[a].0 - at[b].0).hypot(at[a].1 - at[b].1);
                if d < PITCH * 1.5 && clear(map, at[a], at[b], -z) {
                    ways[a].push((b, d));
                    ways[b].push((a, d));
                }
            }
        }
        Grid { at, ways, inside, z }
    }

    fn nearest(&self, p: Vec3) -> usize {
        let d = |k: usize| (self.at[k].0 - p.x).hypot(self.at[k].1 - p.y);
        (0..self.at.len()).min_by(|a, b| d(*a).total_cmp(&d(*b))).unwrap_or(0)
    }

    /// Cheapest ways from a place to every crossing: flying distance, and the crossing before it.
    /// `extra` makes each metre near a crossing dearer.
    fn from(&self, map: Option<&Map>, p: Vec3, extra: &[f64]) -> (Vec<f64>, Vec<usize>) {
        let n = self.at.len();
        let (mut cost, mut metres, mut before, mut done) = (vec![f64::INFINITY; n], vec![f64::INFINITY; n], vec![usize::MAX; n], vec![false; n]);
        for k in 0..n {
            let d = (self.at[k].0 - p.x).hypot(self.at[k].1 - p.y);
            if d < PITCH * 1.5 && clear(map, (p.x, p.y), self.at[k], -self.z) {
                (cost[k], metres[k]) = (d * (1.0 + extra[k]), d);
            }
        }
        while let Some(k) = (0..n).filter(|k| !done[*k] && cost[*k].is_finite()).min_by(|a, b| cost[*a].total_cmp(&cost[*b])) {
            done[k] = true;
            for &(to, d) in &self.ways[k] {
                let c = cost[k] + d * (1.0 + extra[to]);
                if c < cost[to] {
                    (cost[to], metres[to], before[to]) = (c, metres[k] + d, k);
                }
            }
        }
        (metres, before)
    }

    /// Metres from each crossing to the nearest of some.
    fn to_nearest(&self, good: &[usize]) -> Vec<f64> {
        let n = self.at.len();
        let (mut metres, mut done) = (vec![f64::INFINITY; n], vec![false; n]);
        good.iter().for_each(|g| metres[*g] = 0.0);
        while let Some(k) = (0..n).filter(|k| !done[*k] && metres[*k].is_finite()).min_by(|a, b| metres[*a].total_cmp(&metres[*b])) {
            done[k] = true;
            for &(to, d) in &self.ways[k] {
                metres[to] = metres[to].min(metres[k] + d);
            }
        }
        metres
    }

    /// The crossings on the way, next one last.
    fn path(&self, before: &[usize], mut to: usize) -> Vec<(f64, f64)> {
        let mut out = vec![];
        while to != usize::MAX {
            out.push(self.at[to]);
            to = before[to];
        }
        out
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    Climb,
    Search,
    /// Heading for somewhere that should hear the ground station, until it does. If it never does,
    /// its autopilot lands it in the end.
    Back,
    Home,
    /// Without GPS: flying back to where it last worked, until its autopilot starts to land it.
    Blind,
    Down,
}

/// What one node last heard from another.
#[derive(Clone, Debug)]
struct Mate {
    at: Time,
    pos: Vec3,
    goal: (f64, f64),
    /// Seconds since that node last heard the ground station, directly or through relays.
    quiet_s: f64,
    going_home: bool,
    /// How many reports from each drone it has.
    has: Vec<u16>,
}

struct Pilot {
    id: NodeId,
    home: Vec3,
    z: f64,
    speed: f64,
    w: mav::Writer,
    rng: Rng,
    me: Option<(Vec3, Vec3)>,
    mode: u32,
    phase: Phase,
    /// Still to pass, next one last.
    path: Vec<(f64, f64)>,
    goal: (f64, f64),
    /// For a sweep: crossings still to visit, next one last.
    lanes: Vec<usize>,
    next: Time,
    next_plan: Time,
    contact: Time,
    /// Seconds without the ground station before its autopilot lands it.
    failsafe_s: f64,
    /// Flying time from each crossing to somewhere that should hear the ground station.
    escape: Vec<f64>,
    /// It has flown to at least one place in the hope of hearing the ground station.
    tried: bool,
    /// It has left its starting place.
    off: bool,
    wait_since: Option<Time>,
    back_since: Option<Time>,
    bad: Vec<(f64, f64)>,
    sure_since: Option<Time>,
    /// Readings since the last report.
    sum: (Vec3, f64, u32),
    first: Option<(Vec3, Time)>,
    reading: f64,
    /// The same for the GPS band. And the last few readings of it, whether there is a fix, and the
    /// last place where it was well clear of trouble.
    gps_sum: f64,
    gps: Vec<f64>,
    fix: bool,
    clear: (f64, f64),
    /// Places where GPS failed or nearly did.
    gps_bad: Vec<(f64, f64)>,
    turned: Time,
    /// What to carry on with once there is a fix again.
    after: Phase,
}

impl Pilot {
    fn escape_s(&self, g: &Grid, pos: Vec3) -> f64 {
        self.escape.get(g.nearest(pos)).copied().unwrap_or(0.0)
    }
}

/// How a drone's flight ended.
pub struct End {
    pub id: NodeId,
    pub flew: bool,
    pub crashed: bool,
    pub landed: bool,
    pub pos: Vec3,
    pub at_s: f64,
    /// Whether its GPS worked.
    pub fix: bool,
}

pub struct Event(pub NodeId, pub &'static str, pub String);

#[derive(Debug, Default, Serialize)]
pub struct Summary {
    pub method: SearchMethodName,
    /// Distance from the real jammer to where the ground station's map puts it.
    pub error_m: f64,
    /// The same distance for the readings of every drone that came home, joined after landing.
    pub error_after_landing_m: f64,
    /// Radius around the estimate that is thought to hold it with 90% chance, and whether it did.
    pub radius_m: f64,
    pub inside_radius: bool,
    pub power_error_db: f64,
    /// Area jammed in truth and on the map: the shared part divided by the whole, 0 to 1.
    pub jammed_area_match: f64,
    /// Share of the searched area that was really jammed.
    pub jammed_share: f64,
    /// When the ground station's estimate came within 50 m and stayed there.
    pub within_50_m_after_s: Option<f64>,
    pub drones: usize,
    pub drones_lost: usize,
    /// Could not take off, for want of GPS or a link.
    pub never_flew: usize,
    pub lost: Vec<NodeId>,
    /// Of those, the ones without GPS at the end.
    pub lost_without_gps: usize,
    /// How often GPS failed in flight, and how often a drone turned back in time.
    pub gps_failures: usize,
    pub gps_turned_back: usize,
    /// Like `jammed_area_match`, for where GPS fails. Missing if nobody mapped it.
    pub no_gps_area_match: Option<f64>,
    /// Share of the searched area where GPS really fails.
    pub no_gps_share: f64,
    pub times_backed_out: usize,
    pub reports_at_ground: usize,
    pub reports_made: usize,
    pub last_landing_s: f64,
}

#[derive(Debug, Default, Serialize)]
#[serde(transparent)]
pub struct SearchMethodName(pub String);

pub struct Team {
    c: dm_config::Search,
    /// Whether the drones watch for GPS jamming, and the settings of their receivers.
    heed: bool,
    gps: dm_config::Gps,
    site: Geo,
    map: Option<Arc<Map>>,
    grid: Grid,
    guess: Guess,
    stores: Vec<Store>,
    /// Per node: what it heard from the others.
    mates: Vec<BTreeMap<NodeId, Mate>>,
    pilots: Vec<Pilot>,
    ground: Vec3,
    tx_dbm: f64,
    max_risk: f64,
    retreat: Option<Time>,
    next_talk: Vec<Time>,
    /// How far each drone has got with sending things again.
    again: Vec<usize>,
    /// Expected losses that are asked for again and again: square to crossing, and between crossings.
    from_square: [Vec<f32>; 2],
    square_to_ground: Vec<f32>,
    between: Vec<f32>,
    to_ground: Vec<f32>,
    backed_out: usize,
    gps_failures: usize,
    gps_turned: usize,
    progress: Vec<(f64, Estimate, usize)>,
    next_estimate: Time,
    started: Time,
    /// The highest drone's height, as "down".
    top: f64,
}

impl Team {
    /// `starts` holds each drone's starting place, speed and failsafe time.
    pub fn new(l: &Loaded, site: Geo, map: Option<Arc<Map>>, ground: Vec3, starts: &[(NodeId, Vec3, f64, f64)], heed: bool) -> Team {
        let s = &l.scenario;
        let c = s.search.clone();
        let homes: Vec<(f64, f64)> = starts.iter().map(|s| (s.1.x, s.1.y)).collect();
        let level = heights(l, starts.iter().map(|s| s.1));
        let grid = Grid::new(c.centre, c.size_m, &homes, level[0], map.as_deref());
        let world = map.clone().filter(|_| c.know_the_map).map(|m| m as Arc<dyn World>);
        let squares = Squares::new(c.centre, c.size_m, c.grid_m, map.as_deref());
        let mut bands = vec![Band::mesh(Loss::new(&s.network))];
        if heed {
            bands.push(Band::gps(Loss::gps(s.network.loss_exponent, s.gps.from_below_db)));
        }
        let guess = Guess::new(squares, bands, world, c.reading_error_db.hypot(c.reading_bias_db), c.model_error_db);
        let (nodes, k, m) = (s.vehicle_count() + 1, grid.at.len(), guess.squares.at.len());
        let (risk, quiet) = match c.method {
            SearchMethod::Cautious => (0.6, Some(4.0)),
            SearchMethod::Bold => (1.0, None),
            _ => (1.0, None),
        };
        let quiet = quiet.map(|q| if c.retreat_after_s >= 0.0 { c.retreat_after_s } else { q });
        let mut pilots: Vec<Pilot> = starts
            .iter()
            .zip(&level)
            .map(|((id, home, speed, failsafe), z)| Pilot {
                id: *id,
                home: *home,
                z: *z,
                speed: *speed,
                w: mav::Writer::new(*id as u8, 191),
                rng: Rng::new(s.seed, 500 + *id as u64),
                me: None,
                mode: 0,
                phase: Phase::Climb,
                path: vec![],
                goal: (home.x, home.y),
                lanes: vec![],
                next: 0,
                next_plan: 0,
                contact: 0,
                failsafe_s: *failsafe,
                escape: vec![],
                tried: false,
                off: false,
                wait_since: None,
                back_since: None,
                bad: vec![],
                sure_since: None,
                sum: (Vec3::ZERO, 0.0, 0),
                first: None,
                reading: RADIO_NOISE,
                gps_sum: 0.0,
                gps: vec![],
                fix: true,
                clear: (home.x, home.y),
                gps_bad: vec![],
                turned: 0,
                after: Phase::Search,
            })
            .collect();
        if c.method == SearchMethod::Sweep {
            share_lanes(&mut pilots, &grid, &c);
        }
        Team {
            max_risk: if c.max_risk >= 0.0 { c.max_risk } else { risk },
            retreat: quiet.map(from_secs),
            stores: (0..nodes).map(|_| Store::new(nodes, &guess)).collect(),
            mates: vec![BTreeMap::new(); nodes],
            next_talk: (0..nodes as u64).map(|i| TALK * i / nodes as u64).collect(),
            again: vec![0; nodes],
            from_square: [vec![f32::NAN; m * k], vec![f32::NAN; if heed { m * k } else { 0 }]],
            heed,
            gps: s.gps.clone(),
            gps_failures: 0,
            gps_turned: 0,
            square_to_ground: vec![f32::NAN; m],
            between: vec![f32::NAN; k * k],
            to_ground: vec![f32::NAN; k],
            tx_dbm: s.network.tx_power_dbm,
            c,
            site,
            map,
            grid,
            guess,
            pilots,
            ground,
            backed_out: 0,
            progress: vec![],
            next_estimate: 0,
            started: from_secs(s.ground.start_at_s),
            top: level.last().copied().unwrap_or(0.0),
        }
    }

    fn pilot(&mut self, id: NodeId) -> Option<&mut Pilot> {
        self.pilots.iter_mut().find(|p| p.id == id)
    }

    /// A message from a drone's own autopilot.
    pub fn own(&mut self, id: NodeId, frame: &[u8]) {
        let site = self.site;
        let Some(p) = self.pilot(id) else { return };
        let Some(m) = mav::parse(frame).filter(|m| m.valid) else { return };
        match m.id {
            mav::GLOBAL_POSITION_INT => p.me = read(site, frame),
            mav::HEARTBEAT => p.mode = m.u32(0),
            _ => {}
        }
    }

    /// Something from the ground station reached this drone.
    pub fn heard_ground(&mut self, at: Time, id: NodeId) {
        if let Some(p) = self.pilot(id) {
            p.contact = p.contact.max(at);
        }
    }

    /// New readings of a drone's noise meters, and whether it has a GPS fix. Several are averaged
    /// into each report.
    pub fn measured(&mut self, now: Time, id: NodeId, dbm: f64, gps_dbm: f64, fix: bool) {
        let node = id as usize;
        let number = self.stores[node].reports[node].len() as u16;
        let Some(p) = self.pilot(id) else { return };
        p.reading = dbm;
        p.fix = fix;
        p.gps.push(gps_dbm);
        if p.gps.len() > 3 {
            p.gps.remove(0);
        }
        // Without a fix it does not know where a reading belongs.
        let Some((pos, _)) = p.me.filter(|_| fix && !matches!(p.phase, Phase::Climb | Phase::Blind | Phase::Down)) else {
            (p.sum, p.gps_sum, p.first) = ((Vec3::ZERO, 0.0, 0), 0.0, None);
            return;
        };
        p.gps_sum += gps_dbm;
        let first = *p.first.get_or_insert((pos, now));
        p.sum = (p.sum.0 + pos, p.sum.1 + dbm, p.sum.2 + 1);
        if (pos - first.0).norm() >= REPORT_M || secs(now - first.1) >= REPORT_S {
            let k = 1.0 / p.sum.2 as f64;
            let r = Report { node: id, number, pos: p.sum.0 * k, dbm: p.sum.1 * k, gps_dbm: p.gps_sum * k }.rounded();
            p.gps_sum = 0.0;
            p.sum = (Vec3::ZERO, 0.0, 0);
            p.first = None;
            self.stores[node].add(r, &mut self.guess);
        }
    }

    /// Messages to broadcast now. Each says where the sender is and which reports it has, and passes
    /// on some that its neighbours lack, so readings travel even through drones that meet only once.
    pub fn talk(&mut self, now: Time, mut airborne: impl FnMut(NodeId) -> bool) -> Vec<(NodeId, Vec<u8>)> {
        let mut out = vec![];
        for node in 0..self.stores.len() {
            if now < self.next_talk[node] {
                continue;
            }
            self.next_talk[node] += TALK;
            let id = node as NodeId;
            let (pos, goal, quiet, home) = if id == GROUND {
                (self.ground, (self.ground.x, self.ground.y), 0.0, false)
            } else {
                let Some(p) = self.pilots.iter().find(|p| p.id == id).filter(|_| airborne(id)) else { continue };
                let Some((pos, _)) = p.me else { continue };
                (pos, p.goal, secs(now.saturating_sub(p.contact)), matches!(p.phase, Phase::Home | Phase::Down))
            };
            let mine = &self.stores[node];
            let near: Vec<&Mate> = self.mates[node].values().filter(|m| m.at + STALE > now).collect();
            let mut b = vec![quiet.min(127.0) as u8 | if home { 128 } else { 0 }];
            for v in [pos.x, pos.y, pos.z, goal.0, goal.1] {
                b.extend((v.round() as i16).to_le_bytes());
            }
            for r in &mine.reports {
                b.extend((r.len() as u16).to_le_bytes());
            }
            // Oldest missing first, one from each drone in turn.
            let mut from: Vec<usize> = (0..mine.reports.len()).map(|d| near.iter().filter_map(|m| m.has.get(d)).map(|h| *h as usize).min().unwrap_or(usize::MAX)).collect();
            let mut left = REPORTS_IN_PACKET;
            while left > 0 {
                let before = left;
                for (d, f) in from.iter_mut().enumerate() {
                    if let Some(r) = mine.reports[d].get(*f).filter(|_| left > 0) {
                        r.put(&mut b);
                        *f += 1;
                        left -= 1;
                    }
                }
                if left == before {
                    break;
                }
            }
            // The ground station may hear this drone without being heard. Whatever it is last known
            // to lack is sent again in turn, some each time.
            if id != GROUND && self.mates[node].get(&GROUND).is_none_or(|m| m.at + STALE <= now) {
                let has = |d: usize| self.mates[node].get(&GROUND).map_or(0, |m| m.has[d] as usize);
                let list: Vec<&Report> = mine.reports.iter().enumerate().flat_map(|(d, r)| r.iter().skip(has(d))).collect();
                let at = if list.is_empty() { 0 } else { self.again[node] % list.len() };
                list.iter().skip(at).take(REPORTS_IN_PACKET / 2).for_each(|r| r.put(&mut b));
                self.again[node] = at + REPORTS_IN_PACKET / 2;
            }
            out.push((id, b));
        }
        out
    }

    pub fn hear(&mut self, at: Time, to: NodeId, from: NodeId, b: &[u8]) {
        let nodes = self.stores.len();
        let head = 11 + 2 * nodes;
        if b.len() < head {
            return;
        }
        let i = |k: usize| i16::from_le_bytes([b[k], b[k + 1]]) as f64;
        let mate = Mate {
            at,
            pos: v3(i(1), i(3), i(5)),
            goal: (i(7), i(9)),
            quiet_s: (b[0] & 127) as f64,
            going_home: b[0] & 128 != 0,
            has: (0..nodes).map(|d| u16::from_le_bytes([b[11 + 2 * d], b[12 + 2 * d]])).collect(),
        };
        self.mates[to as usize].insert(from, mate);
        for r in b[head..].chunks(Report::BYTES).filter_map(Report::get) {
            self.stores[to as usize].add(r, &mut self.guess);
        }
    }

    /// Commands for each drone's autopilot, and what is worth recording.
    pub fn tick(&mut self, now: Time, mut out: impl FnMut(NodeId, Vec<u8>), events: &mut Vec<Event>) {
        if now >= self.next_estimate {
            self.next_estimate = now + 2 * SECOND;
            let e = self.stores[0].estimate(&self.guess);
            self.progress.push((secs(now), e, self.stores[0].count()));
        }
        for k in 0..self.pilots.len() {
            if now >= self.pilots[k].next {
                self.pilots[k].next = now + TICK;
                for f in self.fly(now, k, events) {
                    out(self.pilots[k].id, f);
                }
            }
        }
    }

    fn fly(&mut self, now: Time, k: usize, events: &mut Vec<Event>) -> Vec<Vec<u8>> {
        let p = &mut self.pilots[k];
        let Some((pos, _)) = p.me else { return vec![] };
        let to_mode = |p: &mut Pilot, m: u32| vec![p.w.command(p.id as u8, mav::CMD_SET_MODE, 0, [1.0, m as f32, 0.0, 0.0, 0.0, 0.0, 0.0])];
        match p.phase {
            Phase::Down => return if p.mode == mav::MODE_GUIDED { to_mode(p, mav::MODE_LAND) } else { vec![] },
            Phase::Climb => {
                if p.mode != mav::MODE_AUTO || pos.z > p.z + 2.0 {
                    return vec![];
                }
                p.phase = Phase::Search;
                p.contact = p.contact.max(now);
                return to_mode(p, mav::MODE_GUIDED);
            }
            Phase::Blind => return self.fly_blind(now, k, pos, events),
            _ if self.heed && !p.fix => {
                self.gps_failures += 1;
                p.after = p.phase;
                p.phase = Phase::Blind;
                p.gps_bad.push((pos.x, pos.y));
                return self.fly_blind(now, k, pos, events);
            }
            // Its autopilot has decided something else, such as landing after a long silence.
            _ if p.mode == mav::MODE_LAND || p.mode == mav::MODE_RTL => {
                let why = if p.fix { format!("{:.0} s after last hearing the ground station", secs(now.saturating_sub(p.contact))) } else { "without GPS".into() };
                self.gps_failures += !p.fix as usize;
                events.push(Event(p.id, "search_over", format!("its autopilot took over, {why}")));
                p.phase = Phase::Down;
                return vec![];
            }
            _ if p.mode != mav::MODE_GUIDED => return to_mode(p, mav::MODE_GUIDED),
            _ => {}
        }
        let here = (pos.x, pos.y);
        let gap = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        let quiet = now.saturating_sub(p.contact);
        let near: Vec<Mate> = self.mates[p.id as usize].iter().filter(|(i, m)| **i != GROUND && m.at + STALE > now && gap((m.pos.x, m.pos.y), here) < 30.0).map(|(_, m)| m.clone()).collect();
        // Higher drones climb past first.
        if !p.off && p.phase == Phase::Search {
            let climbing = self.mates[p.id as usize].iter().any(|(i, m)| *i > p.id && m.at + STALE > now && m.pos.z > pos.z - 3.0 && gap((m.pos.x, m.pos.y), here) < 60.0);
            let late = secs(now) > secs(self.started) + 5.0 + (self.grid.z - self.top) / 2.0 + (-self.grid.z) / 1.5;
            if climbing && !late {
                let up = self.climb(k, pos);
                return self.steer(now, k, v3(0.0, 0.0, up));
            }
            p.off = true;
        }
        if self.heed {
            let level = p.gps.iter().sum::<f64>() / p.gps.len().max(1) as f64;
            if level < self.gps.back_below_dbm - 2.0 {
                p.clear = here;
            } else if level > self.gps.lost_above_dbm - GPS_TURN_DB && now > p.turned + 4 * SECOND {
                p.turned = now;
                p.gps_bad.push(here);
                p.path.clear();
                self.gps_turned += 1;
                events.push(Event(p.id, "gps_warning", format!("GPS jamming at {level:.0} dBm, turning back")));
            }
        }
        match p.phase {
            Phase::Search if self.retreat.is_some_and(|r| quiet > r) || (self.c.method == SearchMethod::Bold && quiet > 2 * SECOND && secs(quiet) + p.escape_s(&self.grid, pos) + RESERVE_S > p.failsafe_s) => {
                p.phase = Phase::Back;
                p.bad.push(here);
                p.back_since = None;
                p.path.clear();
                p.tried = false;
                self.backed_out += 1;
                events.push(Event(p.id, "backing_out", format!("heard nothing for {:.0} s, noise {:.0} dBm", secs(quiet), p.reading)));
            }
            Phase::Back => {
                if quiet > 2 * SECOND {
                    p.back_since = None;
                } else if now > *p.back_since.get_or_insert(now) + 2 * SECOND {
                    p.phase = Phase::Search;
                    p.path.clear();
                    p.next_plan = now;
                } else {
                    // Heard someone: stay put while making sure.
                    let up = self.climb(k, pos);
                    return self.steer(now, k, v3(0.0, 0.0, up));
                }
            }
            _ => {}
        }
        if self.pilots[k].phase == Phase::Search {
            self.time_to_go(now, k, events);
        }
        let p = &mut self.pilots[k];
        // Pass each point, and plan again at the end or every few seconds.
        while p.path.last().is_some_and(|t| gap(*t, here) < if p.path.len() > 1 { 5.0 } else { 2.0 }) {
            p.path.pop();
        }
        if p.phase == Phase::Home && gap(here, (p.home.x, p.home.y)) < 2.5 {
            // Not while a lower drone is passing underneath, unless it takes too long.
            let below = near.iter().any(|m| m.pos.z > pos.z && m.goal != (m.pos.x.round(), m.pos.y.round()) && gap((m.pos.x, m.pos.y), m.goal) > 5.0);
            let since = *p.wait_since.get_or_insert(now);
            if !below || now > since + 20 * SECOND {
                p.phase = Phase::Down;
                return to_mode(p, mav::MODE_LAND);
            }
            let up = self.climb(k, pos);
            return self.steer(now, k, v3(0.0, 0.0, up));
        }
        if p.path.is_empty() || (now >= p.next_plan && self.c.method != SearchMethod::Sweep) {
            p.next_plan = now + 6 * SECOND;
            self.plan(now, k);
        }
        let p = &self.pilots[k];
        let go = p.path.last().map_or(Vec3::ZERO, |t| {
            let d = v3(t.0 - pos.x, t.1 - pos.y, 0.0);
            // Slow down before a corner, so as not to swing wide into a building.
            let slow = match p.path.len() {
                1 => d.norm() * 0.6,
                n => {
                    let after = v3(p.path[n - 2].0 - t.0, p.path[n - 2].1 - t.1, 0.0);
                    let bend = d.dot(after) / (d.norm() * after.norm()).max(1e-6);
                    let through = if bend > 0.9 { p.speed } else { 1.5 + 2.0 * bend.max(0.0) };
                    (through * through + 3.0 * d.norm()).sqrt()
                }
            };
            d * (p.speed.min(slow.max(0.5)) / d.norm().max(1e-6))
        });
        let up = self.climb(k, pos);
        self.steer(now, k, v3(go.x, go.y, up))
    }

    /// Back towards where GPS last worked well. ArduPilot steers by its other sensors for some
    /// seconds, then lands. If the fix returns while it is still well up, it carries on.
    fn fly_blind(&mut self, now: Time, k: usize, pos: Vec3, events: &mut Vec<Event>) -> Vec<Vec<u8>> {
        let up = self.climb(k, pos);
        let p = &mut self.pilots[k];
        if p.fix {
            if p.home.z - pos.z < STILL_UP_M {
                return vec![]; // nearly down: finish landing
            }
            if p.mode != mav::MODE_GUIDED {
                return vec![p.w.command(p.id as u8, mav::CMD_SET_MODE, 0, [1.0, mav::MODE_GUIDED as f32, 0.0, 0.0, 0.0, 0.0, 0.0])];
            }
            p.phase = p.after;
            p.path.clear();
            p.next_plan = now;
            events.push(Event(p.id, "flying_on", "GPS is back".into()));
            return vec![];
        }
        if p.mode == mav::MODE_LAND {
            return vec![];
        }
        let d = v3(p.clear.0 - pos.x, p.clear.1 - pos.y, 0.0);
        let v = d * (p.speed.min(d.norm() * 0.6) / d.norm().max(1e-6));
        self.steer(now, k, v3(v.x, v.y, up))
    }

    fn climb(&self, k: usize, pos: Vec3) -> f64 {
        ((self.pilots[k].z - pos.z) * 0.8).clamp(-2.0, 2.0)
    }

    fn steer(&mut self, now: Time, k: usize, v: Vec3) -> Vec<Vec<u8>> {
        let p = &mut self.pilots[k];
        vec![p.w.velocity(p.id as u8, (now / 1_000_000) as u32, v)]
    }

    fn time_to_go(&mut self, now: Time, k: usize, events: &mut Vec<Event>) {
        let p = &mut self.pilots[k];
        let mut why = None;
        if now > self.started + from_secs(self.c.time_s) {
            why = Some("time is up".to_string());
        } else if self.c.method != SearchMethod::Sweep && now >= p.next_plan {
            let e = self.stores[p.id as usize].estimate(&self.guess);
            if e.radius_m > self.c.good_enough_m {
                p.sure_since = None;
            } else if now > *p.sure_since.get_or_insert(now) + 10 * SECOND {
                why = Some(format!("found it, within {:.0} m", e.radius_m));
            }
        }
        if let Some(why) = why {
            p.phase = Phase::Home;
            p.path.clear();
            events.push(Event(p.id, "heading_home", why));
        }
    }

    fn loss_from_square(&mut self, band: usize, s: usize, k: usize) -> f64 {
        let at = s * self.grid.at.len() + k;
        if self.from_square[band][at].is_nan() {
            let (n, e) = self.grid.at[k];
            self.from_square[band][at] = self.guess.to_drone(band, self.guess.squares.at[s], v3(n, e, self.grid.z)) as f32;
        }
        self.from_square[band][at] as f64
    }

    fn look_ahead(&mut self, now: Time, k: usize) -> Outlook {
        let id = self.pilots[k].id;
        let mut rng = self.pilots[k].rng.clone();
        let draws = self.stores[id as usize].draw(DRAWS, &self.guess, &mut rng);
        self.pilots[k].rng = rng;
        let n = self.grid.at.len();
        // Those that could pass on this drone's messages: the ground station, and teammates in touch.
        // They must be in reach both where they are and where they are going.
        let mates: Vec<(usize, usize)> =
            self.mates[id as usize].iter().filter(|(m, x)| **m != GROUND && x.at + STALE > now && x.quiet_s < 4.0 && !x.going_home).map(|(_, x)| (self.grid.nearest(x.pos), self.grid.nearest(v3(x.goal.0, x.goal.1, 0.0)))).collect();
        let noise: Vec<Vec<f64>> = draws.iter().map(|(s, p, _)| (0..n).map(|x| add_db(RADIO_NOISE, p - self.loss_from_square(0, *s, x))).collect()).collect();
        let bands = self.guess.bands.len();
        let gps: Vec<Vec<f64>> = draws.iter().filter(|_| bands > 1).map(|(s, _, p)| (0..n).map(|x| add_db(GPS_NOISE, p - self.loss_from_square(1, *s, x))).collect()).collect();
        let at_ground: Vec<f64> = draws
            .iter()
            .map(|(s, p, _)| {
                if self.square_to_ground[*s].is_nan() {
                    self.square_to_ground[*s] = self.guess.to_drone(0, self.guess.squares.at[*s], self.ground) as f32;
                }
                add_db(RADIO_NOISE, p - self.square_to_ground[*s] as f64)
            })
            .collect();
        // Fill in the losses that are needed below.
        for x in 0..n {
            let (north, east) = self.grid.at[x];
            let here = v3(north, east, self.grid.z);
            if self.to_ground[x].is_nan() {
                self.to_ground[x] = self.guess.between(here, self.ground) as f32;
            }
            for m in mates.iter().flat_map(|m| [m.0, m.1]) {
                if self.between[x * n + m].is_nan() {
                    let (mn, me) = self.grid.at[m];
                    let db = self.guess.between(here, v3(mn, me, self.grid.z)) as f32;
                    self.between[x * n + m] = db;
                    self.between[m * n + x] = db;
                }
            }
        }
        let reach = |loss: f32, a: f64, b: f64| {
            let signal = self.tx_dbm - loss as f64;
            signal > WEAKEST_DBM && signal - a.max(b) > MARGIN_DB
        };
        let ground_ok = |d: usize, x: usize| reach(self.to_ground[x], noise[d][x], at_ground[d]);
        let pair_ok = |d: usize, x: usize, y: usize| reach(self.between[x * n + y], noise[d][x], noise[d][y]);
        // For each possible jammer: which teammates have a way to the ground station that does not
        // need this drone. Otherwise two drones could each rely on the other and drift off together.
        let rooted: Vec<Vec<bool>> = (0..draws.len())
            .map(|d| {
                let mut ok: Vec<bool> = mates.iter().map(|m| ground_ok(d, m.0) && ground_ok(d, m.1)).collect();
                for _ in 0..mates.len() {
                    for i in 0..mates.len() {
                        ok[i] = ok[i] || (0..mates.len()).any(|j| ok[j] && pair_ok(d, mates[i].0, mates[j].0) && pair_ok(d, mates[i].1, mates[j].1));
                    }
                }
                ok
            })
            .collect();
        let (mut risk, mut worth) = (vec![0.0; n], vec![0.0; n]);
        for x in 0..n {
            let (north, east) = self.grid.at[x];
            let here = v3(north, east, self.grid.z);
            let mut good = 0.0;
            for (d, rooted) in rooted.iter().enumerate() {
                let relay = || mates.iter().zip(rooted).any(|(m, r)| *r && pair_ok(d, x, m.0) && pair_ok(d, x, m.1));
                good += (ground_ok(d, x) || relay()) as u8 as f64;
            }
            risk[x] = 1.0 - good / draws.len() as f64;
            if self.pilots[k].bad.iter().any(|b| (b.0 - north).hypot(b.1 - east) < BAD_SPOT_M) {
                risk[x] = 1.0;
            }
            // Where the possible jammers disagree most about the noise, a reading separates them best.
            let teaches = |list: &[Vec<f64>]| {
                let mean = list.iter().map(|v| v[x]).sum::<f64>() / list.len().max(1) as f64;
                let spread = list.iter().map(|v| (v[x] - mean).powi(2)).sum::<f64>() / list.len().max(1) as f64;
                0.5 * (1.0 + spread / (self.c.model_error_db.powi(2) + self.c.reading_error_db.powi(2))).ln()
            };
            worth[x] = self.stores[id as usize].news(here) * (teaches(&noise) + teaches(&gps) + 0.01);
        }
        let no_gps = (0..n)
            .map(|x| {
                let at = self.grid.at[x];
                if self.pilots[k].gps_bad.iter().any(|b| (b.0 - at.0).hypot(b.1 - at.1) < BAD_SPOT_M * 0.75) {
                    return 1.0;
                }
                gps.iter().filter(|g| g[x] > self.gps.lost_above_dbm - GPS_ROOM_DB).count() as f64 / gps.len().max(1) as f64
            })
            .collect();
        let direct = (0..n).map(|x| (0..draws.len()).filter(|d| ground_ok(*d, x)).count() as f64 / draws.len() as f64).collect();
        Outlook { risk, worth, direct, no_gps }
    }

    fn plan(&mut self, now: Time, k: usize) {
        let map = self.map.clone();
        let map = map.as_deref();
        let Some((pos, _)) = self.pilots[k].me else { return };
        let n = self.grid.at.len();
        let home = self.grid.nearest(self.pilots[k].home);
        let phase = self.pilots[k].phase;
        if phase == Phase::Back {
            // To the nearest place that should hear the ground station itself, and not one that it
            // has tried. Quickly, since its autopilot will land if the silence lasts.
            let o = self.look_ahead(now, k);
            let direct = &o.direct;
            let (metres, before) = self.grid.from(map, pos, &o.gps_detour());
            let p = &mut self.pilots[k];
            if p.path.is_empty() && p.goal != (p.home.x, p.home.y) && p.tried {
                p.bad.push((pos.x, pos.y));
            }
            p.tried = true;
            let tried = |x: usize| p.bad.iter().any(|b| (b.0 - self.grid.at[x].0).hypot(b.1 - self.grid.at[x].1) < BAD_SPOT_M);
            let likely: Vec<usize> = (0..n).filter(|x| direct[*x] > 0.7 && o.no_gps[*x] <= GPS_RISK && metres[*x].is_finite() && !tried(*x)).collect();
            let nearest = |list: Vec<usize>| list.into_iter().min_by(|a, b| metres[*a].total_cmp(&metres[*b]));
            // Best is one from which it could still get home before then, in case nobody answers.
            let from_home = self.grid.to_nearest(&[home]);
            let left = (p.failsafe_s - secs(now.saturating_sub(p.contact)) - RESERVE_S) * p.speed;
            let safe = nearest(likely.iter().copied().filter(|x| metres[*x] + from_home[*x] < left).collect());
            let to = safe.unwrap_or_else(|| if metres[home] < left + RESERVE_S * p.speed { home } else { nearest(likely).unwrap_or(home) });
            if metres[to].is_finite() { self.go(k, &before, to) } else { self.straight_home(k) }
            return;
        }
        if self.c.method == SearchMethod::Sweep {
            let next = if phase == Phase::Home { Some(home) } else { self.pilots[k].lanes.pop() };
            let Some(next) = next else {
                self.pilots[k].phase = Phase::Home;
                return;
            };
            let (metres, before) = self.grid.from(map, pos, &vec![0.0; n]);
            if metres[next].is_finite() {
                self.go(k, &before, next);
            } else if phase == Phase::Home {
                self.straight_home(k);
            }
            return;
        }
        let o = self.look_ahead(now, k);
        let detour = o.gps_detour();
        let Outlook { risk, worth, direct, no_gps } = o;
        if self.c.method == SearchMethod::Bold {
            let speed = self.pilots[k].speed;
            let good: Vec<usize> = (0..n).filter(|x| direct[*x] > 0.7).collect();
            self.pilots[k].escape = self.grid.to_nearest(&good).into_iter().map(|m| (m / speed).min(1e4)).collect();
        }
        // Risky places are worth a detour. Beyond that a careful drone will not choose them.
        let extra: Vec<f64> = risk.iter().zip(&detour).map(|(r, g)| g + if self.max_risk < 1.0 { 6.0 * (r - self.max_risk).max(0.0) } else { 0.0 }).collect();
        let (metres, before) = self.grid.from(map, pos, &extra);
        if phase == Phase::Home {
            if metres[home].is_finite() { self.go(k, &before, home) } else { self.straight_home(k) }
            return;
        }
        let p = &self.pilots[k];
        let others: Vec<(f64, f64)> = self.mates[p.id as usize].iter().filter(|(m, x)| **m != GROUND && x.at + STALE > now && !x.going_home).map(|(_, x)| x.goal).collect();
        let score = |x: usize| {
            let at = self.grid.at[x];
            let taken: f64 = others.iter().map(|g| 1.0 - (-((g.0 - at.0).powi(2) + (g.1 - at.1).powi(2)) / (2.0 * 100f64.powi(2))).exp()).product();
            // Keep to a choice unless another is clearly better.
            let kept = if (p.goal.0 - at.0).hypot(p.goal.1 - at.1) < 1.0 { 1.3 } else { 1.0 };
            worth[x] * (0.1 + 0.9 * taken) * kept / (metres[x] / p.speed + 10.0)
        };
        let open = (0..self.grid.inside).filter(|x| metres[*x].is_finite() && metres[*x] > 5.0);
        // A bold drone goes where it will hear nobody, but only as deep as it can be out again
        // before its autopilot gives up. What it reads there is sent on afterwards.
        let depth = (p.failsafe_s - RESERVE_S) / 2.0;
        let deep = |x: usize| p.escape.get(x).is_some_and(|t| *t > depth);
        let best = open.clone().filter(|x| risk[*x] <= self.max_risk && no_gps[*x] <= GPS_RISK && !deep(*x)).max_by(|a, b| score(*a).total_cmp(&score(*b)));
        // With nowhere safe to go, the least risky place nearby is best, or staying put.
        let best = best.or_else(|| {
            let bad = |x: &usize| risk[*x] + 3.0 * no_gps[*x] + metres[*x] / 2000.0;
            open.min_by(|a, b| bad(a).total_cmp(&bad(b)))
        });
        if let Some(x) = best {
            self.go(k, &before, x);
        }
    }

    fn go(&mut self, k: usize, before: &[usize], to: usize) {
        self.pilots[k].path = self.grid.path(before, to);
        self.pilots[k].goal = self.grid.at[to];
    }

    fn straight_home(&mut self, k: usize) {
        let p = &mut self.pilots[k];
        p.path = vec![(p.home.x, p.home.y)];
    }

    /// The ground station's map, as JSON for the viewer.
    pub fn drawing(&self) -> String {
        let Some((_, e, count)) = self.progress.last() else { return "null".into() };
        let top = e.chance.iter().copied().fold(0.0, f64::max);
        let mut cells: Vec<usize> = (0..e.chance.len()).filter(|i| e.chance[*i] > top * 0.03).collect();
        cells.sort_by(|a, b| e.chance[*b].total_cmp(&e.chance[*a]));
        cells.truncate(400);
        let list: Vec<String> = cells.iter().map(|i| { let q = self.guess.squares.at[*i]; format!("[{:.0},{:.0},{:.0},{:.2}]", q.x, q.y, -q.z - 2.0, e.chance[*i] / top) }).collect();
        let noise: Vec<String> = self.pilots.iter().map(|p| format!("{:.0}", p.reading)).collect();
        let gps: Vec<&str> = self.pilots.iter().map(|p| if p.fix { "1" } else { "0" }).collect();
        format!(
            "{{\"e\":[{:.0},{:.0},{:.0},{:.0}],\"n\":{count},\"side\":{:.1},\"c\":[{}],\"z\":[{}],\"g\":[{}],\"gj\":[{:.2},{:.0}]}}",
            e.north, e.east, e.radius_m, e.power_dbm, self.guess.squares.step, list.join(","), noise.join(","), gps.join(","), e.gps_chance, e.gps_dbm
        )
    }

    /// Compares the map with the truth and writes the result files. `ends` has one entry
    /// for every drone.
    pub fn finish(mut self, out: &Path, jammers: &Jammers, now_s: f64, ends: &[End]) -> Result<Summary> {
        let end = |id: NodeId| ends.iter().find(|e| e.id == id).expect("every drone has an end");
        let lost: Vec<NodeId> = self
            .pilots
            .iter()
            .filter(|p| {
                let e = end(p.id);
                e.flew && (e.crashed || !e.landed || (e.pos.x - p.home.x).hypot(e.pos.y - p.home.y) > 30.0)
            })
            .map(|p| p.id)
            .collect();
        let truth = |n: f64, e: f64| jammers.list.iter().map(|j| (j.pos.x - n).hypot(j.pos.y - e)).fold(f64::INFINITY, f64::min);
        let ground = self.stores[0].estimate(&self.guess);
        let at_ground = self.stores[0].count();
        let mut f = std::io::BufWriter::new(std::fs::File::create(out.join("search_progress.csv"))?);
        writeln!(f, "time_s,estimate_north_m,estimate_east_m,radius_m,power_dbm,error_m,reports")?;
        let mut since = None;
        for (t, e, count) in &self.progress {
            let error = truth(e.north, e.east);
            since = if error > 50.0 { None } else { since.or(Some(*t)) };
            writeln!(f, "{t:.1},{:.1},{:.1},{:.1},{:.1},{error:.1},{count}", e.north, e.east, e.radius_m, e.power_dbm)?;
        }
        f.flush()?;
        // Drones that came home hand over everything they recorded.
        let brought: Vec<Report> = self.pilots.iter().filter(|p| !lost.contains(&p.id)).flat_map(|p| self.stores[p.id as usize].reports.iter().flatten().copied()).collect();
        for r in brought {
            self.stores[0].add(r, &mut self.guess);
        }
        let after = self.stores[0].estimate(&self.guess);
        let mut f = std::io::BufWriter::new(std::fs::File::create(out.join("readings.csv"))?);
        writeln!(f, "drone,number,north_m,east_m,height_m,noise_dbm,gps_noise_dbm")?;
        for r in self.stores[0].reports.iter().flatten() {
            writeln!(f, "{},{},{:.0},{:.0},{:.0},{:.1},{:.1}", r.node, r.number, r.pos.x, r.pos.y, -r.pos.z, r.dbm, r.gps_dbm)?;
        }
        f.flush()?;

        // The map of how strong the jamming is, at the lowest drone's height.
        let nothing = dm_world::Empty;
        let world: &dyn World = self.map.as_deref().map_or(&nothing, |m| m);
        let top = v3(after.north, after.east, -self.map.as_ref().map_or(0.0, |m| m.top(after.north, after.east)) - 2.0);
        let places: Vec<Vec3> = self.guess.squares.at.iter().map(|q| v3(q.x, q.y, self.grid.z)).collect();
        let expected: Vec<Vec<f64>> = (0..self.guess.bands.len())
            .map(|b| {
                let (floor, power) = (self.guess.bands[b].floor, [after.power_dbm, after.gps_dbm][b]);
                let explained = |p: Vec3| add_db(floor, power - self.guess.to_drone(b, top, p));
                // How far the readings were from what the estimate explains, so that the map shows
                // what was really measured wherever a drone has been.
                let odd: Vec<(Vec3, f64)> = self.stores[0].reports.iter().flatten().map(|r| (r.pos, [r.dbm, r.gps_dbm][b] - explained(r.pos))).collect();
                places
                    .iter()
                    .map(|p| {
                        let (mut sum, mut weight) = (0.0, 0.3);
                        for (at, db) in &odd {
                            let w = (-(at.x - p.x).hypot(at.y - p.y).powi(2) / (2.0 * 25f64.powi(2))).exp();
                            sum += w * db;
                            weight += w;
                        }
                        (explained(*p) + sum / weight).max(floor)
                    })
                    .collect()
            })
            .collect();
        let truly: Vec<f64> = places.iter().map(|p| add_db(RADIO_NOISE, jammers.at(now_s, world, *p, v3(0.0, 0.0, -1.0)))).collect();
        let truly_gps: Vec<f64> = places.iter().map(|p| add_db(GPS_NOISE, jammers.gps_at(now_s, world, *p))).collect();
        // The part that is jammed both on the map and in truth, divided by all that is in either.
        let matching = |map: &[f64], real: &[f64], limit: f64| {
            let either = map.iter().zip(real).filter(|(a, b)| **a > limit || **b > limit).count();
            let both = map.iter().zip(real).filter(|(a, b)| **a > limit && **b > limit).count();
            if either == 0 { 1.0 } else { both as f64 / either as f64 }
        };
        let share = |real: &[f64], limit: f64| real.iter().filter(|v| **v > limit).count() as f64 / real.len() as f64;
        let mut f = std::io::BufWriter::new(std::fs::File::create(out.join("jamming_map.csv"))?);
        writeln!(f, "north_m,east_m,chance,expected_noise_dbm,true_noise_dbm,expected_gps_noise_dbm,true_gps_noise_dbm")?;
        for (i, p) in places.iter().enumerate() {
            let gps = expected.get(1).map_or(String::new(), |g| format!("{:.1}", g[i]));
            writeln!(f, "{:.0},{:.0},{:.5},{:.1},{:.1},{gps},{:.1}", p.x, p.y, after.chance[i], expected[0][i], truly[i], truly_gps[i])?;
        }
        f.flush()?;
        let near = jammers.list.iter().min_by(|a, b| (a.pos.x - ground.north).hypot(a.pos.y - ground.east).total_cmp(&(b.pos.x - ground.north).hypot(b.pos.y - ground.east)));
        let tenth = |x: f64| (x * 10.0).round() / 10.0;
        let thousandth = |x: f64| (x * 1000.0).round() / 1000.0;
        let error = truth(ground.north, ground.east);
        Ok(Summary {
            method: SearchMethodName(serde_json::to_value(self.c.method)?.as_str().unwrap_or("").into()),
            error_m: tenth(error.min(1e6)),
            error_after_landing_m: tenth(truth(after.north, after.east).min(1e6)),
            radius_m: tenth(ground.radius_m),
            inside_radius: error <= ground.radius_m,
            power_error_db: near.map_or(0.0, |j| tenth(ground.power_dbm - j.power_dbm)),
            jammed_area_match: thousandth(matching(&expected[0], &truly, self.c.jammed_above_dbm)),
            jammed_share: thousandth(share(&truly, self.c.jammed_above_dbm)),
            lost_without_gps: lost.iter().filter(|id| !end(**id).fix).count(),
            gps_failures: self.gps_failures,
            gps_turned_back: self.gps_turned,
            no_gps_area_match: expected.get(1).map(|g| thousandth(matching(g, &truly_gps, self.gps.lost_above_dbm))),
            no_gps_share: thousandth(share(&truly_gps, self.gps.lost_above_dbm)),
            within_50_m_after_s: since,
            drones: self.pilots.len(),
            drones_lost: lost.len(),
            never_flew: ends.iter().filter(|e| !e.flew && self.pilots.iter().any(|p| p.id == e.id)).count(),
            times_backed_out: self.backed_out,
            reports_at_ground: at_ground,
            reports_made: self.pilots.iter().map(|p| self.stores[p.id as usize].reports[p.id as usize].len()).sum(),
            last_landing_s: tenth(self.pilots.iter().filter(|p| !lost.contains(&p.id)).map(|p| end(p.id).at_s).fold(0.0, f64::max)),
            lost,
        })
    }
}

/// What a drone expects at each crossing.
struct Outlook {
    /// Chance of losing the link.
    risk: Vec<f64>,
    /// How much a reading would teach.
    worth: Vec<f64>,
    /// Chance of reaching the ground station without relays.
    direct: Vec<f64>,
    /// Chance that GPS fails there.
    no_gps: Vec<f64>,
}

impl Outlook {
    /// Makes ways through places without GPS far dearer than any way round.
    fn gps_detour(&self) -> Vec<f64> {
        self.no_gps.iter().map(|g| 30.0 * (g - GPS_RISK).max(0.0)).collect()
    }
}

/// How high each searching drone flies, as "down", lowest first. All are above the highest start.
pub fn heights(l: &Loaded, starts: impl Iterator<Item = Vec3>) -> Vec<f64> {
    let starts: Vec<Vec3> = starts.collect();
    let base = starts.iter().map(|s| s.z).fold(f64::INFINITY, f64::min);
    let c = &l.scenario.search;
    (0..starts.len()).map(|i| base - c.height_m - c.height_step_m * i as f64).collect()
}

/// Splits the area into north to south lanes, side by side for each drone.
fn share_lanes(pilots: &mut [Pilot], g: &Grid, c: &dm_config::Search) {
    let half = c.size_m / 2.0;
    let count = pilots.len();
    let each = ((c.size_m / PITCH / count as f64).round() as usize).max(1);
    let lanes = each * count;
    // Drones that start further west take the lanes further west.
    let mut order: Vec<usize> = (0..count).collect();
    order.sort_by(|a, b| pilots[*a].home.y.total_cmp(&pilots[*b].home.y));
    for (rank, k) in order.into_iter().enumerate() {
        let mut stops: Vec<usize> = vec![];
        for j in 0..each {
            let east = c.centre[1] - half + c.size_m * ((rank * each + j) as f64 + 0.5) / lanes as f64;
            let rows = (c.size_m / PITCH) as usize;
            let mut line: Vec<usize> = (0..=rows).map(|r| g.nearest(v3(c.centre[0] - half + r as f64 * PITCH, east, 0.0))).collect();
            if j % 2 == 1 {
                line.reverse();
            }
            stops.extend(line);
        }
        // Start from the nearer end.
        let (a, b) = (g.at[stops[0]], g.at[*stops.last().unwrap()]);
        let from = |p: (f64, f64)| (p.0 - pilots[k].home.x).hypot(p.1 - pilots[k].home.y);
        if from(a) <= from(b) {
            stops.reverse();
        }
        stops.dedup();
        pilots[k].lanes = stops;
    }
}
