//! Keeping drones apart.
//!
//! `Encounters` is the referee: it sees where drones really are and records near misses and
//! collisions. `Agree` is one drone's own computer: it knows only what the radio has told it, and
//! follows a rule that every drone shares, so that the two sides of a conflict never both move.
use dm_config::{Avoid, Avoidance, Collisions};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::{mavlink as mav, secs, NodeId, Time, SECOND};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Serialize, Clone, Copy)]
pub struct Encounter {
    pub start_s: f64,
    pub a: NodeId,
    pub b: NodeId,
    pub closest_m: f64,
    pub closest_at_s: f64,
    pub collided: bool,
}

#[derive(Debug, Default, Serialize)]
pub struct Separation {
    /// Closest that any two flying drones came, middle to middle.
    pub closest_m: Option<f64>,
    pub near_misses: usize,
    pub collisions: usize,
    /// Times a drone changed course to avoid another.
    pub avoided: usize,
}

pub struct Encounters {
    c: Collisions,
    open: BTreeMap<(usize, usize), Encounter>,
    pub done: Vec<Encounter>,
    closest: f64,
}

impl Encounters {
    pub fn new(c: &Collisions) -> Encounters {
        Encounters { c: c.clone(), open: BTreeMap::new(), done: vec![], closest: f64::INFINITY }
    }

    /// `at` holds the position of each drone that is flying. Returns the pairs that just collided.
    pub fn update(&mut self, now: Time, at: &[Option<Vec3>]) -> Vec<(usize, usize)> {
        let mut hits = vec![];
        for i in 0..at.len() {
            let Some(p) = at[i] else { continue };
            for (j, q) in at.iter().enumerate().skip(i + 1) {
                let Some(q) = *q else { continue };
                let near = self.c.near_miss_m;
                if (p.x - q.x).abs() > near && self.closest < near {
                    continue;
                }
                let d = (p - q).norm();
                self.closest = self.closest.min(d);
                if d >= near {
                    continue;
                }
                let new = Encounter { start_s: secs(now), a: i as NodeId + 1, b: j as NodeId + 1, closest_m: d, closest_at_s: secs(now), collided: false };
                let e = self.open.entry((i, j)).or_insert(new);
                if d < e.closest_m {
                    (e.closest_m, e.closest_at_s) = (d, secs(now));
                }
                if d < self.c.drone_size_m && self.c.enabled && !e.collided {
                    e.collided = true;
                    hits.push((i, j));
                }
            }
        }
        let near = self.c.near_miss_m;
        let over: Vec<(usize, usize)> =
            self.open.iter().filter(|((i, j), _)| !matches!((at[*i], at[*j]), (Some(p), Some(q)) if (p - q).norm() < near)).map(|(k, _)| *k).collect();
        self.done.extend(over.iter().filter_map(|k| self.open.remove(k)));
        hits
    }

    pub fn finish(&mut self, avoided: usize) -> Separation {
        self.done.extend(std::mem::take(&mut self.open).into_values());
        self.done.sort_by(|x, y| x.start_s.total_cmp(&y.start_s).then((x.a, x.b).cmp(&(y.a, y.b))));
        for e in &mut self.done {
            e.closest_m = (e.closest_m * 100.0).round() / 100.0;
        }
        Separation {
            closest_m: self.closest.is_finite().then(|| (self.closest * 100.0).round() / 100.0),
            near_misses: self.done.iter().filter(|e| !e.collided).count(),
            collisions: self.done.iter().filter(|e| e.collided).count(),
            avoided,
        }
    }
}

/// What a drone adds to its shared position, so that others know its plans: 4 bytes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Intent {
    /// It cannot or will not give way: it follows a leader, or has no way to steer.
    pub fixed: bool,
    /// Height it is moving to in order to avoid someone, in metres above the site.
    pub height: Option<f64>,
}

const MARK: u8 = 0xA7;

impl Intent {
    pub fn add_to(self, payload: &mut Vec<u8>) {
        let h = self.height.map_or(i16::MIN, |h| (h * 10.0).round().clamp(-32000.0, 32000.0) as i16);
        payload.push(MARK);
        payload.push(self.fixed as u8);
        payload.extend(h.to_le_bytes());
    }
    /// Splits a shared position into ArduPilot's own message and the intent, if there is one.
    pub fn split(payload: &[u8]) -> (&[u8], Option<Intent>) {
        match payload.len().checked_sub(4) {
            Some(k) if payload[k] == MARK && mav::parse(&payload[..k]).is_some_and(|m| m.valid) => {
                let h = i16::from_le_bytes([payload[k + 2], payload[k + 3]]);
                (&payload[..k], Some(Intent { fixed: payload[k + 1] == 1, height: (h != i16::MIN).then_some(h as f64 / 10.0) }))
            }
            _ => (payload, None),
        }
    }
}

#[derive(Clone, Copy)]
struct Track {
    at: Time,
    pos: Vec3,
    vel: Vec3,
    intent: Intent,
}

pub(crate) fn read(site: Geo, frame: &[u8]) -> Option<(Vec3, Vec3)> {
    let m = mav::parse(frame).filter(|m| m.valid && m.id == mav::GLOBAL_POSITION_INT)?;
    let deg = |at| m.u32(at) as i32 as f64 / 1e7;
    let g = Geo { lat_deg: deg(4), lon_deg: deg(8), alt_m: m.u32(12) as i32 as f64 / 1000.0 };
    let v = |at| m.u16(at) as i16 as f64 / 100.0;
    Some((site.ned(g), v3(v(20), v(22), v(24))))
}

/// Positions older than this say little about where a drone is now.
const TOO_OLD: Time = 3 * SECOND;
/// Time without a conflict before going back to the planned height.
const SETTLE: Time = 2 * SECOND;
const CLIMB: f64 = 2.5;
const EVERY: Time = SECOND / 10;

pub struct Agree {
    id: NodeId,
    c: Avoidance,
    site: Geo,
    fixed: bool,
    speed: f64,
    /// Route and home, relative to the site.
    way: Vec<Vec3>,
    w: mav::Writer,
    me: Option<(Vec3, Vec3)>,
    mission: u16,
    heard: BTreeMap<NodeId, Track>,
    /// Height now being used to avoid someone.
    going: Option<f64>,
    /// On its way back to the height of its route.
    back: bool,
    route_height: f64,
    clear_since: Time,
    next: Time,
    mode: u32,
    pub avoided: usize,
}

impl Agree {
    pub fn new(id: NodeId, c: &Avoidance, site: Geo, fixed: bool, speed: f64, way: Vec<Vec3>) -> Agree {
        Agree {
            id,
            c: c.clone(),
            site,
            fixed,
            speed,
            way,
            w: mav::Writer::new(id as u8, 191),
            me: None,
            mission: 0,
            heard: BTreeMap::new(),
            going: None,
            back: false,
            route_height: 0.0,
            clear_since: 0,
            next: 0,
            mode: 0,
            avoided: 0,
        }
    }

    pub fn intent(&self) -> Intent {
        Intent { fixed: self.fixed, height: self.going.or(self.back.then_some(self.route_height)) }
    }

    /// A message from this drone's own autopilot.
    pub fn own(&mut self, frame: &[u8]) {
        let Some(m) = mav::parse(frame).filter(|m| m.valid) else { return };
        match m.id {
            mav::GLOBAL_POSITION_INT => self.me = read(self.site, frame),
            mav::MISSION_CURRENT => self.mission = m.u16(0),
            mav::HEARTBEAT => self.mode = m.u32(0),
            _ => {}
        }
    }

    /// Another drone's position, heard over the radio.
    pub fn hear(&mut self, at: Time, from: NodeId, frame: &[u8], intent: Option<Intent>) {
        if let Some((pos, vel)) = read(self.site, frame) {
            // Without an intent, assume it will not give way.
            self.heard.insert(from, Track { at, pos, vel, intent: intent.unwrap_or(Intent { fixed: true, height: None }) });
        }
    }

    /// The same rule on every drone: those that cannot steer go first, then the lowest number.
    fn gives_way_to(&self, other: NodeId, t: &Track) -> bool {
        (!t.intent.fixed, other) < (!self.fixed, self.id)
    }

    /// Whether the paths come too close, seen from above, within the time looked ahead, and how
    /// soon they are closest.
    fn crosses(&self, now: Time, t: &Track, pos: Vec3, vel: Vec3) -> Option<f64> {
        let age = secs(now - t.at);
        let gap = v3(t.pos.x + t.vel.x * age - pos.x, t.pos.y + t.vel.y * age - pos.y, 0.0);
        let rate = v3(t.vel.x - vel.x, t.vel.y - vel.y, 0.0);
        let square = rate.dot(rate);
        let when = if square < 0.01 { 0.0 } else { (-gap.dot(rate) / square).clamp(0.0, self.c.look_ahead_s) };
        // Old news is less certain, so more room is kept.
        ((gap + rate * when).norm() < self.c.distance_m + age).then_some(when)
    }

    /// Commands for this drone's autopilot. `now` only moves forward.
    pub fn tick(&mut self, now: Time, out: &mut Vec<Vec<u8>>) {
        if now < self.next {
            return;
        }
        self.next = now + EVERY;
        let Some((pos, vel)) = self.me else { return };
        let ours = self.mode == mav::MODE_AUTO || (self.mode == mav::MODE_GUIDED && self.going.is_some());
        if self.fixed || !ours || (self.going.is_none() && (self.mission < 3 || -pos.z < 3.0)) {
            // Taking off, landing, flown by hand or failing safe: leave it alone.
            if !ours {
                self.going = None;
                self.back = false;
            }
            return;
        }
        self.heard.retain(|_, t| t.at + TOO_OLD > now);
        let item = (self.mission as usize).saturating_sub(3);
        let home = self.way.len().saturating_sub(1);
        let over_home = self.way.last().is_some_and(|h| (h.x - pos.x).hypot(h.y - pos.y) < 3.0);
        if self.going.is_none() && (item > home || (item == home && over_home)) {
            return; // landing
        }
        let target = self.way.get(item).or(self.way.last()).copied().unwrap_or(pos);
        let ahead = v3(target.x - pos.x, target.y - pos.y, 0.0);
        let left = ahead.norm();
        // The way it wants to go, whatever it is doing at this moment.
        let want = if left > 1.0 { ahead * (self.speed.min(left / 1.5) / left) } else { Vec3::ZERO };
        let course = if self.going.is_some() { want } else { vel };

        let height = -pos.z;
        let base = -target.z;
        self.route_height = base;
        let space = self.c.height_m;
        // Every height that a drone is at, is going to, or will pass on the way.
        let span = |t: &Track| {
            let (at, to) = (-t.pos.z, t.intent.height.unwrap_or(-t.pos.z));
            (at.min(to), at.max(to))
        };
        let apart = |a: (f64, f64), b: (f64, f64)| (b.0 - a.1).max(a.0 - b.1) >= space;
        let near: Vec<(NodeId, Track, f64)> =
            self.heard.iter().filter_map(|(id, t)| self.crosses(now, t, pos, course).map(|when| (*id, *t, when))).collect();
        // Would its own plan bring it too close to someone it must give way to?
        let plan = (height.min(base), height.max(base));
        let blocked = near.iter().any(|(id, t, _)| self.gives_way_to(*id, t) && !apart(span(t), plan));
        if self.going.is_none() {
            if !blocked {
                if (height - base).abs() < 1.0 {
                    self.back = false;
                }
                return;
            }
            self.avoided += 1;
        }
        // Nor may it drop or climb through anyone at all. Until the way is clear it can carry on
        // along its route at the height it has.
        let passing = near.iter().any(|(_, t, _)| !apart(span(t), plan));
        if blocked || passing {
            self.clear_since = now;
        } else if now > self.clear_since + SETTLE {
            self.going = None;
            self.back = true;
            out.push(self.w.command(self.id as u8, mav::CMD_SET_MODE, 0, [1.0, mav::MODE_AUTO as f32, 0.0, 0.0, 0.0, 0.0, 0.0]));
            return;
        }
        // Every drone lists the same heights: its route's, one up, one down, two up and so on. Each
        // starts from the place that matches its rank among those nearby, so they mostly choose
        // different heights at the first try. After that, the one of lower rank moves on.
        let goal = |t: &Track| t.intent.height.unwrap_or(-t.pos.z);
        let ahead_of_me: Vec<f64> = near.iter().filter(|(id, t, _)| self.gives_way_to(*id, t)).map(|(_, t, _)| goal(t)).collect();
        let free = |h: f64| h > 10.0 && ahead_of_me.iter().all(|g| (g - h).abs() >= space);
        let step = |k: usize| base + (space + 1.0) * if k % 2 == 1 { k.div_ceil(2) as f64 } else { -((k / 2) as f64) };
        let pick = match self.going {
            Some(h) if free(h) => h,
            _ => {
                let rank = ahead_of_me.len();
                (rank..rank + 40).chain(1..rank).map(step).find(|h| free(*h)).unwrap_or(base + 20.0 * (space + 1.0))
            }
        };
        if self.mode != mav::MODE_GUIDED {
            out.push(self.w.command(self.id as u8, mav::CMD_SET_MODE, 0, [1.0, mav::MODE_GUIDED as f32, 0.0, 0.0, 0.0, 0.0, 0.0]));
        }
        self.going = Some(pick);
        // Change height, but stop short of anyone who will be here before it has passed them, and
        // back off from anyone already nearer than that.
        let up = pick > height;
        let (mut floor, mut ceiling) = (f64::MIN, f64::MAX);
        for (_, t, when) in &near {
            let (low, high) = span(t);
            let at = -t.pos.z;
            if (at - height).abs() < 1.0 {
                continue; // level with it already: leaving is what matters
            }
            let above = at > height;
            let past = if above { high + space - height } else { height - low + space };
            if *when > past / CLIMB + 2.0 {
                continue;
            }
            if above {
                ceiling = ceiling.min(if low > height { low } else { at } - space);
            } else {
                floor = floor.max(if high < height { high } else { at } + space);
            }
        }
        let limit = if up { pick.min(ceiling.max(floor.min(height))) } else { pick.max(floor.min(ceiling.max(height))) };
        // Someone with priority at this same height: also slow down, so as not to meet them first.
        let soonest = near.iter().filter(|(id, t, _)| self.gives_way_to(*id, t) && !apart(span(t), (height, height))).map(|n| n.2).fold(f64::INFINITY, f64::min);
        let needs = (pick - height).abs().min(2.0 * space) / CLIMB + 1.0;
        let slow = ((soonest - needs) / 2.0).clamp(0.0, 1.0);
        // Someone who should give way but has not managed to yet: brake rather than insist.
        let stuck = near.iter().filter(|(id, t, when)| *when > 0.0 && !self.gives_way_to(*id, t) && !apart(span(t), (height, height))).map(|n| n.2).fold(f64::INFINITY, f64::min);
        let slow = slow.min(((stuck - 1.5) / 1.5).clamp(0.1, 1.0));
        let mut v = v3(want.x * slow, want.y * slow, 0.0);
        // Last resort, for a crowd where nobody can change height: keep to one side of anyone level
        // and close. All turn the same way, so they circle round each other.
        let room = self.c.distance_m * 0.7;
        for t in self.heard.values() {
            let there = t.pos + t.vel * secs(now - t.at);
            let gap = v3(pos.x - there.x, pos.y - there.y, 0.0);
            let far = gap.norm();
            if far > room || far < 1e-3 || (pos.z - there.z).abs() > space - 0.5 {
                continue;
            }
            let away = gap * (1.0 / far);
            v = v - away * v.dot(away).min(0.0);
            v += (away + v3(-away.y, away.x, 0.0)) * ((room - far) * 0.6);
        }
        let v = v * (self.speed / v.norm().max(self.speed));
        let v = v3(v.x, v.y, -(limit - height).clamp(-CLIMB, CLIMB));
        out.push(self.w.velocity(self.id as u8, (now / 1_000_000) as u32, v));
    }
}

/// ArduPilot settings for its own avoidance.
pub fn ardupilot_params(c: &Avoidance, follower: bool) -> Vec<(&'static str, f64)> {
    if c.method != Avoid::Ardupilot || follower {
        return vec![];
    }
    vec![
        ("AVD_ENABLE", 1.0),
        ("DEV_OPTIONS", 1.0), // use positions from other drones, not only aircraft transponders
        ("AVD_F_ACTION", 4.0), // move at right angles to the other's path
        ("AVD_F_RCVRY", 1.0),  // then go back to what it was doing
        ("AVD_F_TIME", c.look_ahead_s),
        ("AVD_F_DIST_XY", c.distance_m),
        ("AVD_F_DIST_Z", c.height_m),
        ("AVD_W_TIME", c.look_ahead_s * 1.5),
        ("AVD_W_DIST_XY", c.distance_m * 1.5),
        ("AVD_W_DIST_Z", c.height_m * 1.5),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    const SITE: Geo = Geo { lat_deg: 51.5, lon_deg: -0.1, alt_m: 20.0 };

    fn frame(id: u8, p: Vec3, v: Vec3) -> Vec<u8> {
        mav::Writer::new(id, 1).position(0, SITE.offset(p), -p.z, v)
    }

    #[test]
    fn intent_travels_with_a_position() {
        let f = frame(2, v3(10.0, 20.0, -30.0), v3(1.0, -2.0, 0.0));
        for i in [Intent { fixed: false, height: Some(42.3) }, Intent { fixed: true, height: None }] {
            let mut p = f.clone();
            i.add_to(&mut p);
            assert_eq!(Intent::split(&p), (&f[..], Some(i)));
        }
        assert_eq!(Intent::split(&f), (&f[..], None));
        let (p, v) = read(SITE, &f).unwrap();
        assert!((p - v3(10.0, 20.0, -30.0)).norm() < 0.03 && (v - v3(1.0, -2.0, 0.0)).norm() < 0.02);
    }

    /// Ideal drones that do exactly what they are told, to test the rule on its own.
    fn fly(starts: &[(Vec3, Vec3)], share: Time) -> (f64, usize) {
        fly_like(starts, share, &vec![(10.0, 0.0); starts.len()], 0.0)
    }

    /// The same with a speed and a waiting time for each drone, which take `lag` seconds to change
    /// their speed.
    fn fly_like(starts: &[(Vec3, Vec3)], share: Time, how: &[(f64, f64)], lag: f64) -> (f64, usize) {
        let c = Avoidance { method: Avoid::Agree, ..Default::default() };
        let mut pos: Vec<Vec3> = starts.iter().map(|s| s.0).collect();
        let mut brains: Vec<Agree> = starts.iter().enumerate().map(|(i, s)| Agree::new(i as u16 + 1, &c, SITE, false, how[i].0, vec![s.1])).collect();
        let mut vel = vec![Vec3::ZERO; starts.len()];
        let mut modes = vec![mav::MODE_AUTO; starts.len()];
        let mut told = vec![Vec3::ZERO; starts.len()];
        let mut ref_ = Encounters::new(&Default::default());
        for k in 0..6000u64 {
            let now = k * SECOND / 50;
            let wish: Vec<Vec3> = (0..pos.len())
                .map(|i| {
                    if modes[i] == mav::MODE_GUIDED { return told[i] }
                    if secs(now) < how[i].1 { return Vec3::ZERO }
                    let gap = starts[i].1 - pos[i];
                    if gap.norm() < 0.5 { Vec3::ZERO } else { gap * (how[i].0.min(gap.norm() * 2.0) / gap.norm()) }
                })
                .collect();
            for i in 0..pos.len() {
                let gap = wish[i] - vel[i];
                vel[i] += gap * if lag > 0.0 { 0.02 / lag } else { 1.0 };
                pos[i] += vel[i] * 0.02;
                let mut w = mav::Writer::new(i as u8 + 1, 1);
                let f = frame(i as u8 + 1, pos[i], vel[i]);
                brains[i].own(&f);
                brains[i].own(&w.heartbeat(2, 3, 209, modes[i]));
                brains[i].mission = 3;
                if now % share == 0 {
                    for j in (0..pos.len()).filter(|j| *j != i) {
                        let intent = brains[i].intent();
                        brains[j].hear(now, i as u16 + 1, &f, Some(intent));
                    }
                }
            }
            for i in 0..pos.len() {
                let mut out = vec![];
                brains[i].tick(now, &mut out);
                for m in out.iter().filter_map(|f| mav::parse(f)) {
                    match m.id {
                        mav::COMMAND_LONG => modes[i] = m.f32(4) as u32,
                        _ => told[i] = v3(m.f32(16) as f64, m.f32(20) as f64, m.f32(24) as f64),
                    }
                }
            }
            ref_.update(now, &pos.iter().map(|p| Some(*p)).collect::<Vec<_>>());
        }
        for (p, s) in pos.iter().zip(starts) {
            assert!((*p - s.1).norm() < 1.0, "did not arrive: {p:?} {:?}", s.1);
        }
        (ref_.finish(0).closest_m.unwrap(), brains.iter().map(|b| b.avoided).sum())
    }

    #[test]
    fn head_on() {
        let h = v3(0.0, 0.0, -30.0);
        let (closest, moved) = fly(&[(h, v3(200.0, 0.0, -30.0)), (v3(200.0, 0.0, -30.0), h)], SECOND / 5);
        assert!(closest > 4.0 && moved == 1, "{closest} m, {moved} moved");
    }
    #[test]
    fn ten_swap_places() {
        let at = |k: f64| { let (s, c) = (k * std::f64::consts::TAU / 10.0).sin_cos(); v3(100.0 * c, 100.0 * s, -40.0) };
        let starts: Vec<(Vec3, Vec3)> = (0..10).map(|k| (at(k as f64), at(k as f64 + 5.0))).collect();
        let (closest, _) = fly(&starts, SECOND / 5);
        assert!(closest > 2.0, "{closest} m");
    }
    #[test]
    fn many_different_swaps() {
        let mut rng = dm_core::rng::Rng::new(1, 1);
        let mut results: Vec<(f64, u32)> = (0..300)
            .map(|run| {
                let at = |k: usize| { let (s, c) = (k as f64 * std::f64::consts::TAU / 10.0).sin_cos(); (100.0 * c, 100.0 * s) };
                let starts: Vec<(Vec3, Vec3)> = (0..10)
                    .map(|k| {
                        let (a, b, z) = (at(k), at(k + 5), -39.0 - 2.0 * rng.uniform());
                        (v3(a.0, a.1, z), v3(b.0, b.1, z))
                    })
                    .collect();
                let how: Vec<(f64, f64)> = (0..10).map(|_| (6.0 + 4.0 * rng.uniform(), 4.0 * rng.uniform())).collect();
                (fly_like(&starts, SECOND / 5, &how, 0.4).0, run)
            })
            .collect();
        results.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(results[0].0 > 2.0, "{:?}", &results[..5]);
    }
    #[test]
    fn passing_well_clear_changes_nothing() {
        let (_, moved) = fly(&[(v3(0.0, 0.0, -30.0), v3(200.0, 0.0, -30.0)), (v3(200.0, 30.0, -30.0), v3(0.0, 30.0, -30.0))], SECOND / 5);
        assert_eq!(moved, 0);
    }
}
