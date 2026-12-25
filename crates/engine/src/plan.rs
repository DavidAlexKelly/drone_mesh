//! Where each drone starts and which way it goes, fitted to the map.
use crate::mission;
use dm_config::{Finish, Loaded};
use dm_core::math::{v3, Vec3};
use dm_core::World;
use dm_world::Map;

pub struct Plan {
    pub start: Vec3,
    /// Waypoints relative to the site, with waiting times. Empty for a mission file.
    pub route: Vec<(Vec3, f64)>,
}

/// ArduPilot comes home at this height, or higher if it is already higher.
const HOME_HEIGHT: f64 = 15.0;
/// Room left at each side when looking for something to clear.
const SIDE: f64 = 4.0;

/// One plan per drone. With `world.keep_clear_m` set, drones that would start inside or beside a
/// building start at the nearest open place instead, and routes are lifted over what is below.
pub fn plans(l: &Loaded, map: Option<&Map>) -> Vec<Plan> {
    let clear = l.scenario.world.keep_clear_m;
    let ground = |n: f64, e: f64| map.map_or(0.0, |m| m.ground(n, e));
    let mut out: Vec<Plan> = vec![];
    let searching = l.scenario.search.method != dm_config::SearchMethod::Off;
    for g in &l.scenario.vehicles {
        for i in 0..g.count {
            let [mut n, mut e] = g.formation.position(i);
            if let Some(m) = map.filter(|_| clear > 0.0) {
                (n, e) = open_place(m, n, e, &out);
            }
            let start = v3(n, e, -ground(n, e));
            let mut route = if g.route.is_empty() { vec![] } else { mission::waypoints(g, start) };
            if let Some(m) = map.filter(|_| clear > 0.0 && !route.is_empty()) {
                lift(m, start, &mut route, g.finish == Finish::Rtl, clear);
            }
            out.push(Plan { start, route });
        }
    }
    if searching {
        // Straight up to its own height, then wait for the search to take over.
        let who: Vec<bool> = l.scenario.vehicles.iter().flat_map(|g| std::iter::repeat_n(g.searches(), g.count)).collect();
        let z = crate::search::heights(l, out.iter().zip(&who).filter(|p| *p.1).map(|p| p.0.start));
        for ((p, _), z) in out.iter_mut().zip(&who).filter(|p| *p.1).zip(z) {
            p.route = vec![(v3(p.start.x, p.start.y, z), 30_000.0)];
        }
    }
    out
}

fn open_place(m: &Map, n: f64, e: f64, taken: &[Plan]) -> (f64, f64) {
    let free = |n: f64, e: f64| {
        let z = -m.ground(n, e) - 1.0;
        taken.iter().all(|p| (p.start.x - n).hypot(p.start.y - e) > 3.0)
            && [(0.0, 0.0), (SIDE, 0.0), (-SIDE, 0.0), (0.0, SIDE), (0.0, -SIDE)].iter().all(|d| !m.inside_building(v3(n + d.0, e + d.1, z)))
    };
    for ring in 0..200 {
        let r = ring as f64 * 3.0;
        for k in 0..(ring * 6).max(1) {
            let (s, c) = (k as f64 / (ring * 6).max(1) as f64 * std::f64::consts::TAU).sin_cos();
            if free(n + r * c, e + r * s) {
                return (n + r * c, e + r * s);
            }
        }
    }
    (n, e)
}

/// The highest thing below a straight line, seen from above, plus the space wanted over it.
fn needed(m: &Map, a: Vec3, b: Vec3, clear: f64) -> f64 {
    let (dn, de) = (b.x - a.x, b.y - a.y);
    let length = dn.hypot(de);
    let k = (length / 2.0).ceil().max(1.0);
    let side = if length > 0.0 { (-de / length * SIDE, dn / length * SIDE) } else { (SIDE, 0.0) };
    (0..=k as usize)
        .flat_map(|i| {
            let (n, e) = (a.x + dn * i as f64 / k, a.y + de * i as f64 / k);
            [(n, e), (n + side.0, e + side.1), (n - side.0, e - side.1)]
        })
        .map(|(n, e)| m.top(n, e))
        .fold(f64::MIN, f64::max)
        + clear
}

/// Raises both ends of every leg until the whole leg is clear.
fn lift(m: &Map, start: Vec3, route: &mut [(Vec3, f64)], home: bool, clear: f64) {
    let last = route.len() - 1;
    let mut want = vec![f64::MIN; route.len()];
    for i in 0..route.len() {
        let from = if i == 0 { start } else { route[i - 1].0 };
        let h = needed(m, from, route[i].0, clear);
        want[i] = want[i].max(h);
        if i > 0 {
            want[i - 1] = want[i - 1].max(h);
        }
    }
    if home {
        want[last] = want[last].max(needed(m, route[last].0, start, clear));
    }
    for (r, h) in route.iter_mut().zip(want) {
        r.0.z = r.0.z.min(-h);
    }
}

/// Routes that pass through a building or the ground, in words. ArduPilot does not look ahead, so
/// a drone would fly straight into them.
pub fn route_problems(l: &Loaded, map: &Map) -> Vec<String> {
    let mut out = vec![];
    let finish: Vec<Finish> = l.scenario.vehicles.iter().flat_map(|g| std::iter::repeat_n(g.finish, g.count)).collect();
    for (i, p) in plans(l, Some(map)).into_iter().enumerate() {
        let id = i as u16 + 1;
        // Followers go where their leader goes, and mission files are not checked.
        if p.route.is_empty() || l.scenario.drone_messages.follow.iter().any(|f| f.drone == id) {
            continue;
        }
        let start = p.start;
        if map.inside_building(start) {
            out.push(format!("drone {id} starts inside a building, at {:.0} m north, {:.0} m east", start.x, start.y));
            continue;
        }
        let first = v3(start.x, start.y, p.route[0].0.z);
        let mut points = vec![first];
        points.extend(p.route.iter().map(|r| r.0));
        if finish[i] == Finish::Rtl {
            let last = p.route.last().unwrap().0;
            points.push(v3(start.x, start.y, last.z.min(start.z - HOME_HEIGHT)));
        }
        for (k, w) in points.windows(2).enumerate() {
            if let Some((n, e, what)) = map.first_hit(w[0], w[1]) {
                let leg = if k == p.route.len() { "on the way home".into() } else { format!("on the way to waypoint {}", k + 1) };
                out.push(format!("drone {id} meets {what} {leg}, at {n:.0} m north, {e:.0} m east"));
            }
        }
    }
    out
}
