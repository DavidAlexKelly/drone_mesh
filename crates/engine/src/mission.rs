//! Turns a scenario's route, or a QGroundControl file, into a MAVLink mission.
use anyhow::{bail, Context, Result};
use dm_config::{Finish, RouteFrom, VehicleGroup};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::mavlink::{self as mav, MissionItem};

#[derive(Clone, Debug, Default)]
pub struct Mission {
    pub items: Vec<MissionItem>,
    /// Number of the last waypoint. Reaching it counts as finishing the route.
    pub last_waypoint: u16,
}

/// Waypoints relative to the site (north, east, down), with waiting times.
/// Heights in a scenario are above the drone's own starting point.
pub fn waypoints(g: &VehicleGroup, start: Vec3) -> Vec<(Vec3, f64)> {
    let from = if g.route_from == RouteFrom::Start { start } else { Vec3::ZERO };
    g.route.iter().map(|w| (v3(from.x + w[0], from.y + w[1], start.z - w[2]), w.get(3).copied().unwrap_or(0.0))).collect()
}

fn item(command: u16, frame: u8, params: [f32; 4], at: Geo, alt: f64) -> MissionItem {
    MissionItem { command, frame, params, lat_deg: at.lat_deg, lon_deg: at.lon_deg, alt_m: alt as f32 }
}

pub fn from_route(g: &VehicleGroup, site: Geo, start: Vec3) -> Mission {
    let way = waypoints(g, start);
    let home = site.offset(start);
    let nowhere = Geo { lat_deg: 0.0, lon_deg: 0.0, alt_m: 0.0 };
    let mut items = vec![
        item(mav::CMD_WAYPOINT, 0, [0.0; 4], home, home.alt_m),
        item(mav::CMD_TAKEOFF, 3, [0.0; 4], home, start.z - way[0].0.z),
        item(mav::CMD_CHANGE_SPEED, 3, [1.0, g.speed_ms as f32, -1.0, 0.0], nowhere, 0.0),
    ];
    for (p, wait) in &way {
        items.push(item(mav::CMD_WAYPOINT, 3, [*wait as f32, 0.0, 0.0, 0.0], site.offset(*p), start.z - p.z));
    }
    let last_waypoint = items.len() as u16 - 1;
    let end = way.last().unwrap().0;
    items.push(match g.finish {
        Finish::Rtl => item(mav::CMD_RTL, 3, [0.0; 4], nowhere, 0.0),
        Finish::Land => item(mav::CMD_LAND, 3, [0.0; 4], site.offset(end), 0.0),
        Finish::Hold => item(mav::CMD_LOITER, 3, [0.0; 4], site.offset(end), start.z - end.z),
    });
    Mission { items, last_waypoint }
}

/// A follower only takes off and waits. The ground station then switches it to Follow.
pub fn for_follower(g: &VehicleGroup, site: Geo, start: Vec3) -> Mission {
    let height = g.route.first().map_or(10.0, |w| w[2]);
    let home = site.offset(start);
    let items = vec![
        item(mav::CMD_WAYPOINT, 0, [0.0; 4], home, home.alt_m),
        item(mav::CMD_TAKEOFF, 3, [0.0; 4], home, height),
        item(mav::CMD_LOITER, 3, [0.0; 4], home, height),
    ];
    Mission { items, last_waypoint: u16::MAX }
}

/// Reads the text format that QGroundControl and Mission Planner export.
pub fn from_file(text: &str) -> Result<Mission> {
    let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
    if !lines.next().unwrap_or("").starts_with("QGC WPL") {
        bail!("not a waypoint file: the first line should start with `QGC WPL`");
    }
    let mut m = Mission::default();
    for (n, line) in lines.enumerate() {
        let f: Vec<f64> = line
            .split_whitespace()
            .map(|x| x.parse().with_context(|| format!("item {n}: `{x}` is not a number")))
            .collect::<Result<_>>()?;
        if f.len() != 12 {
            bail!("item {n}: expected 12 columns, found {}", f.len());
        }
        let command = f[3] as u16;
        if command == mav::CMD_WAYPOINT && n > 0 {
            m.last_waypoint = n as u16;
        }
        let params = [f[4] as f32, f[5] as f32, f[6] as f32, f[7] as f32];
        m.items.push(MissionItem { command, frame: f[2] as u8, params, lat_deg: f[8], lon_deg: f[9], alt_m: f[10] as f32 });
    }
    if m.items.len() < 3 {
        bail!("the mission needs a home position, a takeoff and at least one more item");
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reads_qgroundcontrol_files() {
        let text = "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.36\t149.16\t584\t1\n1\t0\t3\t22\t0\t0\t0\t0\t0\t0\t20\t1\n2\t0\t3\t16\t5\t0\t0\t0\t-35.361\t149.161\t25\t1\n3\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1\n";
        let m = from_file(text).unwrap();
        assert_eq!((m.items.len(), m.last_waypoint, m.items[2].params[0]), (4, 2, 5.0));
        assert!(from_file("hello").is_err());
    }
}
