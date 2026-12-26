//! A point that follows its route at a steady speed and speaks enough MAVLink to stand in
//! for a drone. Useful for network studies that do not need flight control.
use anyhow::Result;
use dm_config::Finish;
use dm_core::geo::Geo;
use dm_core::math::{v3, Quat, Vec3};
use dm_core::{mavlink as mav, NodeId, Vehicle, VehicleState};

#[derive(Clone, Debug)]
pub struct PathStart {
    pub id: NodeId,
    pub site: Geo,
    /// Start relative to the site.
    pub start: Vec3,
    /// "Down" position of the ground at the last waypoint.
    pub landing: f64,
    /// Waypoints relative to the site (north, east, down) and seconds to wait at each.
    pub route: Vec<(Vec3, f64)>,
    pub speed_ms: f64,
    pub finish: Finish,
    pub telemetry_hz: u16,
    /// How often it reports its position, when that is more often than other telemetry.
    pub position_hz: f64,
    /// Logged positions to copy instead of flying the route.
    pub track: Vec<TrackPoint>,
    /// For a searching drone, which obeys changes of mode: what it does after this many seconds
    /// without hearing the ground station.
    pub obeys: Option<(dm_config::GcsFailsafe, f64)>,
}

/// One line of a flight log: seconds from the start, place relative to the site, and attitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackPoint {
    pub t: f64,
    pub pos: Vec3,
    pub attitude: [f64; 3],
}

/// Reads one drone's positions from a file laid out like a run's trajectory.csv.
pub fn read_track(text: &str, drone: NodeId) -> Result<Vec<TrackPoint>> {
    let mut lines = text.lines();
    let names: Vec<&str> = lines.next().unwrap_or("").split(',').map(str::trim).collect();
    let at = |n: &str| names.iter().position(|x| *x == n);
    let need = |n: &str| at(n).ok_or_else(|| anyhow::anyhow!("the track has no column `{n}`"));
    let (t, n, e, h, id) = (need("time_s")?, need("north_m")?, need("east_m")?, need("height_m")?, at("drone"));
    let lean = [at("roll_deg"), at("pitch_deg"), at("yaw_deg")];
    let mut out: Vec<TrackPoint> = vec![];
    for (k, line) in lines.enumerate().filter(|l| !l.1.trim().is_empty()) {
        let cells: Vec<&str> = line.split(',').map(str::trim).collect();
        let get = |i: usize| {
            let v = cells.get(i).and_then(|c| c.parse::<f64>().ok()).filter(|v| v.is_finite());
            v.ok_or_else(|| anyhow::anyhow!("line {} of the track has no number for `{}`", k + 2, names[i]))
        };
        if id.map(get).transpose()?.is_some_and(|d| d != drone as f64) {
            continue;
        }
        let mut attitude = [0.0; 3];
        for (a, i) in attitude.iter_mut().zip(lean) {
            *a = i.map(get).transpose()?.unwrap_or(0.0).to_radians();
        }
        let p = TrackPoint { t: get(t)?, pos: v3(get(n)?, get(e)?, -get(h)?), attitude };
        anyhow::ensure!(out.last().is_none_or(|l| l.t < p.t), "line {} of the track is not later than the one before", k + 2);
        out.push(p);
    }
    anyhow::ensure!(out.len() >= 2, "the track has fewer than two positions for drone {drone}");
    Ok(out)
}

/// Where a track is at a time, in a straight line between log entries.
fn along(track: &[TrackPoint], t: f64) -> (Vec3, Vec3, [f64; 3]) {
    let i = track.partition_point(|p| p.t <= t).clamp(1, track.len() - 1);
    let (a, b) = (track[i - 1], track[i]);
    let k = ((t - a.t) / (b.t - a.t)).clamp(0.0, 1.0);
    let moving = if t >= a.t && t < b.t { 1.0 } else { 0.0 };
    let turn = |x: f64, y: f64| x + (y - x + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU).mul_add(k, -std::f64::consts::PI * k);
    let lean = std::array::from_fn(|j| turn(a.attitude[j], b.attitude[j]));
    (a.pos + (b.pos - a.pos) * k, (b.pos - a.pos) * (moving / (b.t - a.t)), lean)
}

pub struct PathVehicle {
    s: PathStart,
    pos: Vec3,
    vel: Vec3,
    legs: Vec<(Vec3, f64)>,
    leg: usize,
    /// When simulated time began, on this vehicle's clock.
    began_us: Option<u64>,
    attitude: [f64; 3],
    /// Velocity last asked for in Guided mode, and when.
    told: (Vec3, u64),
    heard_us: u64,
    /// When GPS was lost, if it is.
    blind_us: Option<u64>,
    wait: f64,
    armed: bool,
    crashed: bool,
    falling: bool,
    mode: u32,
    time_us: u64,
    ticks: u64,
    position_ticks: u64,
    writer: mav::Writer,
    split: mav::Splitter,
    out: Vec<Vec<u8>>,
}

impl PathVehicle {
    pub fn new(s: PathStart) -> PathVehicle {
        let climb = v3(s.start.x, s.start.y, s.route.first().map_or(s.start.z - 10.0, |r| r.0.z));
        let mut legs = vec![(climb, 0.0)];
        legs.extend(s.route.iter().copied());
        let last = legs.last().unwrap().0;
        match s.finish {
            Finish::Rtl => legs.extend([(v3(s.start.x, s.start.y, last.z), 0.0), (s.start, 0.0)]),
            Finish::Land => legs.push((v3(last.x, last.y, s.landing), 0.0)),
            Finish::Hold => {}
        }
        PathVehicle {
            pos: s.start,
            vel: Vec3::ZERO,
            legs,
            leg: 0,
            began_us: None,
            attitude: [0.0; 3],
            told: (Vec3::ZERO, 0),
            heard_us: 0,
            blind_us: None,
            wait: 0.0,
            armed: false,
            crashed: false,
            falling: false,
            mode: 0,
            time_us: 0,
            ticks: 0,
            position_ticks: 0,
            writer: mav::Writer::new(s.id as u8, 1),
            split: Default::default(),
            out: vec![],
            s,
        }
    }
}

impl Vehicle for PathVehicle {
    fn id(&self) -> NodeId {
        self.s.id
    }
    fn begin_step(&mut self, dt_us: u32, _wind: Vec3, ground: f64) -> Result<()> {
        let dt = dt_us as f64 * 1e-6;
        self.time_us += dt_us as u64;
        let before = self.vel;
        self.vel = Vec3::ZERO;
        if self.crashed {
            self.armed = false;
            self.falling &= self.pos.z < -ground;
            if self.falling {
                self.vel = crate::physics::fall(before, dt);
                self.pos += self.vel * dt;
                self.pos.z = self.pos.z.min(-ground);
            }
        } else if let Some(last) = self.s.track.last().map(|p| p.t) {
            // A track keeps to its own times, whatever the ground station does.
            let t = self.began_us.map_or(0.0, |b| (self.time_us - b) as f64 * 1e-6);
            (self.pos, self.vel, self.attitude) = along(&self.s.track, t);
            if t >= last {
                self.armed = false;
            }
        } else if self.armed && self.s.obeys.is_some() && [mav::MODE_GUIDED, mav::MODE_LAND, mav::MODE_RTL].contains(&self.mode) {
            let away = v3(self.s.start.x - self.pos.x, self.s.start.y - self.pos.y, 0.0);
            let want = match self.mode {
                // ArduPilot stops too when commands stop coming.
                mav::MODE_GUIDED if self.time_us < self.told.1 + 3_000_000 => self.told.0,
                mav::MODE_RTL if away.norm() > 1.0 => away * (self.s.speed_ms.min(away.norm()) / away.norm()),
                // Landing without GPS, ArduPilot levels out and drifts to a stop.
                mav::MODE_LAND if self.blind_us.is_some() => v3(before.x * 0.97, before.y * 0.97, 1.5),
                mav::MODE_LAND | mav::MODE_RTL => v3(0.0, 0.0, if -self.pos.z - ground > 10.0 { 2.5 } else { 0.8 }),
                _ => Vec3::ZERO,
            };
            // About as brisk as ArduPilot.
            let change = want - before;
            self.vel = before + change * (2.5 * dt / change.norm().max(2.5 * dt));
            self.pos += self.vel * dt;
            if self.pos.z >= -ground {
                self.pos.z = -ground;
                self.vel = Vec3::ZERO;
                self.armed = self.mode == mav::MODE_GUIDED;
            }
        } else if self.armed && self.wait > 0.0 {
            self.wait -= dt;
        } else if self.armed && self.leg < self.legs.len() {
            let (to, wait) = self.legs[self.leg];
            let gap = to - self.pos;
            let step = self.s.speed_ms * dt;
            if gap.norm() <= step {
                self.pos = to;
                self.wait = wait;
                self.leg += 1;
                if self.leg == self.legs.len() && self.s.finish != Finish::Hold {
                    self.armed = false;
                }
            } else {
                self.vel = gap * (self.s.speed_ms / gap.norm());
                self.pos += self.vel * dt;
            }
        }
        // Measured on ArduCopter 4.7.3: it flies on for 8 s without GPS, then lands where it is.
        if self.s.obeys.is_some() && self.armed && self.mode != mav::MODE_LAND && self.blind_us.is_some_and(|t| self.time_us > t + 8_000_000) {
            self.mode = mav::MODE_LAND;
            self.out.push(self.writer.heartbeat(2, 3, 209, self.mode));
        }
        if let Some((act, after_s)) = self.s.obeys.filter(|_| self.armed) {
            let mode = match act {
                dm_config::GcsFailsafe::Off => self.mode,
                dm_config::GcsFailsafe::Rtl => mav::MODE_RTL,
                dm_config::GcsFailsafe::Land => mav::MODE_LAND,
            };
            if self.mode != mode && self.mode != mav::MODE_LAND && self.time_us > self.heard_us + (after_s * 1e6) as u64 {
                self.mode = mode;
                self.out.push(self.writer.heartbeat(2, 3, 209, self.mode));
            }
        }
        let every = 1_000_000 / self.s.telemetry_hz as u64;
        // Drones start their clocks at slightly different points so they do not all send at once.
        let t = self.time_us + self.s.id as u64 * 7919;
        let often = (1e6 / self.s.position_hz.max(self.s.telemetry_hz as f64)) as u64;
        if t / often > self.position_ticks {
            self.position_ticks = t / often;
            let geo = self.s.site.offset(self.pos);
            let up = self.s.start.z - self.pos.z;
            self.out.push(self.writer.position((self.time_us / 1000) as u32, geo, up, self.vel));
        }
        if t / every > self.ticks {
            self.ticks = t / every;
            let ms = (self.time_us / 1000) as u32;
            self.out.push(self.writer.attitude(ms, self.attitude[0], self.attitude[1], self.attitude[2]));
            if self.ticks % self.s.telemetry_hz as u64 == 0 {
                let base = 81 | if self.armed { 128 } else { 0 };
                self.out.push(self.writer.heartbeat(2, 3, base, self.mode));
                self.out.push(self.writer.sys_status(mav::PREARM_OK, 12.6));
            }
        }
        Ok(())
    }
    fn end_step(&mut self) -> Result<()> {
        Ok(())
    }
    fn deliver(&mut self, bytes: &[u8]) -> Result<()> {
        let mut frames = vec![];
        self.split.push(bytes, &mut frames);
        for m in frames.iter().filter_map(|f| mav::parse(f)) {
            match m.id {
                mav::HEARTBEAT => self.heard_us = self.time_us,
                mav::SET_POSITION_TARGET_GLOBAL_INT => self.told = (v3(m.f32(16) as f64, m.f32(20) as f64, m.f32(24) as f64), self.time_us),
                mav::COMMAND_LONG => {
                    let cmd = m.u16(28);
                    let mut result = 0;
                    match cmd {
                        // Like ArduPilot, it refuses modes that need a position it does not have.
                        mav::CMD_SET_MODE if self.blind_us.is_some() && m.f32(4) as u32 != mav::MODE_LAND => result = 4,
                        mav::CMD_ARM if self.blind_us.is_some() && self.s.obeys.is_some() => result = 4,
                        mav::CMD_SET_MODE => {
                            self.mode = m.f32(4) as u32;
                            if self.s.obeys.is_some() {
                                // Said at once, as ArduPilot does.
                                self.out.push(self.writer.heartbeat(2, 3, 209, self.mode));
                            }
                        }
                        mav::CMD_ARM if self.leg == 0 => self.armed = m.f32(0) == 1.0,
                        _ => {}
                    }
                    self.out.push(self.writer.command_ack(cmd, result));
                }
                mav::TIMESYNC if m.i64(0) == 0 => {
                    self.out.push(self.writer.timesync(self.time_us as i64 * 1000, m.i64(8)));
                }
                _ => {}
            }
        }
        Ok(())
    }
    fn take_outgoing(&mut self, out: &mut Vec<Vec<u8>>) {
        out.append(&mut self.out);
    }
    fn state(&self) -> VehicleState {
        VehicleState {
            pos: self.pos,
            vel: self.vel,
            attitude: Quat::from_euler(self.attitude[0], self.attitude[1], self.attitude[2]),
            battery_v: 12.6,
            battery_used_ah: 0.0,
            armed: self.armed,
            mode: self.mode,
        }
    }
    fn gps(&mut self, works: bool) -> Result<()> {
        self.blind_us = (!works).then_some(self.time_us);
        Ok(())
    }
    fn crash(&mut self, falls: bool) {
        self.crashed = true;
        self.falling = falls;
    }
    fn clock_starts(&mut self) {
        self.began_us = Some(self.time_us);
        self.heard_us = self.time_us;
    }
    fn wants_mission(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracks_are_followed_in_straight_lines() {
        let text = "time_s,drone,north_m,east_m,height_m,yaw_deg\n0,1,0,0,5,350\n0,2,9,9,9,0\n2,1,10,0,7,10\n";
        let t = read_track(text, 1).unwrap();
        assert_eq!(t.len(), 2);
        let (p, v, a) = along(&t, 1.0);
        assert!((p - v3(5.0, 0.0, -6.0)).norm() < 1e-9 && (v - v3(5.0, 0.0, -1.0)).norm() < 1e-9);
        // The short way round, through north.
        assert!(a[2].sin().abs() < 1e-9 && a[2].cos() > 0.0);
        assert_eq!(along(&t, 9.0).0, v3(10.0, 0.0, -7.0));
        assert_eq!(along(&t, 9.0).1, Vec3::ZERO);
    }

    #[test]
    fn bad_tracks_are_refused() {
        assert!(read_track("time_s,north_m,east_m\n0,0,0\n", 1).is_err());
        assert!(read_track("time_s,north_m,east_m,height_m\n1,0,0,0\n1,0,0,0\n", 1).is_err());
        assert!(read_track("time_s,north_m,east_m,height_m\n1,0,0,x\n", 1).is_err());
    }
}
