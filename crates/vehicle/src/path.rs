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
}

pub struct PathVehicle {
    s: PathStart,
    pos: Vec3,
    vel: Vec3,
    legs: Vec<(Vec3, f64)>,
    leg: usize,
    wait: f64,
    armed: bool,
    crashed: bool,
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
            wait: 0.0,
            armed: false,
            crashed: false,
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
    fn begin_step(&mut self, dt_us: u32, _wind: Vec3, _ground: f64) -> Result<()> {
        let dt = dt_us as f64 * 1e-6;
        self.time_us += dt_us as u64;
        self.vel = Vec3::ZERO;
        if self.crashed {
            self.armed = false;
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
            self.out.push(self.writer.attitude(ms, 0.0, 0.0, 0.0));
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
                mav::COMMAND_LONG => {
                    let cmd = m.u16(28);
                    match cmd {
                        mav::CMD_SET_MODE => self.mode = m.f32(4) as u32,
                        mav::CMD_ARM if self.leg == 0 => self.armed = m.f32(0) == 1.0,
                        _ => {}
                    }
                    self.out.push(self.writer.command_ack(cmd, 0));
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
            attitude: Quat::default(),
            battery_v: 12.6,
            battery_used_ah: 0.0,
            armed: self.armed,
            mode: self.mode,
        }
    }
    fn crash(&mut self) {
        self.crashed = true;
    }
    fn wants_mission(&self) -> bool {
        false
    }
}
