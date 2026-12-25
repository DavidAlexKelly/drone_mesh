//! The ground station: prepares each drone, starts its mission, and watches it.
use crate::mission::Mission;
use anyhow::{Context, Result};
use dm_config::Ground;
use dm_core::mavlink as mav;
use dm_core::{from_secs, NodeId, Time, SECOND};
use std::net::UdpSocket;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    /// Connected by cable before the run: uploading the mission.
    Upload,
    /// Waiting for ArduPilot's own pre-flight checks.
    Checks,
    Ready,
    SetMode,
    Arm,
    Start,
    Flying,
}

struct Drone {
    id: NodeId,
    mission: Option<Mission>,
    stage: Stage,
    heard: bool,
    streams_asked: bool,
    /// Pre-flight checks must pass for a few reports in a row.
    good_reports: u32,
    has_position: bool,
    next_try: Time,
    attempts: u32,
    next_heartbeat: Time,
    next_ping: Time,
}

pub enum Note {
    Event(NodeId, &'static str, String),
    RoundTrip(NodeId, f64),
}

pub struct GroundStation {
    c: Ground,
    w: mav::Writer,
    drones: Vec<Drone>,
    qgc: Option<Qgc>,
}

struct Qgc {
    socket: UdpSocket,
    to: String,
    split: mav::Splitter,
}

type Out = Vec<(NodeId, Vec<u8>)>;

impl GroundStation {
    pub fn new(c: &Ground, drones: Vec<(NodeId, Option<Mission>)>) -> Result<GroundStation> {
        let qgc = if c.qgroundcontrol {
            let socket = UdpSocket::bind("0.0.0.0:0")?;
            socket.set_nonblocking(true)?;
            Some(Qgc { socket, to: c.qgroundcontrol_address.clone(), split: Default::default() })
        } else {
            None
        };
        let n = drones.len() as u64;
        let beat = from_secs(1.0 / c.heartbeat_hz);
        let ping = from_secs(c.ping_every_s);
        Ok(GroundStation {
            c: c.clone(),
            w: mav::Writer::new(mav::GCS_SYSTEM, 190),
            drones: drones
                .into_iter()
                .enumerate()
                .map(|(i, (id, mission))| Drone {
                    id,
                    stage: if mission.is_some() { Stage::Upload } else { Stage::Checks },
                    mission,
                    heard: false,
                    streams_asked: false,
                    good_reports: 0,
                    has_position: false,
                    next_try: 0,
                    attempts: 0,
                    // Spread out, so that drones are not all addressed at the same instant.
                    next_heartbeat: beat * i as u64 / n,
                    next_ping: SECOND + ping * i as u64 / n,
                })
                .collect(),
            qgc,
        })
    }

    pub fn ready(&self) -> bool {
        self.drones.iter().all(|d| d.stage == Stage::Ready)
    }

    pub fn waiting_for(&self) -> String {
        let v: Vec<String> =
            self.drones.iter().filter(|d| d.stage != Stage::Ready).map(|d| format!("drone {} ({:?})", d.id, d.stage)).collect();
        v.join(", ")
    }

    /// Time starts again at zero when the network does.
    pub fn restart_clock(&mut self) {
        let n = self.drones.len() as u64;
        let ping = from_secs(self.c.ping_every_s);
        let beat = from_secs(1.0 / self.c.heartbeat_hz);
        for (i, d) in self.drones.iter_mut().enumerate() {
            d.next_heartbeat = beat * i as u64 / n;
            d.next_ping = SECOND + ping * i as u64 / n;
            d.next_try = 0;
        }
    }

    /// Work done over a cable before the run. `now` is time since the drones were switched on.
    pub fn prepare(&mut self, now: Time, out: &mut Out) {
        for d in &mut self.drones {
            let id = d.id as u8;
            if !d.heard {
                continue;
            }
            if now >= d.next_heartbeat {
                d.next_heartbeat = now + SECOND;
                out.push((d.id, self.w.heartbeat(6, 8, 0, 0)));
            }
            if !d.streams_asked {
                d.streams_asked = true;
                out.push((d.id, self.w.request_streams(id, self.c.telemetry_hz)));
            }
            if d.stage == Stage::Upload && now >= d.next_try {
                d.next_try = now + 3 * SECOND;
                out.push((d.id, self.w.mission_count(id, d.mission.as_ref().unwrap().items.len() as u16)));
            }
        }
    }

    /// Everything the ground station sends over the radio.
    pub fn tick(&mut self, now: Time, out: &mut Out) {
        for d in &mut self.drones {
            let id = d.id as u8;
            if now >= d.next_heartbeat {
                d.next_heartbeat += from_secs(1.0 / self.c.heartbeat_hz);
                out.push((d.id, self.w.heartbeat(6, 8, 0, 0)));
            }
            if self.c.ping_every_s > 0.0 && now >= d.next_ping {
                d.next_ping += from_secs(self.c.ping_every_s);
                // Zero means "no time sent", so the clock is shifted by one.
                out.push((d.id, self.w.timesync(0, now as i64 + 1)));
            }
            if d.stage == Stage::Ready && now >= from_secs(self.c.start_at_s) {
                d.stage = Stage::SetMode;
                d.next_try = now;
                d.attempts = 0;
            }
            if now >= d.next_try {
                let n = d.attempts.min(255) as u8;
                let command = match d.stage {
                    Stage::SetMode => self.w.command(id, mav::CMD_SET_MODE, n, [1.0, mav::MODE_AUTO as f32, 0.0, 0.0, 0.0, 0.0, 0.0]),
                    Stage::Arm => self.w.command(id, mav::CMD_ARM, n, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                    Stage::Start => self.w.command(id, mav::CMD_MISSION_START, n, [0.0; 7]),
                    _ => continue,
                };
                d.attempts += 1;
                d.next_try = now + SECOND;
                out.push((d.id, command));
            }
        }
    }

    /// Handle one frame from a drone. Replies go in `out`.
    pub fn hear(&mut self, now: Time, from: NodeId, frame: &[u8], out: &mut Out, notes: &mut Vec<Note>) {
        self.show(frame);
        let Some(m) = mav::parse(frame).filter(|m| m.valid) else { return };
        let Some(d) = self.drones.iter_mut().find(|d| d.id == from) else { return };
        d.heard = true;
        match (m.id, d.stage) {
            (mav::MISSION_REQUEST | mav::MISSION_REQUEST_INT, Stage::Upload) => {
                let seq = m.u16(0);
                if let Some(i) = d.mission.as_ref().and_then(|x| x.items.get(seq as usize)) {
                    out.push((d.id, self.w.mission_item(d.id as u8, seq, i)));
                    d.next_try = now + 3 * SECOND;
                }
            }
            (mav::MISSION_ACK, Stage::Upload) => {
                if m.u8(2) == 0 {
                    d.stage = Stage::Checks;
                } else {
                    notes.push(Note::Event(d.id, "mission_refused", format!("code {}", m.u8(2))));
                }
            }
            (mav::EKF_STATUS_REPORT, Stage::Checks) => {
                // Bit 16: absolute position is good. Bit 128: only guessing.
                d.has_position = m.u16(20) & (16 | 128) == 16;
            }
            (mav::SYS_STATUS, Stage::Checks) => {
                d.good_reports = if m.u32(8) & mav::PREARM_OK != 0 { d.good_reports + 1 } else { 0 };
                // Simple vehicles always know where they are.
                if d.good_reports >= 3 && (d.has_position || d.mission.is_none()) {
                    d.stage = Stage::Ready;
                }
            }
            (mav::COMMAND_ACK, stage) => {
                let want = match stage {
                    Stage::SetMode => mav::CMD_SET_MODE,
                    Stage::Arm => mav::CMD_ARM,
                    Stage::Start => mav::CMD_MISSION_START,
                    _ => return,
                };
                if m.u16(0) != want {
                    return;
                }
                if m.u8(2) != 0 {
                    // Tried again after a second.
                    notes.push(Note::Event(d.id, "command_refused", format!("{stage:?}: code {}", m.u8(2))));
                    return;
                }
                notes.push(Note::Event(d.id, "command_accepted", format!("{stage:?} after {} tries", d.attempts)));
                d.stage = match stage {
                    Stage::SetMode => Stage::Arm,
                    Stage::Arm => Stage::Start,
                    _ => Stage::Flying,
                };
                d.attempts = 0;
                d.next_try = now;
            }
            // An answer carries the drone's own time; a question carries zero.
            (mav::TIMESYNC, _) if m.i64(0) != 0 => {
                let ms = (now as i64 + 1 - m.i64(8)) as f64 / 1e6;
                if (0.0..60_000.0).contains(&ms) {
                    notes.push(Note::RoundTrip(d.id, ms));
                }
            }
            _ => {}
        }
    }

    fn show(&self, frame: &[u8]) {
        if let Some(q) = &self.qgc {
            // Nobody listening is fine: QGroundControl can be opened later.
            let _ = q.socket.send_to(frame, &q.to);
        }
    }

    /// Commands typed into QGroundControl, to be sent over the simulated radio.
    pub fn from_qgroundcontrol(&mut self, out: &mut Out) -> Result<()> {
        let Some(q) = &mut self.qgc else { return Ok(()) };
        let mut buf = [0u8; 2048];
        let mut frames = vec![];
        while let Ok(n) = q.socket.recv(&mut buf) {
            q.split.push(&buf[..n], &mut frames);
        }
        for f in frames {
            let m = mav::parse(&f).context("splitter returns whole frames")?;
            // Our own heartbeat already represents the ground station.
            if m.id == mav::HEARTBEAT {
                continue;
            }
            match m.target() {
                Some(t) => out.push((t as NodeId, f)),
                None => out.extend(self.drones.iter().map(|d| (d.id, f.clone()))),
            }
        }
        out.retain(|(id, _)| self.drones.iter().any(|d| d.id == *id));
        Ok(())
    }
}
