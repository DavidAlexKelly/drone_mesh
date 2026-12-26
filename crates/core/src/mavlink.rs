//! The few MAVLink messages the simulator reads and writes itself.
//! All other messages pass through untouched as raw frames.

pub const HEARTBEAT: u32 = 0;
pub const SYS_STATUS: u32 = 1;
pub const ATTITUDE: u32 = 30;
pub const GLOBAL_POSITION_INT: u32 = 33;
pub const MISSION_REQUEST: u32 = 40;
pub const MISSION_CURRENT: u32 = 42;
pub const MISSION_COUNT: u32 = 44;
pub const MISSION_ITEM_REACHED: u32 = 46;
pub const MISSION_ACK: u32 = 47;
pub const MISSION_REQUEST_INT: u32 = 51;
pub const REQUEST_DATA_STREAM: u32 = 66;
pub const MISSION_ITEM_INT: u32 = 73;
pub const COMMAND_LONG: u32 = 76;
pub const COMMAND_ACK: u32 = 77;
pub const SET_POSITION_TARGET_GLOBAL_INT: u32 = 86;
pub const TIMESYNC: u32 = 111;
pub const PARAM_SET: u32 = 23;
pub const EKF_STATUS_REPORT: u32 = 193;
pub const STATUSTEXT: u32 = 253;

pub const CMD_WAYPOINT: u16 = 16;
pub const CMD_RTL: u16 = 20;
pub const CMD_LAND: u16 = 21;
pub const CMD_TAKEOFF: u16 = 22;
pub const CMD_LOITER: u16 = 17;
pub const CMD_CHANGE_SPEED: u16 = 178;
pub const CMD_SET_MODE: u16 = 176;
pub const CMD_MISSION_START: u16 = 300;
pub const CMD_ARM: u16 = 400;
pub const CMD_MESSAGE_INTERVAL: u16 = 511;

pub const MODE_AUTO: u32 = 3;
pub const MODE_GUIDED: u32 = 4;
pub const MODE_RTL: u32 = 6;
pub const MODE_LAND: u32 = 9;
pub const MODE_AVOID: u32 = 19;
pub const MODE_FOLLOW: u32 = 23;
pub const PREARM_OK: u32 = 0x1000_0000;
pub const GCS_SYSTEM: u8 = 255;

/// (message, checksum seed, full payload length)
const MESSAGES: &[(u32, u8, usize)] = &[
    (HEARTBEAT, 50, 9),
    (SYS_STATUS, 124, 31),
    (ATTITUDE, 39, 28),
    (GLOBAL_POSITION_INT, 104, 28),
    (MISSION_REQUEST, 230, 5),
    (MISSION_CURRENT, 28, 2),
    (MISSION_COUNT, 221, 5),
    (MISSION_ITEM_REACHED, 11, 2),
    (MISSION_ACK, 153, 4),
    (MISSION_REQUEST_INT, 196, 5),
    (REQUEST_DATA_STREAM, 148, 6),
    (MISSION_ITEM_INT, 38, 38),
    (COMMAND_LONG, 152, 33),
    (COMMAND_ACK, 143, 10),
    (SET_POSITION_TARGET_GLOBAL_INT, 5, 53),
    (PARAM_SET, 168, 23),
    (TIMESYNC, 34, 18),
    (EKF_STATUS_REPORT, 71, 26),
    (STATUSTEXT, 83, 54),
];

fn crc(bytes: &[u8], seed: u8) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in bytes.iter().chain(std::iter::once(&seed)) {
        let mut t = b ^ (c & 0xFF) as u8;
        t ^= t << 4;
        c = (c >> 8) ^ ((t as u16) << 8) ^ ((t as u16) << 3) ^ ((t as u16) >> 4);
    }
    c
}

/// Splits a byte stream into whole MAVLink frames, version 1 or 2.
#[derive(Default)]
pub struct Splitter {
    buf: Vec<u8>,
}

impl Splitter {
    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<Vec<u8>>) {
        self.buf.extend_from_slice(bytes);
        let mut at = 0;
        while at < self.buf.len() {
            let b = &self.buf[at..];
            let need = match b[0] {
                0xFD if b.len() < 4 => break,
                // Only one flag exists; anything else here is not a frame start.
                0xFD if b[2] & !1 != 0 || b[3] != 0 => {
                    at += 1;
                    continue;
                }
                0xFD => 12 + b[1] as usize + if b[2] & 1 != 0 { 13 } else { 0 },
                0xFE if b.len() < 2 => break,
                0xFE => 8 + b[1] as usize,
                _ => {
                    at += 1;
                    continue;
                }
            };
            if b.len() < need {
                break;
            }
            let frame = &b[..need];
            // Where the message is known, use its checksum to stay aligned.
            if parse(frame).is_some_and(|m| m.known && !m.valid) {
                at += 1;
                continue;
            }
            out.push(frame.to_vec());
            at += need;
        }
        self.buf.drain(..at);
    }
}

/// A decoded frame. Version 2 drops trailing zero bytes; reads past the end give zero.
pub struct Msg<'a> {
    pub id: u32,
    pub system: u8,
    pub payload: &'a [u8],
    pub known: bool,
    pub valid: bool,
}

impl Msg<'_> {
    fn bytes<const N: usize>(&self, at: usize) -> [u8; N] {
        std::array::from_fn(|i| self.payload.get(at + i).copied().unwrap_or(0))
    }
    pub fn u8(&self, at: usize) -> u8 {
        self.bytes::<1>(at)[0]
    }
    pub fn u16(&self, at: usize) -> u16 {
        u16::from_le_bytes(self.bytes(at))
    }
    pub fn u32(&self, at: usize) -> u32 {
        u32::from_le_bytes(self.bytes(at))
    }
    pub fn i64(&self, at: usize) -> i64 {
        i64::from_le_bytes(self.bytes(at))
    }
    pub fn f32(&self, at: usize) -> f32 {
        f32::from_le_bytes(self.bytes(at))
    }
    pub fn text(&self, at: usize) -> String {
        let end = self.payload.len().min(at + 50);
        let raw = self.payload.get(at..end).unwrap_or(&[]);
        String::from_utf8_lossy(raw).trim_end_matches('\0').to_string()
    }

    /// The system this frame is addressed to. `None` means everyone.
    pub fn target(&self) -> Option<u8> {
        let at = match self.id {
            21 | 43 | 45 | MISSION_ACK => 0,
            110 => 1,
            20 | MISSION_REQUEST | 41 | MISSION_COUNT | MISSION_REQUEST_INT | REQUEST_DATA_STREAM => 2,
            11 | 23 => 4,
            69 => 10,
            75 | COMMAND_LONG => 30,
            MISSION_ITEM_INT => 32,
            _ => return None,
        };
        Some(self.u8(at)).filter(|&t| t != 0)
    }
}

pub fn parse(f: &[u8]) -> Option<Msg<'_>> {
    let (id, system, start, len) = match *f.first()? {
        0xFD if f.len() >= 12 => (u32::from_le_bytes([f[7], f[8], f[9], 0]), f[5], 10, f[1] as usize),
        0xFE if f.len() >= 8 => (f[5] as u32, f[3], 6, f[1] as usize),
        _ => return None,
    };
    let end = start + len;
    if f.len() < end + 2 {
        return None;
    }
    let info = MESSAGES.iter().find(|m| m.0 == id);
    let valid = info.is_some_and(|m| crc(&f[1..end], m.1) == u16::from_le_bytes([f[end], f[end + 1]]));
    Some(Msg { id, system, payload: &f[start..end], known: info.is_some(), valid })
}

/// Builds MAVLink 2 frames from one sender.
#[derive(Clone)]
pub struct Writer {
    pub system: u8,
    pub component: u8,
    seq: u8,
}

struct Body(Vec<u8>);
impl Body {
    fn new() -> Self {
        Body(Vec::with_capacity(64))
    }
    fn f32(mut self, v: f32) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn i32(mut self, v: i32) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn u32(mut self, v: u32) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn i64(mut self, v: i64) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn u16(mut self, v: u16) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn i16(mut self, v: i16) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    fn u8(mut self, v: u8) -> Self {
        self.0.push(v);
        self
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MissionItem {
    pub command: u16,
    /// 0 = absolute altitude, 3 = altitude above home.
    pub frame: u8,
    pub params: [f32; 4],
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f32,
}

impl Writer {
    pub fn new(system: u8, component: u8) -> Writer {
        Writer { system, component, seq: 0 }
    }

    fn frame(&mut self, id: u32, body: Body) -> Vec<u8> {
        let info = MESSAGES.iter().find(|m| m.0 == id).expect("message is in the table");
        let mut p = body.0;
        debug_assert_eq!(p.len(), info.2, "payload length of message {id}");
        while p.len() > 1 && p.last() == Some(&0) {
            p.pop();
        }
        let i = id.to_le_bytes();
        let mut f = vec![0xFD, p.len() as u8, 0, 0, self.seq, self.system, self.component, i[0], i[1], i[2]];
        self.seq = self.seq.wrapping_add(1);
        f.extend(p);
        let c = crc(&f[1..], info.1);
        f.extend(c.to_le_bytes());
        f
    }

    pub fn heartbeat(&mut self, kind: u8, autopilot: u8, base_mode: u8, mode: u32) -> Vec<u8> {
        self.frame(HEARTBEAT, Body::new().u32(mode).u8(kind).u8(autopilot).u8(base_mode).u8(4).u8(3))
    }
    pub fn command(&mut self, target: u8, command: u16, attempt: u8, p: [f32; 7]) -> Vec<u8> {
        let b = p.iter().fold(Body::new(), |b, &v| b.f32(v));
        self.frame(COMMAND_LONG, b.u16(command).u8(target).u8(1).u8(attempt))
    }
    pub fn set_param(&mut self, target: u8, name: &str, value: f32) -> Vec<u8> {
        let b = Body::new().f32(value).u8(target).u8(1);
        let b = (0..16).fold(b, |b, i| b.u8(name.as_bytes().get(i).copied().unwrap_or(0)));
        self.frame(PARAM_SET, b.u8(9))
    }
    pub fn command_ack(&mut self, command: u16, result: u8) -> Vec<u8> {
        self.frame(COMMAND_ACK, Body::new().u16(command).u8(result).u8(0).i32(0).u8(0).u8(0))
    }
    pub fn request_streams(&mut self, target: u8, hz: u16) -> Vec<u8> {
        self.frame(REQUEST_DATA_STREAM, Body::new().u16(hz).u8(target).u8(1).u8(0).u8(1))
    }
    /// Fly at this velocity: north, east and down in m/s.
    pub fn velocity(&mut self, target: u8, ms: u32, v: crate::Vec3) -> Vec<u8> {
        let b = Body::new().u32(ms).i32(0).i32(0).f32(0.0).f32(v.x as f32).f32(v.y as f32).f32(v.z as f32);
        let b = (0..5).fold(b, |b, _| b.f32(0.0));
        // Use only the velocity; frame 5 is the global one.
        self.frame(SET_POSITION_TARGET_GLOBAL_INT, b.u16(0x0DC7).u8(target).u8(1).u8(5))
    }
    pub fn mission_count(&mut self, target: u8, count: u16) -> Vec<u8> {
        self.frame(MISSION_COUNT, Body::new().u16(count).u8(target).u8(1).u8(0))
    }
    pub fn mission_item(&mut self, target: u8, seq: u16, m: &MissionItem) -> Vec<u8> {
        let b = m.params.iter().fold(Body::new(), |b, &v| b.f32(v));
        let b = b.i32((m.lat_deg * 1e7).round() as i32).i32((m.lon_deg * 1e7).round() as i32).f32(m.alt_m);
        // MAVLink's integer frame for "above home" is 6, not 3.
        let frame = if m.frame == 3 { 6 } else { m.frame };
        self.frame(
            MISSION_ITEM_INT,
            b.u16(seq).u16(m.command).u8(target).u8(1).u8(frame).u8((seq == 0) as u8).u8(1).u8(0),
        )
    }
    pub fn timesync(&mut self, tc1: i64, ts1: i64) -> Vec<u8> {
        self.frame(TIMESYNC, Body::new().i64(tc1).i64(ts1).u8(0).u8(0))
    }
    pub fn sys_status(&mut self, sensors: u32, volts: f64) -> Vec<u8> {
        let b = Body::new().u32(sensors).u32(sensors).u32(sensors).u16(0).u16((volts * 1000.0) as u16).i16(-1);
        self.frame(SYS_STATUS, b.u16(0).u16(0).u16(0).u16(0).u16(0).u16(0).u8(255))
    }
    pub fn attitude(&mut self, ms: u32, r: f64, p: f64, y: f64) -> Vec<u8> {
        self.frame(ATTITUDE, Body::new().u32(ms).f32(r as f32).f32(p as f32).f32(y as f32).f32(0.0).f32(0.0).f32(0.0))
    }
    pub fn position(&mut self, ms: u32, g: crate::geo::Geo, above_home: f64, v: crate::Vec3) -> Vec<u8> {
        let b = Body::new().u32(ms).i32((g.lat_deg * 1e7) as i32).i32((g.lon_deg * 1e7) as i32);
        let b = b.i32((g.alt_m * 1e3) as i32).i32((above_home * 1e3) as i32);
        let cm = |x: f64| (x * 100.0) as i16;
        self.frame(GLOBAL_POSITION_INT, b.i16(cm(v.x)).i16(cm(v.y)).i16(cm(v.z)).u16(u16::MAX))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splitter_handles_noise_and_partial_frames() {
        let mut w = Writer::new(1, 1);
        let (a, b) = (w.heartbeat(2, 3, 81, 0), w.timesync(5, 6));
        let mut stream = vec![0x00, 0xFD, 0x11];
        stream.extend(&a);
        stream.extend(&b);
        stream.extend(vec![0u8; 40]);
        let (mut s, mut out) = (Splitter::default(), vec![]);
        for c in stream.chunks(3) {
            s.push(c, &mut out);
        }
        assert_eq!(out, vec![a, b]);
    }

    /// Frames made by pymavlink, the reference implementation (see scripts/mavlink_vectors.py).
    #[test]
    fn matches_pymavlink() {
        let hex = |f: Vec<u8>| f.iter().map(|b| format!("{b:02x}")).collect::<String>();
        let mut got = String::new();
        let mut w = Writer::new(255, 190);
        got += &format!("{}\n", hex(w.heartbeat(6, 8, 0, 0)));
        got += &format!("{}\n", hex(w.command(3, CMD_ARM, 2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5])));
        got += &format!("{}\n", hex(w.request_streams(3, 4)));
        got += &format!("{}\n", hex(w.mission_count(3, 7)));
        let m = MissionItem { command: 16, frame: 3, params: [2.0, 0.0, 0.0, 0.0], lat_deg: -35.5, lon_deg: 149.25, alt_m: 30.0 };
        got += &format!("{}\n", hex(w.mission_item(3, 2, &m)));
        got += &format!("{}\n", hex(w.timesync(0, 123_456_789)));
        got += &format!("{}\n", hex(w.command_ack(400, 0)));
        got += &format!("{}\n", hex(w.sys_status(PREARM_OK, 12.5)));
        got += &format!("{}\n", hex(w.attitude(1000, 0.1, 0.2, 0.3)));
        got += &format!("{}\n", hex(w.velocity(3, 5000, crate::math::v3(1.5, -2.0, 0.5))));
        assert_eq!(got.trim(), include_str!("../testdata/pymavlink.txt").trim());
    }
}
