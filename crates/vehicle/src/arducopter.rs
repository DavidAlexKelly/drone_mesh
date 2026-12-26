//! Runs one ArduPilot copter process and keeps it in step through its JSON interface.
//!
//! For every step ArduPilot sends one motor packet and then waits. It moves on only when
//! we answer with sensor readings, so the simulation can pause or run at any speed.
use crate::physics::Quad;
use anyhow::{bail, Context, Result};
use dm_config::{Airframe, Follow, GcsFailsafe, Paths};
use dm_core::geo::Geo;
use dm_core::math::Vec3;
use dm_core::{mavlink, NodeId, Vehicle, VehicleState};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

const MAGIC_16: u16 = 18458;
const MAGIC_32: u16 = 29569;

pub struct Launch<'a> {
    pub paths: &'a Paths,
    pub id: NodeId,
    /// ArduPilot offsets its network ports by ten times this number.
    pub instance: u16,
    pub start: Geo,
    /// Start position relative to the site.
    pub offset: Vec3,
    pub airframe: Airframe,
    pub params: &'a BTreeMap<String, f64>,
    pub failsafe: GcsFailsafe,
    /// Seconds without the ground station before that happens.
    pub failsafe_s: f64,
    pub follow: Option<Follow>,
    /// Settings from the simulator itself. The scenario's own `params` win.
    pub extra: Vec<(&'static str, f64)>,
    pub physics_hz: u32,
    pub seed: u64,
    /// Private folder for this drone's files.
    pub dir: PathBuf,
    pub keep_logs: bool,
}

pub struct ArduCopter {
    id: NodeId,
    child: Child,
    udp: UdpSocket,
    peer: Option<SocketAddr>,
    tcp: TcpStream,
    quad: Quad,
    offset: Vec3,
    pwm: [u16; 4],
    last_frame: Option<u32>,
    time_us: u64,
    split: mavlink::Splitter,
    outgoing: Vec<Vec<u8>>,
    armed: bool,
    mode: u32,
    message: String,
    console: PathBuf,
}

impl ArduCopter {
    pub fn launch(l: Launch) -> Result<ArduCopter> {
        for (p, what) in [(&l.paths.arducopter, "ArduPilot"), (&l.paths.ardupilot_defaults, "ArduPilot's default settings")] {
            if !p.is_file() {
                bail!("{what} not found at {}. Run scripts/setup.sh first, or use kind = \"path\".", p.display());
            }
        }
        std::fs::create_dir_all(&l.dir)?;
        let ours = l.dir.join("dronemesh.parm");
        std::fs::write(&ours, parameters(&l))?;

        let port = 9002 + 10 * l.instance;
        let udp = UdpSocket::bind(("127.0.0.1", port))
            .with_context(|| format!("drone {}: port {port} is in use. Is another simulation running? Try --instance-base", l.id))?;
        udp.set_read_timeout(Some(Duration::from_millis(2)))?;

        let console = l.dir.join("console.txt");
        let log = std::fs::File::create(&console)?;
        let home = format!("{:.8},{:.8},{:.3},0", l.start.lat_deg, l.start.lon_deg, l.start.alt_m);
        // ArduPilot would wait for ever if this program were killed. The small helper started
        // here notices when our end of its input closes, and stops ArduPilot too.
        const WATCH: &str = "exec 3<&0; (trap '' HUP INT TERM; cat <&3 >/dev/null; kill -9 $$ 2>/dev/null) & exec \"$@\" </dev/null 3<&-";
        let child = Command::new("/bin/sh")
            .args(["-c", WATCH, "sh"])
            .arg(&l.paths.arducopter)
            .current_dir(&l.dir)
            .args(["--model", "json:127.0.0.1", "--speedup", "1000", "--home", &home])
            .args(["--instance", &l.instance.to_string(), "--sysid", &l.id.to_string()])
            .args(["--rate", &l.physics_hz.to_string()])
            .arg("--defaults")
            .arg(format!("{},{}", l.paths.ardupilot_defaults.display(), ours.display()))
            .stdin(Stdio::piped())
            .stdout(log.try_clone()?)
            .stderr(log)
            .spawn()
            .with_context(|| format!("cannot start {}", l.paths.arducopter.display()))?;
        let mut guard = Guard(Some(child));

        // ArduPilot waits here until something connects.
        let addr = SocketAddr::from(([127, 0, 0, 1], 5760 + 10 * l.instance));
        let begun = Instant::now();
        let tcp = loop {
            if let Some(status) = guard.0.as_mut().unwrap().try_wait()? {
                bail!("drone {}: ArduPilot stopped at startup ({status}):\n{}", l.id, tail(&console));
            }
            match TcpStream::connect_timeout(&addr, Duration::from_millis(500)) {
                Ok(s) => break s,
                Err(_) if begun.elapsed() < Duration::from_secs(30) => std::thread::sleep(Duration::from_millis(20)),
                Err(e) => bail!("drone {}: cannot reach ArduPilot on {addr}: {e}\n{}", l.id, tail(&console)),
            }
        };
        tcp.set_nodelay(true)?;
        tcp.set_nonblocking(true)?;

        let mut v = ArduCopter {
            id: l.id,
            child: guard.0.take().unwrap(),
            udp,
            peer: None,
            tcp,
            quad: Quad::new(l.airframe, l.seed, l.id),
            offset: l.offset,
            pwm: [1000; 4],
            last_frame: None,
            time_us: 0,
            split: Default::default(),
            outgoing: vec![],
            armed: false,
            mode: 0,
            message: String::with_capacity(512),
            console,
        };
        v.end_step()?; // first motor packet
        Ok(v)
    }

    fn read_mavlink(&mut self) -> Result<()> {
        let mut buf = [0u8; 8192];
        loop {
            match self.tcp.read(&mut buf) {
                Ok(0) => bail!("drone {}: ArduPilot closed its link\n{}", self.id, tail(&self.console)),
                Ok(n) => {
                    let from = self.outgoing.len();
                    self.split.push(&buf[..n], &mut self.outgoing);
                    for m in self.outgoing[from..].iter().filter_map(|f| mavlink::parse(f)) {
                        if m.id == mavlink::HEARTBEAT && m.valid && m.u8(5) == 3 {
                            self.mode = m.u32(0);
                            self.armed = m.u8(6) & 128 != 0;
                        }
                    }
                    if n < buf.len() {
                        return Ok(());
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => return Ok(()),
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(e).with_context(|| format!("drone {}: reading MAVLink", self.id)),
            }
        }
    }
}

impl Vehicle for ArduCopter {
    fn id(&self) -> NodeId {
        self.id
    }

    fn begin_step(&mut self, dt_us: u32, wind: Vec3, ground: f64) -> Result<()> {
        self.quad.step(&self.pwm, wind, -ground - self.offset.z, dt_us as f64 * 1e-6);
        self.time_us += dt_us as u64;
        let q = &self.quad;
        // ArduPilot rounds each time difference down to a whole microsecond. Without this
        // tiny stretch, 0.001 s can become 999 us and its clock slowly falls behind.
        let t = self.time_us as f64 * 1e-6 * (1.0 + 1e-9);
        let (g, a, p, v, r) = (q.gyro_reading, q.accel_reading, q.pos, q.vel, q.att);
        let m = &mut self.message;
        m.clear();
        write!(
            m,
            "\n{{\"timestamp\":{t:.12},\"imu\":{{\"gyro\":[{:.8},{:.8},{:.8}],\"accel_body\":[{:.7},{:.7},{:.7}]}},\
             \"position\":[{:.6},{:.6},{:.6}],\"quaternion\":[{:.10},{:.10},{:.10},{:.10}],\
             \"velocity\":[{:.7},{:.7},{:.7}],\"velocity_wind\":[{:.4},{:.4},{:.4}],\
             \"battery\":{{\"voltage\":{:.4},\"current\":{:.4}}}}}\n",
            g.x, g.y, g.z, a.x, a.y, a.z, p.x, p.y, p.z, r.w, r.x, r.y, r.z, v.x, v.y, v.z, wind.x, wind.y, wind.z, q.volts, q.amps
        )?;
        let peer = self.peer.context("ArduPilot has not sent motor values yet")?;
        self.udp.send_to(m.as_bytes(), peer).with_context(|| format!("drone {}: sending sensors", self.id))?;
        Ok(())
    }

    fn end_step(&mut self) -> Result<()> {
        let mut buf = [0u8; 128];
        let begun = Instant::now();
        loop {
            match self.udp.recv_from(&mut buf) {
                Ok((n, from)) if n >= 40 => {
                    let magic = u16::from_le_bytes([buf[0], buf[1]]);
                    let frame = u32::from_le_bytes(buf[4..8].try_into().unwrap());
                    // ArduPilot repeats a packet if we were paused for over a second. Answering
                    // twice would put it one step ahead, so repeats are ignored.
                    if (magic != MAGIC_16 && magic != MAGIC_32) || self.last_frame == Some(frame) {
                        continue;
                    }
                    self.peer = Some(from);
                    self.last_frame = Some(frame);
                    for (i, p) in self.pwm.iter_mut().enumerate() {
                        *p = u16::from_le_bytes([buf[8 + 2 * i], buf[9 + 2 * i]]);
                    }
                    return self.read_mavlink();
                }
                Ok(_) => {}
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => {
                    // ArduPilot may itself be waiting for us to empty its MAVLink link.
                    self.read_mavlink()?;
                    if let Some(status) = self.child.try_wait()? {
                        bail!("drone {}: ArduPilot stopped ({status}):\n{}", self.id, tail(&self.console));
                    }
                    if begun.elapsed() > Duration::from_secs(60) {
                        bail!("drone {}: ArduPilot has not answered for 60 s:\n{}", self.id, tail(&self.console));
                    }
                }
                Err(e) => return Err(e).with_context(|| format!("drone {}: waiting for motors", self.id)),
            }
        }
    }

    fn deliver(&mut self, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            match self.tcp.write(bytes) {
                Ok(n) => bytes = &bytes[n..],
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => std::thread::yield_now(),
                Err(e) => return Err(e).with_context(|| format!("drone {}: sending MAVLink", self.id)),
            }
        }
        Ok(())
    }

    fn take_outgoing(&mut self, out: &mut Vec<Vec<u8>>) {
        out.append(&mut self.outgoing);
    }

    fn state(&self) -> VehicleState {
        VehicleState {
            pos: self.quad.pos + self.offset,
            vel: self.quad.vel,
            attitude: self.quad.att,
            battery_v: self.quad.volts,
            battery_used_ah: self.quad.used_ah,
            armed: self.armed,
            mode: self.mode,
        }
    }

    /// Silences the simulated receiver, as heavy jamming does. ArduPilot has to notice and cope.
    fn gps(&mut self, works: bool) -> Result<()> {
        let f = mavlink::Writer::new(255, 192).set_param(self.id as u8, "SIM_GPS1_ENABLE", works as u8 as f32);
        self.deliver(&f)
    }

    fn crash(&mut self, falls: bool) {
        self.quad.crashed = true;
        self.quad.falling = falls;
    }
}

impl Drop for ArduCopter {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Stops the process if startup fails part-way.
struct Guard(Option<Child>);
impl Drop for Guard {
    fn drop(&mut self) {
        if let Some(c) = &mut self.0 {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

fn parameters(l: &Launch) -> String {
    let a = &l.airframe;
    let failsafe = match l.failsafe {
        GcsFailsafe::Off => 0.0,
        GcsFailsafe::Rtl => 1.0,
        GcsFailsafe::Land => 5.0,
    };
    let mut p: BTreeMap<String, f64> = [
        ("FRAME_CLASS", 1.0),
        ("FRAME_TYPE", 1.0), // X
        ("FS_GCS_ENABLE", failsafe),
        ("FS_GCS_TIMEOUT", l.failsafe_s),
        ("AUTO_OPTIONS", 3.0), // arm and take off in Auto without a pilot
        ("MOT_THST_EXPO", a.thrust_expo),
        ("MOT_THST_HOVER", a.hover_throttle.clamp(0.125, 0.6875)),
        ("MOT_BAT_VOLT_MAX", a.battery_full_v),
        ("MOT_BAT_VOLT_MIN", a.battery_empty_v * 0.9),
        ("BATT_CAPACITY", (a.battery_ah * 1000.0).min(1e6)),
        ("SIM_BATT_VOLTAGE", a.battery_full_v),
        ("SIM_GPS1_NOISE", a.gps_noise_m),
        ("LOG_BACKEND_TYPE", l.keep_logs as u8 as f64),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_string(), v))
    .collect();
    if let Some(f) = &l.follow {
        let (s, c) = f.bearing_deg.to_radians().sin_cos();
        let set = [
            ("FOLL_ENABLE", 1.0),
            ("FOLL_SYSID", f.leader as f64),
            ("FOLL_DIST_MAX", 0.0), // no limit
            ("FOLL_OFS_TYPE", 0.0), // north, east, down
            ("FOLL_OFS_X", f.distance_m * c),
            ("FOLL_OFS_Y", f.distance_m * s),
            ("FOLL_OFS_Z", -f.above_m),
            // Compare heights above sea level, because the two may have taken off from
            // different heights.
            ("FOLL_ALT_TYPE", 0.0),
        ];
        p.extend(set.map(|(k, v)| (k.to_string(), v)));
    }
    p.extend(l.extra.iter().map(|(k, v)| (k.to_string(), *v)));
    p.extend(l.params.iter().map(|(k, v)| (k.clone(), *v)));
    p.iter().map(|(k, v)| format!("{k} {v}\n")).collect()
}

fn tail(p: &std::path::Path) -> String {
    let text = std::fs::read(p).map(|b| String::from_utf8_lossy(&b).into_owned()).unwrap_or_default();
    let lines: Vec<&str> = text.lines().collect();
    lines[lines.len().saturating_sub(15)..].join("\n")
}
