//! Talks to the ns-3 program in `ns3-adapter/` over a local socket.
//! The message format is described in docs/ns3-protocol.md.
use anyhow::{bail, ensure, Context, Result};
use dm_config::{Antenna, Fading, NetworkCfg};
use dm_core::{Delivery, Loss, Network, Reason, Step, Traffic};
use std::io::{BufReader, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

pub const MAGIC: u32 = 0x4853_4D44; // "DMSH"
pub const VERSION: u16 = 3;
const HELLO: u8 = 0;
const STEP: u8 = 1;
const RESULT: u8 = 2;

pub struct Ns3 {
    child: Child,
    to: UnixStream,
    from: BufReader<UnixStream>,
    buf: Vec<u8>,
}

struct SocketFile(PathBuf);
impl Drop for SocketFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

impl Ns3 {
    pub fn start(c: &NetworkCfg, program: &Path, drones: usize, seed: u64) -> Result<Ns3> {
        ensure!(
            program.is_file(),
            "the ns-3 adapter is not built (looked for {}). Run scripts/setup.sh, or use network.backend = \"simple\".",
            program.display()
        );
        // Kept in /tmp because macOS limits socket paths to about 100 characters.
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let n = COUNT.fetch_add(1, Ordering::Relaxed);
        let path = SocketFile(format!("/tmp/dronemesh-{}-{n}.sock", std::process::id()).into());
        let listener = UnixListener::bind(&path.0).with_context(|| format!("cannot create {}", path.0.display()))?;
        listener.set_nonblocking(true)?;

        let onoff = |b: bool| if b { "1" } else { "0" };
        let mut child = Command::new(program)
            .arg(format!("--socket={}", path.0.display()))
            .arg(format!("--nodes={}", drones + 1))
            // ns-3 needs a seed above zero.
            .arg(format!("--seed={}", seed % 0x7FFF_FFFF + 1))
            .arg(format!("--routing={}", c.routing.as_str()))
            .arg(format!("--maxHops={}", c.max_hops))
            .arg(format!("--speedWeight={}", c.speed_weight))
            .arg(format!("--ground={}", c.ground_reflection))
            .arg(format!("--hello={}", c.olsr_hello_s))
            .arg(format!("--tc={}", c.olsr_tc_s))
            .arg(format!("--rate={}", c.wifi_rate))
            .arg(format!("--frequency={}", c.frequency_mhz))
            .arg(format!("--power={}", c.tx_power_dbm))
            .arg(format!("--exponent={}", c.loss_exponent))
            .arg(format!("--nakagami={}", if c.fading == Fading::Nakagami { c.nakagami_m } else { 0.0 }))
            .arg(format!("--dipole={}", onoff(c.antenna == Antenna::Dipole)))
            .arg(format!("--null={}", c.antenna_null_db))
            .arg(format!("--interferers={}", c.interferers.count))
            .arg(format!("--interfererKbps={}", c.interferers.rate_kbps))
            .arg(format!("--interfererBytes={}", c.interferers.packet_bytes))
            .arg(format!("--interfererRadius={}", c.interferers.radius_m))
            .stdin(Stdio::null())
            .spawn()
            .with_context(|| format!("cannot start {}", program.display()))?;

        let begun = Instant::now();
        let stream = loop {
            match listener.accept() {
                Ok((s, _)) => break s,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    if let Some(status) = child.try_wait()? {
                        bail!("the ns-3 adapter stopped at startup ({status}); its message is above");
                    }
                    if begun.elapsed() > Duration::from_secs(30) {
                        let _ = child.kill();
                        let _ = child.wait();
                        bail!("the ns-3 adapter did not connect within 30 s");
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(e) => return Err(e.into()),
            }
        };
        // macOS hands the listener's non-blocking setting on to the new socket.
        stream.set_nonblocking(false)?;
        stream.set_read_timeout(Some(Duration::from_secs(300)))?;
        let mut me = Ns3 { child, from: BufReader::with_capacity(1 << 16, stream.try_clone()?), to: stream, buf: vec![] };
        let hello = me.read(HELLO)?;
        let mut r = Reader(&hello);
        let (magic, version) = (r.u32()?, r.u16()?);
        ensure!(
            magic == MAGIC && version == VERSION,
            "the ns-3 adapter speaks version {version}, but this program needs {VERSION}. Rebuild it with scripts/build-ns3-adapter.sh."
        );
        Ok(me)
    }

    fn read(&mut self, kind: u8) -> Result<Vec<u8>> {
        let mut head = [0u8; 5];
        if let Err(e) = self.from.read_exact(&mut head) {
            let status = self.child.try_wait().ok().flatten();
            return Err(e).with_context(|| format!("the ns-3 adapter stopped answering (exit: {status:?}); any message is above"));
        }
        let len = u32::from_le_bytes(head[..4].try_into().unwrap()) as usize;
        ensure!(head[4] == kind && len < 1 << 28, "unexpected message {} from the ns-3 adapter", head[4]);
        let mut body = vec![0; len];
        self.from.read_exact(&mut body)?;
        Ok(body)
    }
}

impl Network for Ns3 {
    fn name(&self) -> &str {
        "ns3"
    }
    fn advance(&mut self, s: &Step) -> Result<Traffic> {
        let Step { until, nodes, send, blocked } = *s;
        let b = &mut self.buf;
        b.clear();
        b.extend([0; 4]);
        b.push(STEP);
        b.extend(until.to_le_bytes());
        b.extend((nodes.len() as u16).to_le_bytes());
        for n in nodes {
            b.extend(n.id.to_le_bytes());
            b.push(n.radio_on as u8);
            b.extend(n.jam_dbm.to_le_bytes());
            // ns-3 uses z for height, so the "down" axis is flipped.
            for v in [n.pos, n.vel, n.antenna] {
                for x in [v.x, v.y, -v.z] {
                    b.extend(x.to_le_bytes());
                }
            }
        }
        b.extend((blocked.len() as u32).to_le_bytes());
        for p in blocked {
            b.extend(p.a.to_le_bytes());
            b.extend(p.b.to_le_bytes());
            b.extend(p.db.to_le_bytes());
        }
        b.extend((send.len() as u32).to_le_bytes());
        for p in send {
            b.extend(p.id.to_le_bytes());
            b.extend(p.src.to_le_bytes());
            b.extend(p.dst.to_le_bytes());
            b.extend(p.bytes.to_le_bytes());
            b.extend(p.sent.to_le_bytes());
        }
        let len = (b.len() - 5) as u32;
        b[..4].copy_from_slice(&len.to_le_bytes());
        self.to.write_all(b).context("sending to the ns-3 adapter")?;

        let body = self.read(RESULT)?;
        let mut r = Reader(&body);
        ensure!(r.u64()? == until, "the ns-3 adapter is at a different time");
        let n = r.u32()?;
        let mut out = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let (id, at, to, hops) = (r.u64()?, r.u64()?, r.u16()?, r.u16()?);
            let relays = (0..hops).map(|_| r.u16()).collect::<Result<_>>()?;
            out.push(Delivery { id, at, to, relays });
        }
        let n = r.u32()?;
        let mut lost = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let (id, [why], node) = (r.u64()?, r.take::<1>()?, r.u16()?);
            let reason = match why {
                1 => Reason::NoRoute,
                2 => Reason::Looped,
                3 => Reason::NoReply,
                4 => Reason::QueueFull,
                5 => Reason::TooOld,
                6 => Reason::RadioOff,
                7 => Reason::Jammed,
                _ => bail!("the ns-3 adapter gave unknown reason {why}"),
            };
            lost.push(Loss { id, reason, node });
        }
        Ok(Traffic { delivered: out, lost })
    }
}

impl Drop for Ns3 {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

struct Reader<'a>(&'a [u8]);
impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N]> {
        let (a, b) = self.0.split_first_chunk::<N>().context("short message from the ns-3 adapter")?;
        self.0 = b;
        Ok(*a)
    }
    fn u16(&mut self) -> Result<u16> {
        self.take().map(u16::from_le_bytes)
    }
    fn u32(&mut self) -> Result<u32> {
        self.take().map(u32::from_le_bytes)
    }
    fn u64(&mut self) -> Result<u64> {
        self.take().map(u64::from_le_bytes)
    }
}
