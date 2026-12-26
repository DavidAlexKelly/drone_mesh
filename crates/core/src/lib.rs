//! Shared types and the five interfaces that keep the simulator's parts swappable:
//! [`Vehicle`], [`Network`], [`Satellite`], [`LinkPolicy`] and [`World`].
pub mod geo;
pub mod mavlink;
pub mod math;
pub mod rng;

use anyhow::Result;
use math::{Quat, Vec3};

/// Simulated time in nanoseconds.
pub type Time = u64;
pub const SECOND: Time = 1_000_000_000;

pub fn secs(t: Time) -> f64 {
    t as f64 / SECOND as f64
}
pub fn from_secs(s: f64) -> Time {
    (s * SECOND as f64).round().max(0.0) as Time
}

/// Node 0 is the ground station. Drones are 1, 2, 3 and so on.
pub type NodeId = u16;
pub const GROUND: NodeId = 0;
/// A destination meaning every node in radio range.
pub const EVERYONE: NodeId = NodeId::MAX;

/// What the radio models need to know about a node. Positions are relative to the site.
#[derive(Clone, Copy, Debug)]
pub struct NodeState {
    pub id: NodeId,
    pub pos: Vec3,
    pub vel: Vec3,
    /// Direction the antenna points, as a unit vector (North, East, Down).
    pub antenna: Vec3,
    pub radio_on: bool,
    pub satellite_on: bool,
    /// Strength of jamming at its mesh radio.
    pub jam_dbm: f64,
}

/// Weaker than anything that matters.
pub const NO_JAMMING: f64 = -200.0;
/// A mesh radio's own noise over a 20 MHz channel, in dBm: heat plus a typical 7 dB receiver.
pub const RADIO_NOISE: f64 = -94.0;
/// Wi-Fi holds back while it hears this much power, so above it a radio never gets to send.
pub const WIFI_WAITS: f64 = -62.0;

/// A packet as the radio models see it. The payload stays with the coordinator.
#[derive(Clone, Copy, Debug)]
pub struct PacketMeta {
    pub id: u64,
    pub src: NodeId,
    pub dst: NodeId,
    pub bytes: u16,
    pub sent: Time,
}

/// Extra radio loss between two nodes because something is in the way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairLoss {
    pub a: NodeId,
    pub b: NodeId,
    pub db: f32,
}

/// One time step for a radio model.
#[derive(Clone, Copy)]
pub struct Step<'a> {
    /// Run to this time.
    pub until: Time,
    /// Every node, in order of id.
    pub nodes: &'a [NodeState],
    /// New packets. `dst` may be [`EVERYONE`].
    pub send: &'a [PacketMeta],
    /// Pairs whose obstruction changed since the last step. Zero clears it.
    pub blocked: &'a [PairLoss],
}

#[derive(Clone, Debug)]
pub struct Delivery {
    pub id: u64,
    pub at: Time,
    pub to: NodeId,
    /// Nodes that relayed the packet, in order. Empty for a direct link.
    pub relays: Vec<NodeId>,
}

/// Why a packet was lost.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Reason {
    /// The mesh knew no way to the destination.
    NoRoute,
    /// Passed round until it reached the hop limit.
    Looped,
    /// The next radio never confirmed it, after every retry.
    NoReply,
    QueueFull,
    /// Waited too long for its turn on the air.
    TooOld,
    RadioOff,
    /// Jamming at the sender stops its radio from ever finding a quiet moment, or drowns the
    /// packet at the receiver.
    Jammed,
    /// Random loss set in the scenario.
    Random,
    OutOfRange,
    /// Terrain or a building was in the way.
    Blocked,
    NoSatellite,
}

impl Reason {
    pub fn as_str(self) -> &'static str {
        match self {
            Reason::NoRoute => "no_route",
            Reason::Looped => "looped",
            Reason::NoReply => "no_reply",
            Reason::QueueFull => "queue_full",
            Reason::TooOld => "too_old",
            Reason::RadioOff => "radio_off",
            Reason::Jammed => "jammed",
            Reason::Random => "random",
            Reason::OutOfRange => "out_of_range",
            Reason::Blocked => "blocked",
            Reason::NoSatellite => "no_satellite",
        }
    }
}

/// A loss is only a likely one: the packet may still arrive if just its receipt went missing.
#[derive(Clone, Copy, Debug)]
pub struct Loss {
    pub id: u64,
    pub reason: Reason,
    /// Where it was lost.
    pub node: NodeId,
}

#[derive(Clone, Debug, Default)]
pub struct Traffic {
    pub delivered: Vec<Delivery>,
    pub lost: Vec<Loss>,
}

/// Carries packets between nodes over the local radio network.
pub trait Network: Send {
    fn name(&self) -> &str;
    /// Hand over new packets, move the nodes, run to the step's end and return what happened.
    fn advance(&mut self, step: &Step) -> Result<Traffic>;
}

#[derive(Clone, Debug, PartialEq)]
pub struct SatelliteView {
    pub name: String,
    pub elevation_deg: f64,
    /// One-way time to the ground station.
    pub delay_ms: f64,
}

/// Carries packets by satellite between a drone and the ground station, or two drones.
pub trait Satellite: Send {
    fn name(&self) -> &str;
    fn advance(&mut self, step: &Step) -> Result<Traffic>;
    /// The satellite now serving a drone, if any.
    fn view(&self, node: NodeId) -> Option<SatelliteView>;
}

/// Terrain and buildings. Positions are relative to the site: north, east, down.
pub trait World: Send + Sync {
    /// Height of the ground above the site origin, in metres.
    fn ground(&self, north: f64, east: f64) -> f64;
    /// Extra radio loss between two points, in dB.
    fn obstruction_db(&self, a: Vec3, b: Vec3, frequency_hz: f64) -> f64;
    fn inside_building(&self, p: Vec3) -> bool;
    /// Whether something hides the sky in this direction (a unit vector: north, east, down).
    fn sky_blocked(&self, from: Vec3, towards: Vec3) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Route {
    Mesh,
    Satellite,
    /// Send a copy each way; the receiver keeps the first.
    Both,
}

impl Route {
    pub fn as_str(self) -> &'static str {
        match self {
            Route::Mesh => "mesh",
            Route::Satellite => "satellite",
            Route::Both => "both",
        }
    }
}

/// What one end of a link can actually know. Policies never see the true state of the world.
#[derive(Clone, Copy, Debug)]
pub struct LinkObservation {
    pub now: Time,
    pub current: Route,
    /// When something last arrived over the mesh from the other end.
    pub mesh_last_heard: Time,
    /// Start of the current unbroken run of mesh arrivals.
    pub mesh_steady_since: Time,
    /// Share of recent test packets that got through the mesh, in the worse direction.
    pub mesh_share: f64,
    pub satellite_available: bool,
}

/// Chooses how one end of a link sends its traffic. Each end has its own copy.
pub trait LinkPolicy: Send {
    fn name(&self) -> &str;
    fn choose(&mut self, seen: &LinkObservation) -> Route;
}

/// The true state of a vehicle, for logs and radio models.
#[derive(Clone, Copy, Debug, Default)]
pub struct VehicleState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub attitude: Quat,
    pub battery_v: f64,
    pub battery_used_ah: f64,
    pub armed: bool,
    /// ArduPilot flight mode number.
    pub mode: u32,
}

/// Something that moves and talks MAVLink.
///
/// Each step has two halves so that many vehicles can compute at the same time:
/// the coordinator calls `begin_step` on all of them, then `end_step` on all of them.
pub trait Vehicle: Send {
    fn id(&self) -> NodeId;
    /// `ground` is the height of the ground below the vehicle, above the site origin.
    fn begin_step(&mut self, dt_us: u32, wind: Vec3, ground: f64) -> Result<()>;
    fn end_step(&mut self) -> Result<()>;
    /// MAVLink bytes that arrived for this vehicle.
    fn deliver(&mut self, bytes: &[u8]) -> Result<()>;
    /// MAVLink frames produced since the last call.
    fn take_outgoing(&mut self, out: &mut Vec<Vec<u8>>);
    fn state(&self) -> VehicleState;
    /// It has hit something and its motors stop. It either drops to the ground or stays where it is.
    fn crash(&mut self, falls: bool);
    /// Whether its GPS receiver has a fix, whenever that changes.
    fn gps(&mut self, _works: bool) -> Result<()> {
        Ok(())
    }
    /// Simulated time starts now; preparation is over.
    fn clock_starts(&mut self) {}
    /// False when the vehicle already knows its route and needs no mission upload.
    fn wants_mission(&self) -> bool {
        true
    }
}
