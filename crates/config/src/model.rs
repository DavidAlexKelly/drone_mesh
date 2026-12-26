use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Declares a settings table: unknown names are errors, missing ones use the default shown.
macro_rules! settings {
    ($(#[$m:meta])* $name:ident { $($(#[$fm:meta])* $f:ident : $t:ty = $d:expr),* $(,)? }) => {
        $(#[$m])*
        #[derive(Clone, Debug, Serialize, Deserialize)]
        #[serde(deny_unknown_fields, default)]
        pub struct $name { $($(#[$fm])* pub $f: $t),* }
        impl Default for $name { fn default() -> Self { $name { $($f: $d),* } } }
    };
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub schema: u32,
    #[serde(default = "default_name")]
    pub name: String,
    #[serde(default)]
    pub seed: u64,
    /// Longest simulated time, counted from when the network starts.
    #[serde(default = "default_duration")]
    pub duration_s: f64,
    #[serde(default = "yes")]
    pub stop_when_landed: bool,
    #[serde(default)]
    pub time: TimeCfg,
    #[serde(default)]
    pub site: Site,
    #[serde(default)]
    pub ground: Ground,
    pub vehicles: Vec<VehicleGroup>,
    #[serde(default)]
    pub wind: Wind,
    #[serde(default)]
    pub network: NetworkCfg,
    #[serde(default)]
    pub satellite: SatelliteCfg,
    #[serde(default)]
    pub link_policy: LinkPolicyCfg,
    #[serde(default)]
    pub drone_messages: DroneMessages,
    #[serde(default)]
    pub world: WorldCfg,
    #[serde(default)]
    pub collisions: Collisions,
    #[serde(default)]
    pub avoidance: Avoidance,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub jammers: Vec<Jammer>,
    #[serde(default)]
    pub gps: Gps,
    #[serde(default)]
    pub search: Search,
    #[serde(default)]
    pub events: Vec<Event>,
    #[serde(default)]
    pub record: RecordCfg,
}

fn default_name() -> String {
    "scenario".into()
}
fn default_duration() -> f64 {
    600.0
}
fn yes() -> bool {
    true
}

settings!(TimeCfg {
    /// Flight physics steps per second. One step must be a whole number of microseconds.
    physics_hz: u32 = 1000,
    /// How often positions and packets are exchanged with the network.
    network_window_ms: f64 = 2.0,
    /// 0 runs as fast as possible. 1 is real time.
    speed: f64 = 0.0,
});

settings!(Site {
    latitude: f64 = -35.363262,
    longitude: f64 = 149.165237,
    altitude_m: f64 = 584.0,
});

settings!(Ground {
    /// North and east of the site origin, in metres.
    position: [f64; 2] = [0.0, 0.0],
    antenna_height_m: f64 = 2.0,
    /// When the ground station arms the drones and starts their missions.
    start_at_s: f64 = 5.0,
    telemetry_hz: u16 = 4,
    heartbeat_hz: f64 = 1.0,
    /// Seconds between round-trip time checks. 0 turns them off.
    ping_every_s: f64 = 1.0,
    /// Forward telemetry to QGroundControl and accept its commands.
    qgroundcontrol: bool = false,
    qgroundcontrol_address: String = "127.0.0.1:14550".into(),
});

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum VehicleKind {
    /// Real ArduPilot copter software.
    ArduCopter,
    /// A simple point that follows its route. Fast, and needs no ArduPilot.
    Path,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Finish {
    Rtl,
    Land,
    Hold,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum GcsFailsafe {
    Off,
    Rtl,
    Land,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub enum Formation {
    Line {
        #[serde(default = "spacing")]
        spacing_m: f64,
        #[serde(default)]
        direction_deg: f64,
        #[serde(default)]
        start: [f64; 2],
    },
    Grid {
        #[serde(default = "spacing")]
        spacing_m: f64,
        columns: usize,
        #[serde(default)]
        start: [f64; 2],
    },
    List { positions: Vec<[f64; 2]> },
}
fn spacing() -> f64 {
    5.0
}

impl Formation {
    /// Start position of the i-th drone: metres north and east of the site.
    pub fn position(&self, i: usize) -> [f64; 2] {
        match self {
            Formation::Line { spacing_m, direction_deg, start } => {
                let (s, c) = direction_deg.to_radians().sin_cos();
                let d = spacing_m * i as f64;
                [start[0] + d * c, start[1] + d * s]
            }
            Formation::Grid { spacing_m, columns, start } => {
                let n = (*columns).max(1);
                [start[0] + (i / n) as f64 * spacing_m, start[1] + (i % n) as f64 * spacing_m]
            }
            Formation::List { positions } => positions.get(i).copied().unwrap_or([0.0, 0.0]),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RouteFrom {
    /// Waypoints are measured from the site origin.
    Site,
    /// Waypoints are measured from each drone's own start, which keeps the formation.
    Start,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleGroup {
    pub kind: VehicleKind,
    #[serde(default = "one")]
    pub count: usize,
    #[serde(default = "default_formation")]
    pub formation: Formation,
    /// Waypoints: [north m, east m, height m] with an optional fourth value, seconds to wait there.
    #[serde(default)]
    pub route: Vec<Vec<f64>>,
    #[serde(default = "from_start")]
    pub route_from: RouteFrom,
    /// A QGroundControl .waypoints file, used instead of `route`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mission: Option<String>,
    /// Logged positions to fly through exactly, used instead of `route`. For `path` vehicles. The
    /// columns are those of a run's trajectory.csv; only time and position are needed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub track: Option<String>,
    /// Which drone in the track file to copy. Further drones in the group take the next numbers.
    #[serde(default = "first_drone")]
    pub track_drone: u16,
    #[serde(default = "default_speed")]
    pub speed_ms: f64,
    #[serde(default = "default_finish")]
    pub finish: Finish,
    /// What ArduPilot does when it stops hearing the ground station.
    #[serde(default = "default_failsafe")]
    pub gcs_failsafe: GcsFailsafe,
    /// How long without hearing the ground station before it does that. ArduPilot allows 2 to 120.
    #[serde(default = "default_failsafe_s")]
    pub gcs_failsafe_s: f64,
    /// Extra ArduPilot parameters.
    #[serde(default)]
    pub params: BTreeMap<String, f64>,
    #[serde(default)]
    pub airframe: Airframe,
}
fn first_drone() -> u16 {
    1
}
fn one() -> usize {
    1
}
fn default_formation() -> Formation {
    Formation::Line { spacing_m: spacing(), direction_deg: 90.0, start: [0.0, 0.0] }
}
fn from_start() -> RouteFrom {
    RouteFrom::Start
}
fn default_speed() -> f64 {
    8.0
}
fn default_finish() -> Finish {
    Finish::Rtl
}
fn default_failsafe_s() -> f64 {
    5.0
}
fn default_failsafe() -> GcsFailsafe {
    GcsFailsafe::Rtl
}

settings!(
    /// Physical description of a four-motor drone.
    Airframe {
        mass_kg: f64 = 3.0,
        /// Centre to motor.
        arm_m: f64 = 0.35,
        /// Resistance to rolling, pitching and yawing, in kg m^2.
        inertia: [f64; 3] = [0.023, 0.023, 0.046],
        /// Throttle needed to hover with a full battery, 0 to 1.
        hover_throttle: f64 = 0.39,
        /// Bend of the throttle-to-thrust curve. ArduPilot's MOT_THST_EXPO.
        thrust_expo: f64 = 0.65,
        motor_lag_s: f64 = 0.02,
        /// Drag area (drag coefficient x frontal area) in m^2.
        drag_area_m2: f64 = 0.06,
        /// Extra drag from the rotors, in N per m/s.
        rotor_drag: f64 = 0.25,
        spin_damping: f64 = 3.3,
        battery_ah: f64 = 10.0,
        battery_full_v: f64 = 12.6,
        battery_empty_v: f64 = 10.5,
        battery_resistance_ohm: f64 = 0.01,
        hover_current_a: f64 = 29.0,
        /// Standard deviation of accelerometer noise in m/s^2.
        accel_noise: f64 = 0.05,
        /// Standard deviation of gyroscope noise in rad/s.
        gyro_noise: f64 = 0.002,
        /// ArduPilot's SIM_GPS1_NOISE, in metres.
        gps_noise_m: f64 = 0.2,
    }
);

settings!(Wind {
    speed_ms: f64 = 0.0,
    /// Direction the wind comes from, in degrees clockwise from north.
    from_deg: f64 = 270.0,
    /// Standard deviation of gusts in each direction.
    gust_ms: f64 = 0.0,
    /// How long a gust lasts, roughly.
    gust_time_s: f64 = 3.0,
});

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Backend {
    Simple,
    Ns3,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Routing {
    /// Fewest hops, using ns-3's own OLSR.
    Olsr,
    /// Fewest hops, using our copy of OLSR. Only for checking the copy.
    Hops,
    /// Fewest expected transmissions, so weak links are avoided.
    Etx,
    /// Like `etx`, but also avoids links whose ends are moving apart.
    #[serde(rename = "etx_speed")]
    EtxSpeed,
    /// Uses the true link quality with no messages. Shows the most any routing could achieve.
    #[serde(rename = "best_possible")]
    BestPossible,
    /// No relaying: every packet must arrive in one hop.
    Direct,
}

impl Routing {
    pub fn as_str(self) -> &'static str {
        match self {
            Routing::Olsr => "olsr",
            Routing::Hops => "hops",
            Routing::Etx => "etx",
            Routing::EtxSpeed => "etx_speed",
            Routing::BestPossible => "best_possible",
            Routing::Direct => "direct",
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Fading {
    None,
    Nakagami,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Antenna {
    /// Equal in all directions.
    Isotropic,
    /// A vertical rod on the drone. Weak straight above and below, and tilts with the drone.
    Dipole,
}

settings!(NetworkCfg {
    backend: Backend = Backend::Simple,
    /// Radio settings for a kind of place: see `presets.rs`. Settings given here still win.
    #[serde(skip_serializing_if = "Option::is_none")]
    preset: Option<String> = None,
    simple: SimpleNet = SimpleNet::default(),
    routing: Routing = Routing::Olsr,
    /// Seconds between OLSR neighbour messages. Shorter reacts faster but uses more airtime.
    olsr_hello_s: f64 = 1.0,
    olsr_tc_s: f64 = 2.0,
    /// How strongly `etx_speed` avoids links that are stretching.
    speed_weight: f64 = 0.2,
    /// Relays allowed before a packet is dropped. Lower values cut short any routing loops.
    max_hops: u8 = 64,
    /// An ns-3 Wi-Fi rate name.
    wifi_rate: String = "ErpOfdmRate6Mbps".into(),
    frequency_mhz: f64 = 2437.0,
    tx_power_dbm: f64 = 16.0,
    /// 2.0 is open space. Higher values lose signal faster with distance.
    loss_exponent: f64 = 2.2,
    fading: Fading = Fading::Nakagami,
    /// Higher is steadier. 1 is severe fading; 3 suits a mostly clear path.
    nakagami_m: f64 = 3.0,
    antenna: Antenna = Antenna::Dipole,
    /// Deepest extra loss each dipole can add, in dB. Reflections stop real ones reaching zero.
    antenna_null_db: f64 = 12.0,
    /// Strength of the echo off flat ground, 0 (none) to 1 (like a mirror).
    ground_reflection: f64 = 0.0,
    /// Other transmitters sharing the channel, spread around the site.
    interferers: Interferers = Interferers::default(),
});

settings!(Interferers {
    count: u32 = 0,
    rate_kbps: f64 = 500.0,
    packet_bytes: u32 = 1000,
    radius_m: f64 = 150.0,
});

settings!(
    /// A quick network with fixed behaviour. One hop, no interference.
    SimpleNet {
        delay_ms: f64 = 2.0,
        /// Standard deviation of extra random delay.
        jitter_ms: f64 = 0.0,
        /// Chance of losing each packet, 0 to 1.
        loss: f64 = 0.0,
        /// Send rate per node. 0 means unlimited.
        rate_kbps: f64 = 0.0,
        /// Packets beyond this distance are lost. 0 means unlimited.
        range_m: f64 = 0.0,
        /// Packets are lost when terrain or buildings add more than this.
        blocked_above_db: f64 = 15.0,
        /// Packets are lost when jamming at either end is stronger than this.
        jammed_above_dbm: f64 = -80.0,
    }
);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum System {
    /// Every setting below is used as it stands.
    Custom,
    Starlink,
    Iridium,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Handover {
    /// Keep a satellite until it is no longer usable.
    Late,
    /// Choose again at fixed times, as Starlink does.
    Scheduled,
}

settings!(SatelliteCfg {
    enabled: bool = false,
    /// `starlink` and `iridium` fill in the settings below; any you give still win.
    system: System = System::Custom,
    /// A file of orbit data (CelesTrak CSV, or older two-line sets), used instead of `constellation`.
    #[serde(skip_serializing_if = "Option::is_none")]
    orbits: Option<String> = None,
    constellation: Constellation = Constellation::default(),
    /// Real-world date and time when the network starts (UTC), or "orbits" for the time the
    /// orbit file describes.
    start_utc: String = "2026-12-24T12:00:00Z".into(),
    min_elevation_deg: f64 = 25.0,
    /// Latitude and longitude of the satellite operator's ground gateway.
    gateway: [f64; 2] = [-33.9, 150.9],
    /// Satellites pass traffic to each other, so drone and gateway need not see the same one.
    cross_links: bool = false,
    /// Fixed delay from gateway to our ground station, plus equipment time. One way.
    processing_ms: f64 = 15.0,
    /// Typical extra random delay per packet.
    jitter_ms: f64 = 0.0,
    /// Data rate per drone, from the drone.
    #[serde(alias = "up_kbps")]
    rate_kbps: f64 = 1000.0,
    /// Data rate per drone, to the drone. 0 means the same as `rate_kbps`.
    down_kbps: f64 = 0.0,
    loss: f64 = 0.001,
    handover: Handover = Handover::Late,
    /// Service gap when changing satellite.
    handover_ms: f64 = 50.0,
    /// For scheduled handover: how often satellites are chosen, and the first moment past
    /// each minute.
    schedule_s: f64 = 15.0,
    schedule_offset_s: f64 = 12.0,
    /// Delay is raised by up to `spike_ms` for this long after and before each change.
    spike_after_ms: f64 = 0.0,
    spike_before_ms: f64 = 0.0,
    spike_ms: f64 = 0.0,
    /// Average time between changes of beam within one satellite. 0 for none.
    beam_change_s: f64 = 0.0,
    /// Average time between longer outages, and their typical length. 0 for none.
    outage_every_s: f64 = 0.0,
    outage_s: f64 = 30.0,
    congestion: Congestion = Congestion::default(),
    /// Rainfall in mm per hour. 5 is moderate, 25 heavy. Weakens high-frequency systems.
    rain_mm_h: f64 = 0.0,
    /// Radio frequency to the drone, which decides how much rain matters.
    frequency_ghz: f64 = 12.0,
});

settings!(
    /// Capacity shared by our drones and everyone else nearby. This is an informed estimate:
    /// operators do not publish how they share it.
    Congestion {
        /// Total for the area in each direction. 0 means unlimited.
        capacity_kbps: f64 = 0.0,
        /// Share used by other people at the busiest time, 0 to 1.
        background_load: f64 = 0.0,
        /// Follow the time of day at the site: busiest at 20:00, quietest at 04:00.
        daily_pattern: bool = false,
        /// How much the load wanders, as a standard deviation.
        variation: f64 = 0.0,
        /// Data that can wait per direction before packets are dropped.
        queue_kb: f64 = 64.0,
    }
);

settings!(
    /// An evenly spread set of circular orbits (a Walker delta pattern).
    Constellation {
        altitude_km: f64 = 550.0,
        inclination_deg: f64 = 53.0,
        planes: u32 = 72,
        satellites_per_plane: u32 = 22,
        phasing: u32 = 17,
        /// Planes spread over half a turn, so that satellites travel north on one side of the
        /// Earth and south on the other. Iridium does this.
        polar: bool = false,
    }
);

settings!(
    /// Messages between drones.
    DroneMessages {
        /// How often each drone tells its neighbours where it is. 0 for never.
        position_hz: f64 = 0.0,
        /// Share of these that a drone fails to hear, on top of what the radio loses. For tests.
        position_loss: f64 = 0.0,
        follow: Vec<Follow> = vec![],
        direct: Vec<Direct> = vec![],
    }
);

/// One drone keeps station on another, using only the positions it hears.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Follow {
    pub drone: u16,
    pub leader: u16,
    #[serde(default = "follow_distance")]
    pub distance_m: f64,
    /// Direction from leader to follower, in degrees clockwise from north.
    #[serde(default = "south")]
    pub bearing_deg: f64,
    /// Height above the leader.
    #[serde(default)]
    pub above_m: f64,
}
fn follow_distance() -> f64 {
    15.0
}
fn south() -> f64 {
    180.0
}

/// Regular messages from one drone to another, over as many relays as needed.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Direct {
    pub from: u16,
    pub to: u16,
    #[serde(default = "every_second")]
    pub every_s: f64,
    #[serde(default = "message_bytes")]
    pub bytes: u16,
    #[serde(default)]
    pub start_s: f64,
}
fn every_second() -> f64 {
    1.0
}
fn message_bytes() -> u16 {
    100
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OnCrash {
    /// Record it and end the run.
    EndRun,
    /// Record it; that drone stays where it hit and the others carry on.
    StopDrone,
}

settings!(
    /// Terrain and buildings. With none given, the world is flat and empty.
    WorldCfg {
        /// Ground heights: a .tif, .hgt or .asc file in latitude and longitude.
        #[serde(skip_serializing_if = "Option::is_none")]
        terrain: Option<String> = None,
        /// Building outlines as GeoJSON, with a `height` or `building:levels` for each.
        #[serde(skip_serializing_if = "Option::is_none")]
        buildings: Option<String> = None,
        /// Tree heights above the ground: a grid like `terrain`.
        #[serde(skip_serializing_if = "Option::is_none")]
        trees: Option<String> = None,
        /// Loss per metre of leaves, and the most that trees can take. From measurements in mixed
        /// forest at 2.1 GHz (ITU-R P.833-10, table 1), scaled to 2.4 GHz.
        tree_loss_db_per_m: f64 = 0.35,
        tree_loss_max_db: f64 = 36.0,
        /// Behind buildings, limit the loss to the city-street average of 3GPP TR 38.901, since
        /// signals also bounce along streets. Off, only bending and walls count, which is harsher.
        street_reflections: bool = false,
        /// Lift routes to pass this far above everything below them, and move drones that would
        /// start in or beside a building to the nearest open place. 0 leaves both as written.
        keep_clear_m: f64 = 0.0,
        /// Hand-made buildings.
        boxes: Vec<BuildingBox> = vec![],
        /// Height for buildings in the file that do not give one.
        default_height_m: f64 = 6.0,
        /// Loss for each outside wall a signal passes through.
        wall_loss_db: f64 = 20.0,
        /// A pair's obstruction is worked out again after either has moved this far.
        update_m: f64 = 1.0,
        on_crash: OnCrash = OnCrash::StopDrone,
    }
);

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildingBox {
    /// Metres north and east of the site.
    pub centre: [f64; 2],
    /// Length north to south and width east to west, before turning.
    pub size: [f64; 2],
    pub height_m: f64,
    #[serde(default)]
    pub turn_deg: f64,
}

settings!(
    /// Drones hitting each other.
    Collisions {
        /// Two drones that touch both crash. Off, they pass through each other.
        enabled: bool = true,
        /// They touch when their middles are closer than this.
        drone_size_m: f64 = 0.5,
        /// Closer than this counts as a near miss.
        near_miss_m: f64 = 5.0,
    }
);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Avoid {
    Off,
    /// ArduPilot's own avoidance: each drone moves away by itself.
    Ardupilot,
    /// A shared rule decides who gives way, and that drone changes height.
    Agree,
}

settings!(
    /// Keeping drones apart, using only the positions they hear over the mesh.
    Avoidance {
        method: Avoid = Avoid::Off,
        /// Act when paths come closer than this, seen from above...
        distance_m: f64 = 10.0,
        /// ...and in height...
        height_m: f64 = 6.0,
        /// ...within this time.
        look_ahead_s: f64 = 10.0,
    }
);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolicyKind {
    MeshFirst,
    MeshOnly,
    SatelliteOnly,
    Both,
}

settings!(LinkPolicyCfg {
    kind: PolicyKind = PolicyKind::MeshFirst,
    failover_after_s: f64 = 3.0,
    /// Also leave the mesh when fewer than this share of test packets arrive over that time. A
    /// link that is only just alive can otherwise starve a drone of heartbeats.
    failover_below: f64 = 0.5,
    return_after_s: f64 = 10.0,
    /// How often each end tests the mesh with a small packet.
    probe_every_s: f64 = 0.5,
});

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    RadioOff,
    RadioOn,
    SatelliteOff,
    SatelliteOn,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Event {
    pub at_s: f64,
    pub action: Action,
    /// 0 is the ground station. Leave out to affect every node.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<u16>,
}

/// Something that floods the mesh's channel with noise.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Jammer {
    /// Metres north and east of the site. Leave out for a random open place in `search.size_m`,
    /// which changes with the seed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position: Option<[f64; 2]>,
    /// For a random place: at least this far from the ground station, because nobody would launch
    /// where nothing works.
    #[serde(default)]
    pub away_from_launch_m: f64,
    /// Above the ground, or above the roof if it is on a building.
    #[serde(default = "jammer_height")]
    pub height_m: f64,
    /// Total power in the mesh's channel, sent equally in all directions.
    #[serde(default = "jammer_power")]
    pub power_dbm: f64,
    /// Total power in the GPS band. Leave out to leave GPS alone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gps_power_dbm: Option<f64>,
    #[serde(default)]
    pub from_s: f64,
    #[serde(default = "for_ever")]
    pub to_s: f64,
    /// Local ups and downs that no map predicts: their typical size, and the distance at which
    /// they still share 37%, the usual definition.
    #[serde(default = "shadowing")]
    pub shadowing_db: f64,
    #[serde(default = "shadowing_distance")]
    pub shadowing_distance_m: f64,
}
fn jammer_height() -> f64 {
    2.0
}
fn jammer_power() -> f64 {
    20.0
}
fn for_ever() -> f64 {
    1e9
}
fn shadowing() -> f64 {
    4.0
}
fn shadowing_distance() -> f64 {
    30.0
}

settings!(
    /// How drones' GPS receivers stand up to jamming. These are typical figures, not one product's.
    Gps {
        /// Jamming at the receiver that breaks its fix. GPS itself arrives at about -130 dBm, and
        /// receivers cope with noise some 45 dB stronger.
        lost_above_dbm: f64 = -85.0,
        /// It finds its place again after this long below a lower level.
        back_below_dbm: f64 = -90.0,
        back_after_s: f64 = 5.0,
        /// GPS aerials face the sky, so they hear a jammer on the ground less well.
        from_below_db: f64 = 5.0,
        /// Typical random error of the receiver's own jamming reading.
        reading_error_db: f64 = 2.0,
    }
);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SearchMethod {
    Off,
    /// Fly back and forth over the whole area, whatever happens.
    Sweep,
    /// Go where the map is least certain, but only where a link home should survive, and back out
    /// soon after losing contact.
    Cautious,
    /// Go where the map is least certain, even out of contact, but only so deep that it can be out
    /// again before its autopilot gives up (`gcs_failsafe_s`).
    Bold,
}

settings!(
    /// Finding a jammer. Drones in a group with no route, mission or track take part.
    Search {
        method: SearchMethod = SearchMethod::Off,
        /// Middle of the square to search, in metres north and east of the site, and its side.
        centre: [f64; 2] = [0.0, 0.0],
        size_m: f64 = 800.0,
        /// The first drone's height above its start, and how much higher each of the others flies.
        height_m: f64 = 70.0,
        height_step_m: f64 = 6.0,
        /// Everyone heads home after this long, or once the jammer is placed this closely (as the
        /// radius that holds 90% of the chance).
        time_s: f64 = 420.0,
        good_enough_m: f64 = 40.0,
        /// Largest accepted chance of losing the link, and seconds of silence before backing out.
        /// Negative means the method's own: 0.6 and 4 for `cautious`. `bold` accepts any risk and
        /// works out for itself when to turn back.
        max_risk: f64 = -1.0,
        retreat_after_s: f64 = -1.0,
        /// Typical random error of one noise reading, and a fixed error that differs by drone.
        reading_error_db: f64 = 2.0,
        reading_bias_db: f64 = 1.0,
        /// How wrong the drones expect their own prediction of signal loss to be, in the open. Half of
        /// any loss from buildings, hills and trees is added to this.
        model_error_db: f64 = 6.0,
        /// Whether the drones carry the site map and allow for buildings, hills and trees.
        know_the_map: bool = true,
        /// Whether the drones watch for GPS jamming, when any jammer sends it: they map it too, keep
        /// away from where it would blind them, and carry on if they get their fix back. A `sweep`
        /// never does.
        heed_gps: bool = true,
        /// How far below the level that breaks a GPS fix they plan to stay. More is safer, but keeps
        /// them further from the jammer.
        gps_room_db: f64 = 7.0,
        /// Side of a map square, and the noise that counts as jammed when scoring.
        grid_m: f64 = 25.0,
        jammed_above_dbm: f64 = -80.0,
    }
);

settings!(RecordCfg {
    /// Position samples per second for each drone.
    trajectory_hz: f64 = 10.0,
    packets: bool = true,
    /// Keep ArduPilot's own flight logs and console output.
    autopilot_logs: bool = false,
});

impl VehicleGroup {
    /// Whether it takes part in a search, if there is one.
    pub fn searches(&self) -> bool {
        self.route.is_empty() && self.mission.is_none() && self.track.is_none()
    }
}

impl Scenario {
    pub fn vehicle_count(&self) -> usize {
        self.vehicles.iter().map(|v| v.count).sum()
    }

    /// Everything wrong with the settings, each naming the setting to change.
    pub fn problems(&self) -> Vec<String> {
        let mut p: Vec<String> = vec![];
        let mut need = |ok: bool, what: String| {
            if !ok {
                p.push(what)
            }
        };
        need(self.schema == crate::SCHEMA, format!("schema: this version reads {}, not {}", crate::SCHEMA, self.schema));
        need(
            !self.name.is_empty() && self.name.chars().all(|c| c.is_ascii_alphanumeric() || "-_".contains(c)),
            "name: use letters, digits, - and _ only".into(),
        );
        need(self.duration_s > 0.0, "duration_s: must be above 0".into());

        let hz = self.time.physics_hz;
        need((500..=4000).contains(&hz), "time.physics_hz: use 500 to 4000 (ArduPilot needs more than 400)".into());
        need(hz > 0 && 1_000_000 % hz.max(1) == 0, format!("time.physics_hz: {hz} does not divide 1,000,000; try 1000 or 800"));
        let steps = self.time.network_window_ms * hz as f64 / 1000.0;
        need(
            steps >= 0.999 && (steps - steps.round()).abs() < 1e-6,
            format!("time.network_window_ms: must hold a whole number of physics steps (now {steps:.3})"),
        );
        need(self.time.network_window_ms <= 100.0, "time.network_window_ms: must be 100 or less".into());
        need(self.time.speed >= 0.0, "time.speed: must be 0 or more".into());
        need(self.site.latitude.abs() <= 89.0, "site.latitude: must be between -89 and 89".into());
        need(self.site.longitude.abs() <= 180.0, "site.longitude: must be between -180 and 180".into());
        need((1..=50).contains(&self.ground.telemetry_hz), "ground.telemetry_hz: use 1 to 50".into());
        need(self.ground.heartbeat_hz > 0.0, "ground.heartbeat_hz: must be above 0".into());
        need(self.ground.ping_every_s >= 0.0, "ground.ping_every_s: must be 0 or more".into());

        let n = self.vehicle_count();
        need(n >= 1, "vehicles: add at least one drone".into());
        need(n <= 250, format!("vehicles: {n} drones; the limit is 250"));
        for (i, v) in self.vehicles.iter().enumerate() {
            let at = format!("vehicles.{i}");
            need(
                !v.route.is_empty() as u8 + v.mission.is_some() as u8 + v.track.is_some() as u8 == 1 || (v.searches() && self.search.method != SearchMethod::Off),
                format!("{at}: give one of `route`, `mission` or `track`, or turn `search` on"),
            );
            need(
                v.route.iter().all(|w| (3..=4).contains(&w.len()) && w[2] > 0.0),
                format!("{at}.route: each waypoint is [north, east, height] or [north, east, height, wait], with height above 0"),
            );
            need(v.kind != VehicleKind::Path || v.mission.is_none(), format!("{at}.mission: `path` vehicles only follow `route` or `track`"));
            need(v.kind == VehicleKind::Path || v.track.is_none(), format!("{at}.track: only `path` vehicles can copy a track"));
            need(v.speed_ms > 0.0 && v.speed_ms <= 20.0, format!("{at}.speed_ms: use 0 to 20"));
            if let Formation::List { positions } = &v.formation {
                need(positions.len() >= v.count, format!("{at}.formation.positions: {} given for {} drones", positions.len(), v.count));
            }
            need((2.0..=120.0).contains(&v.gcs_failsafe_s), format!("{at}.gcs_failsafe_s: use 2 to 120"));
            need(v.params.keys().all(|k| k.len() <= 16), format!("{at}.params: ArduPilot names have at most 16 letters"));
            let a = &v.airframe;
            need(
                a.mass_kg > 0.0 && a.arm_m > 0.0 && a.inertia.iter().all(|&x| x > 0.0) && a.battery_ah > 0.0,
                format!("{at}.airframe: mass, arm, inertia and battery size must be above 0"),
            );
            need((0.1..=0.8).contains(&a.hover_throttle), format!("{at}.airframe.hover_throttle: use 0.1 to 0.8"));
        }
        need(self.wind.gust_time_s > 0.0, "wind.gust_time_s: must be above 0".into());
        need(self.wind.speed_ms >= 0.0 && self.wind.gust_ms >= 0.0, "wind: speeds must be 0 or more".into());

        let net = &self.network;
        let chance = |x: f64| (0.0..=1.0).contains(&x);
        need(chance(net.simple.loss), "network.simple.loss: use 0 to 1".into());
        need(
            net.simple.delay_ms >= 0.0 && net.simple.jitter_ms >= 0.0 && net.simple.rate_kbps >= 0.0 && net.simple.range_m >= 0.0,
            "network.simple: values must be 0 or more".into(),
        );
        need((1.5..=6.0).contains(&net.loss_exponent), "network.loss_exponent: use 1.5 to 6".into());
        need(net.nakagami_m >= 0.5, "network.nakagami_m: must be 0.5 or more".into());
        need(net.olsr_hello_s > 0.0 && net.olsr_tc_s > 0.0, "network.olsr_hello_s and olsr_tc_s: must be above 0".into());
        need((2412.0..=2472.0).contains(&net.frequency_mhz), "network.frequency_mhz: use a 2.4 GHz channel, 2412 to 2472".into());
        need(
            ((net.frequency_mhz - 2412.0) / 5.0).fract().abs() < 1e-9,
            "network.frequency_mhz: channels are 5 MHz apart, starting at 2412".into(),
        );

        let sat = &self.satellite;
        need(chance(sat.loss), "satellite.loss: use 0 to 1".into());
        need(sat.rate_kbps > 0.0, "satellite.rate_kbps: must be above 0".into());
        need((0.0..90.0).contains(&sat.min_elevation_deg), "satellite.min_elevation_deg: use 0 to 90".into());
        need(
            chrono::DateTime::parse_from_rfc3339(&sat.start_utc).is_ok() || (sat.start_utc == "orbits" && sat.orbits.is_some()),
            "satellite.start_utc: write it like 2026-12-24T12:00:00Z, or \"orbits\" when `orbits` names a file".into(),
        );
        need(sat.schedule_s >= 1.0, "satellite.schedule_s: must be 1 or more".into());
        need(
            [sat.processing_ms, sat.jitter_ms, sat.down_kbps, sat.handover_ms, sat.spike_ms, sat.spike_after_ms, sat.spike_before_ms, sat.beam_change_s, sat.outage_every_s, sat.outage_s, sat.rain_mm_h]
                .iter()
                .all(|&x| x >= 0.0),
            "satellite: times, rates and rain must be 0 or more".into(),
        );
        need((1.0..=50.0).contains(&sat.frequency_ghz), "satellite.frequency_ghz: use 1 to 50".into());
        let g = &sat.congestion;
        need(chance(g.background_load), "satellite.congestion.background_load: use 0 to 1".into());
        need(g.capacity_kbps >= 0.0 && g.variation >= 0.0 && g.queue_kb > 0.0, "satellite.congestion: check capacity, variation and queue".into());
        let c = &sat.constellation;
        need(c.planes > 0 && c.satellites_per_plane > 0 && (200.0..=36_000.0).contains(&c.altitude_km), "satellite.constellation: check planes, satellites and altitude (200 to 36000 km)".into());

        let l = &self.link_policy;
        need(l.probe_every_s >= 0.05, "link_policy.probe_every_s: must be 0.05 or more".into());
        need(l.failover_after_s >= l.probe_every_s * 2.0, "link_policy.failover_after_s: must be at least two probe intervals".into());
        need((0.0..=1.0).contains(&l.failover_below), "link_policy.failover_below: use 0 to 1".into());
        need(l.return_after_s >= 0.0, "link_policy.return_after_s: must be 0 or more".into());
        need(
            self.satellite.enabled || !matches!(l.kind, PolicyKind::SatelliteOnly | PolicyKind::Both),
            "link_policy.kind: this policy needs satellite.enabled = true".into(),
        );
        for (i, e) in self.events.iter().enumerate() {
            need(e.at_s >= 0.0, format!("events.{i}.at_s: must be 0 or more"));
            need(e.node.is_none_or(|x| (x as usize) <= n), format!("events.{i}.node: there are only {n} drones"));
        }
        need((0.0..=1.0).contains(&net.ground_reflection), "network.ground_reflection: use 0 to 1".into());
        need(net.max_hops >= 1, "network.max_hops: must be 1 or more".into());
        need(net.speed_weight >= 0.0, "network.speed_weight: must be 0 or more".into());

        let m = &self.drone_messages;
        need((0.0..=50.0).contains(&m.position_hz), "drone_messages.position_hz: use 0 to 50".into());
        need(m.follow.is_empty() || m.position_hz >= 1.0, "drone_messages.position_hz: following needs at least 1".into());
        need(chance(m.position_loss), "drone_messages.position_loss: use 0 to 1".into());
        let is_drone = |x: u16| x >= 1 && x as usize <= n;
        let kinds: Vec<VehicleKind> = self.vehicles.iter().flat_map(|v| std::iter::repeat_n(v.kind, v.count)).collect();
        for (i, f) in m.follow.iter().enumerate() {
            let at = format!("drone_messages.follow.{i}");
            need(is_drone(f.drone) && is_drone(f.leader) && f.drone != f.leader, format!("{at}: give two different drones from 1 to {n}"));
            need(
                !is_drone(f.drone) || kinds[f.drone as usize - 1] == VehicleKind::ArduCopter,
                format!("{at}: drone {} must be an `arducopter`", f.drone),
            );
            need(m.follow.iter().filter(|g| g.drone == f.drone).count() == 1, format!("{at}: drone {} has two leaders", f.drone));
            need(!m.follow.iter().any(|g| g.drone == f.leader), format!("{at}: drone {} is itself following; follow its leader instead", f.leader));
            need(f.distance_m >= 2.0, format!("{at}.distance_m: must be 2 or more"));
        }
        for (i, d) in m.direct.iter().enumerate() {
            let at = format!("drone_messages.direct.{i}");
            need(is_drone(d.from) && is_drone(d.to) && d.from != d.to, format!("{at}: give two different drones from 1 to {n}"));
            need(d.every_s >= 0.01 && (16..=1400).contains(&d.bytes), format!("{at}: use every_s of 0.01 or more, and 16 to 1400 bytes"));
        }
        for (i, b) in self.world.boxes.iter().enumerate() {
            need(b.size[0] > 0.0 && b.size[1] > 0.0 && b.height_m > 0.0, format!("world.boxes.{i}: size and height must be above 0"));
        }
        need(self.world.update_m > 0.0 && self.world.wall_loss_db >= 0.0, "world: update_m must be above 0 and wall_loss_db 0 or more".into());
        need(self.world.tree_loss_db_per_m >= 0.0 && self.world.tree_loss_max_db >= 0.0, "world: tree losses must be 0 or more".into());
        need(self.world.keep_clear_m >= 0.0, "world.keep_clear_m: must be 0 or more".into());
        let (c, a) = (&self.collisions, &self.avoidance);
        need(c.drone_size_m > 0.0 && c.near_miss_m >= c.drone_size_m, "collisions: near_miss_m must be at least drone_size_m, and both above 0".into());
        need(a.distance_m > 0.0 && a.height_m > 0.0 && (1.0..=60.0).contains(&a.look_ahead_s), "avoidance: distances must be above 0 and look_ahead_s 1 to 60".into());
        need(a.method == Avoid::Off || m.position_hz >= 1.0, "drone_messages.position_hz: avoidance needs at least 1".into());
        for (i, j) in self.jammers.iter().enumerate() {
            need(j.shadowing_db >= 0.0 && j.shadowing_distance_m > 0.0, format!("jammers.{i}: shadowing must be 0 or more, over a distance above 0"));
            need(j.gps_power_dbm.is_none_or(|p| (-50.0..=70.0).contains(&p)), format!("jammers.{i}.gps_power_dbm: use -50 to 70"));
            need((-50.0..=70.0).contains(&j.power_dbm), format!("jammers.{i}.power_dbm: use -50 to 70"));
        }
        need(self.gps.back_below_dbm <= self.gps.lost_above_dbm && self.gps.back_after_s >= 0.0 && self.gps.reading_error_db > 0.0, "gps: back_below_dbm cannot be above lost_above_dbm, and the times and errors must be positive".into());
        let q = &self.search;
        if q.method != SearchMethod::Off {
            need(self.vehicles.iter().any(|v| v.searches()), "search: at least one group of drones must have no `route`".into());
            need((100.0..=3000.0).contains(&q.size_m) && (10.0..=100.0).contains(&q.grid_m), "search: size_m can be 100 to 3000 and grid_m 10 to 100".into());
            need(q.height_m >= 5.0 && q.height_step_m >= 0.0, "search: height_m must be 5 or more and height_step_m 0 or more".into());
            need((3.0..=30.0).contains(&q.gps_room_db), "search.gps_room_db: use 3 to 30".into());
            need(q.max_risk <= 1.0 && q.reading_error_db > 0.0 && q.model_error_db > 0.0, "search: check max_risk and the errors".into());
            need(self.avoidance.method == Avoid::Off, "avoidance.method: searching drones keep apart by height, so leave this off".into());
        }
        need(self.record.trajectory_hz > 0.0, "record.trajectory_hz: must be above 0".into());
        p
    }
}
