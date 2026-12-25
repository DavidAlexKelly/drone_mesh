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
    #[serde(default = "default_speed")]
    pub speed_ms: f64,
    #[serde(default = "default_finish")]
    pub finish: Finish,
    /// What ArduPilot does after 5 seconds without a ground station heartbeat.
    #[serde(default = "default_failsafe")]
    pub gcs_failsafe: GcsFailsafe,
    /// Extra ArduPilot parameters.
    #[serde(default)]
    pub params: BTreeMap<String, f64>,
    #[serde(default)]
    pub airframe: Airframe,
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
    Olsr,
    /// No relaying: every packet must arrive in one hop.
    Direct,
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
    simple: SimpleNet = SimpleNet::default(),
    routing: Routing = Routing::Olsr,
    /// Seconds between OLSR neighbour messages. Shorter reacts faster but uses more airtime.
    olsr_hello_s: f64 = 1.0,
    olsr_tc_s: f64 = 2.0,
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
    }
);

settings!(SatelliteCfg {
    enabled: bool = false,
    /// A file of two-line orbit data, used instead of `constellation`.
    #[serde(skip_serializing_if = "Option::is_none")]
    orbits: Option<String> = None,
    constellation: Constellation = Constellation::default(),
    /// Real-world date and time when the network starts (UTC).
    start_utc: String = "2026-12-24T12:00:00Z".into(),
    min_elevation_deg: f64 = 25.0,
    /// Latitude and longitude of the satellite operator's ground gateway.
    gateway: [f64; 2] = [-33.9, 150.9],
    /// Fixed delay from gateway to our ground station, plus equipment time.
    processing_ms: f64 = 15.0,
    /// Data rate per drone in each direction.
    rate_kbps: f64 = 1000.0,
    loss: f64 = 0.001,
    /// Service gap when changing satellite.
    handover_ms: f64 = 50.0,
});

settings!(
    /// An evenly spread set of circular orbits (a Walker delta pattern).
    Constellation {
        altitude_km: f64 = 550.0,
        inclination_deg: f64 = 53.0,
        planes: u32 = 72,
        satellites_per_plane: u32 = 22,
        phasing: u32 = 17,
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

settings!(RecordCfg {
    /// Position samples per second for each drone.
    trajectory_hz: f64 = 10.0,
    packets: bool = true,
    /// Keep ArduPilot's own flight logs and console output.
    autopilot_logs: bool = false,
});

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
                v.route.is_empty() != v.mission.is_none(),
                format!("{at}: give either `route` or `mission`, not both or neither"),
            );
            need(
                v.route.iter().all(|w| (3..=4).contains(&w.len()) && w[2] > 0.0),
                format!("{at}.route: each waypoint is [north, east, height] or [north, east, height, wait], with height above 0"),
            );
            need(v.kind != VehicleKind::Path || v.mission.is_none(), format!("{at}.mission: `path` vehicles only follow `route`"));
            need(v.speed_ms > 0.0 && v.speed_ms <= 20.0, format!("{at}.speed_ms: use 0 to 20"));
            if let Formation::List { positions } = &v.formation {
                need(positions.len() >= v.count, format!("{at}.formation.positions: {} given for {} drones", positions.len(), v.count));
            }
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
        need(chrono::DateTime::parse_from_rfc3339(&sat.start_utc).is_ok(), "satellite.start_utc: write it like 2026-12-24T12:00:00Z".into());
        let c = &sat.constellation;
        need(c.planes > 0 && c.satellites_per_plane > 0 && (200.0..=36_000.0).contains(&c.altitude_km), "satellite.constellation: check planes, satellites and altitude (200 to 36000 km)".into());

        let l = &self.link_policy;
        need(l.probe_every_s >= 0.05, "link_policy.probe_every_s: must be 0.05 or more".into());
        need(l.failover_after_s >= l.probe_every_s * 2.0, "link_policy.failover_after_s: must be at least two probe intervals".into());
        need(l.return_after_s >= 0.0, "link_policy.return_after_s: must be 0 or more".into());
        need(
            self.satellite.enabled || !matches!(l.kind, PolicyKind::SatelliteOnly | PolicyKind::Both),
            "link_policy.kind: this policy needs satellite.enabled = true".into(),
        );
        for (i, e) in self.events.iter().enumerate() {
            need(e.at_s >= 0.0, format!("events.{i}.at_s: must be 0 or more"));
            need(e.node.is_none_or(|x| (x as usize) <= n), format!("events.{i}.node: there are only {n} drones"));
        }
        need(self.record.trajectory_hz > 0.0, "record.trajectory_hz: must be above 0".into());
        p
    }
}
