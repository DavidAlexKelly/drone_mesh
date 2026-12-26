//! The coordinator: owns the clock and moves everything forward together.
mod avoid;
mod belief;
mod ground;
mod jam;
mod links;
mod mission;
mod obstruction;
mod plan;
mod search;
pub use plan::route_problems;

use anyhow::{bail, Context, Result};
use avoid::{Agree, Encounters, Intent, Separation};
use dm_config::{Avoid, Action, Direct, Follow, Loaded, OnCrash, Paths, SearchMethod, VehicleKind};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::{
    from_secs, mavlink as mav, secs, Delivery, Network, NodeId, NodeState, PacketMeta, Reason, Route, Satellite, Step, Time, Traffic, Vehicle,
    World, EVERYONE, GROUND, SECOND,
};
use dm_record::{Following, LinkSummary, Outcome, PacketRow, PositionSharing, Recorder, RoundTrips};
use dm_vehicle::{ArduCopter, Launch, PathStart, PathVehicle, Wind};
use ground::{GroundStation, Member, Note};
use links::Links;
use obstruction::Obstructions;
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::io::Write as _;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Largest group of MAVLink frames put in one packet.
const MAX_PACKET: usize = 1000;
/// Packets not seen after this long are counted as lost. Satellite queues can be long.
const GIVE_UP_MESH: Time = 10 * SECOND;
const GIVE_UP_SATELLITE: Time = 120 * SECOND;
/// A reported loss is believed after this long, in case only the receipt went missing.
const CONFIRM: Time = 3 * SECOND;
const PROBE_BYTES: usize = 16;

pub struct Options {
    /// First ArduPilot instance number. Runs at the same time need separate ranges.
    pub instance_base: u16,
    pub quiet: bool,
    /// Where to send pictures of the run, if someone is watching.
    pub board: Option<Arc<dm_view::Board>>,
}

#[derive(Debug, Default, Serialize)]
pub struct DroneSummary {
    pub id: NodeId,
    pub reached_last_waypoint: bool,
    pub landed: bool,
    pub farthest_m: f64,
    pub finished_at_s: Option<f64>,
    pub battery_used_ah: f64,
    pub crashed: bool,
}

/// Packets that passed through the same node twice.
#[derive(Debug, Default, Serialize)]
pub struct Loops {
    pub packets: u64,
    /// Longest time that packets between one pair kept looping.
    pub longest_s: f64,
}

#[derive(Debug, Default, Serialize)]
pub struct WallTime {
    pub total_s: f64,
    pub preparation_s: f64,
    pub flight_s: f64,
    /// Simulated seconds per real second, once the network is running.
    pub times_real_time: f64,
    pub vehicles_s: f64,
    pub network_s: f64,
    pub satellite_s: f64,
    pub world_s: f64,
    pub other_s: f64,
}

#[derive(Debug, Default, Serialize)]
pub struct Summary {
    pub scenario: String,
    pub seed: u64,
    /// Ground station, in metres north and east of the site.
    pub ground_position: [f64; 2],
    pub simulated_s: f64,
    pub ended_because: String,
    pub drones_completed: usize,
    pub drones: Vec<DroneSummary>,
    pub links: BTreeMap<String, LinkSummary>,
    pub round_trips: RoundTrips,
    pub loops: Loops,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub position_sharing: Option<PositionSharing>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub following: Vec<Following>,
    pub separation: Separation,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub search: Option<search::Summary>,
    pub switches_to_satellite: usize,
    pub switches_to_mesh: usize,
    pub wall_time: WallTime,
}

struct InFlight {
    meta: PacketMeta,
    link: &'static str,
    kind: Kind,
    /// Where and why it seems to have been lost, and when that was reported.
    lost: Option<(Reason, NodeId, Time)>,
    /// Who heard a broadcast.
    heard: Vec<NodeId>,
    /// The same for both copies when a packet is sent by both routes.
    message: u64,
    payload: Vec<u8>,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Mavlink,
    Probe,
    Position,
    Direct,
    Map,
}

impl Kind {
    fn as_str(self) -> &'static str {
        match self {
            Kind::Mavlink => "mavlink",
            Kind::Probe => "probe",
            Kind::Position => "position",
            Kind::Direct => "direct",
            Kind::Map => "map",
        }
    }
}

/// Pictures for someone watching.
struct Show {
    board: Arc<dm_view::Board>,
    file: std::io::BufWriter<std::fs::File>,
    artist: dm_view::Artist,
    next: Time,
    next_sky: Time,
    next_map: Time,
}

/// Follows each pair's looping packets.
#[derive(Default)]
struct LoopWatch {
    now: HashMap<(NodeId, NodeId), (Time, Time)>,
    sum: Loops,
}

impl LoopWatch {
    fn seen(&mut self, p: &PacketMeta, at: Time) {
        self.sum.packets += 1;
        let e = self.now.entry((p.src, p.dst)).or_insert((at, at));
        // Quiet for over a second means the earlier loop had ended.
        *e = if at > e.1 + SECOND { (at, at) } else { (e.0.min(at), e.1.max(at)) };
        self.sum.longest_s = self.sum.longest_s.max((secs(e.1 - e.0) * 1000.0).round() / 1000.0);
    }
}

fn repeats(src: NodeId, relays: &[NodeId]) -> bool {
    relays.iter().enumerate().any(|(i, r)| *r == src || relays[..i].contains(r))
}

/// What the simulator itself sees each drone do, whatever the radio delivers.
#[derive(Default)]
struct Progress {
    was_armed: bool,
    summary: DroneSummary,
}

pub fn run(l: &Loaded, paths: &Paths, out: &Path, o: &Options) -> Result<Summary> {
    let whole = Instant::now();
    let s = &l.scenario;
    let agree = s.avoidance.method == Avoid::Agree;
    let share_every = if s.drone_messages.position_hz > 0.0 { from_secs(1.0 / s.drone_messages.position_hz) } else { 0 };
    let mut rec = Recorder::new(out, s.record.packets, share_every > 0, !s.drone_messages.follow.is_empty())?;
    std::fs::write(out.join("settings.toml"), l.to_toml()?)?;

    let site = Geo { lat_deg: s.site.latitude, lon_deg: s.site.longitude, alt_m: s.site.altitude_m };
    let map = dm_world::build(l)?;
    let has_world = map.is_some();
    if let Some(m) = map.as_ref().filter(|m| !o.quiet && m.building_count() > 0) {
        eprintln!("World: {} building(s)", m.building_count());
    }
    let drawing = map.as_ref().map(|m| m.drawing_json()).unwrap_or_default();
    if map.is_some() {
        std::fs::write(out.join("map.json"), &drawing)?;
    }
    if let Some(m) = &map {
        for text in route_problems(l, m) {
            eprintln!("Warning: {text}");
            rec.event(0.0, 0, "warning", &text)?;
        }
    }
    let plans = plan::plans(l, map.as_ref());
    // On a roof, if that is where the ground station would be.
    let gp = s.ground.position;
    let ground_level = map.as_ref().map_or(0.0, |m| m.top(gp[0], gp[1]));
    let map = map.map(Arc::new);
    let world: Arc<dyn World> = match map.clone() {
        Some(m) => m,
        None => Arc::new(dm_world::Empty),
    };
    let (mut vehicles, members) = launch(l, paths, out, o, site, &*world, &plans)?;
    let last_waypoint: Vec<u16> = members.iter().map(|m| m.mission.as_ref().map_or(0, |x| x.last_waypoint)).collect();
    let mut ground = GroundStation::new(&s.ground, s.drone_messages.position_hz, members)?;
    let mut wind = Wind::new(&s.wind, s.seed);
    rec.keep_marks(o.board.is_some());

    let step_us = 1_000_000 / s.time.physics_hz;
    let step = step_us as Time * 1000;
    let steps = (s.time.network_window_ms * s.time.physics_hz as f64 / 1000.0).round() as u32;
    let window = step * steps as Time;

    prepare(&mut vehicles, &mut ground, &mut wind, &*world, &mut rec, step_us, steps, o)?;
    vehicles.iter_mut().for_each(|v| v.clock_starts());
    let preparation_s = whole.elapsed().as_secs_f64();
    let flight = Instant::now();

    let mut net: Box<dyn Network> = dm_network::build(&s.network, paths, vehicles.len(), s.seed)?;
    let mut sat = if s.satellite.enabled { Some(dm_satellite::OrbitLinks::new(l, world.clone())?) } else { None };
    if let Some(days) = sat.as_ref().map(|s| s.sky().data_age_days()).filter(|d| *d > 3.0) {
        let text = format!("orbit data is {days:.0} days from the scenario's date, so satellite positions may be wrong");
        eprintln!("Warning: {text}. Fetch new data, or set satellite.start_utc = \"orbits\".");
        rec.event(0.0, 0, "warning", &text)?;
    }
    let pairs: Vec<(NodeId, NodeId)> = s.drone_messages.direct.iter().map(|d| (d.from, d.to)).collect();
    let mut links = Links::new(&s.link_policy, vehicles.len(), &pairs, sat.is_some());
    let mut obstructions = Obstructions::new(vehicles.len() + 1, s.world.update_m, s.network.frequency_mhz * 1e6);

    let (gn, ge) = (s.ground.position[0], s.ground.position[1]);
    let mut nodes: Vec<NodeState> = (0..=vehicles.len() as NodeId)
        .map(|id| NodeState {
            id,
            pos: v3(gn, ge, -ground_level - s.ground.antenna_height_m),
            vel: Vec3::ZERO,
            antenna: v3(0.0, 0.0, -1.0),
            radio_on: true,
            satellite_on: true,
            jam_dbm: dm_core::NO_JAMMING,
        })
        .collect();

    let jammers = jam::Jammers::new(l, map.as_deref());
    let mut exposure = jam::Exposure::new(nodes.len());
    let mut meter = jam::Meter::new(s.seed, nodes.len(), s.search.reading_error_db, s.search.reading_bias_db);
    let mut receivers = jam::Receivers::new(s.gps.clone(), nodes.len());
    let mut next_reading = 0;
    let speeds: Vec<(bool, f64, f64)> = s.vehicles.iter().flat_map(|g| std::iter::repeat_n((g.searches(), g.speed_ms, g.gcs_failsafe_s), g.count)).collect();
    let mut team = (s.search.method != SearchMethod::Off).then(|| {
        let who: Vec<(NodeId, Vec3, f64, f64)> = speeds.iter().zip(&plans).enumerate().filter(|(_, (v, _))| v.0).map(|(i, (v, p))| (i as NodeId + 1, p.start, v.1, v.2)).collect();
        search::Team::new(l, site, map.clone(), nodes[0].pos, &who, s.search.heed_gps && s.search.method != SearchMethod::Sweep && jammers.any_gps())
    });
    let mut search_events = vec![];
    for j in &jammers.list {
        rec.event(0.0, 0, "jammer", &format!("{:.0} dBm at {:.0} m north, {:.0} m east, height {:.0} m{}", j.power_dbm, j.pos.x, j.pos.y, -j.pos.z, j.gps_dbm.map_or(String::new(), |p| format!(", GPS {p:.0} dBm"))))?;
    }

    let mut show = match &o.board {
        Some(b) => {
            let g = nodes[0].pos;
            let about = serde_json::json!({
                "name": s.name, "seed": s.seed, "drones": vehicles.len(), "ground": [g.x, g.y, -g.z], "satellites": sat.is_some(),
                "jammers": jammers.list.iter().map(|j| [j.pos.x, j.pos.y, -j.pos.z, j.power_dbm, j.gps_dbm.unwrap_or(-200.0)]).collect::<Vec<_>>(), "search": team.is_some(),
            })
            .to_string();
            let mut file = std::io::BufWriter::new(std::fs::File::create(out.join("view.jsonl"))?);
            writeln!(file, "{about}")?;
            b.start(about, drawing);
            Some(Show { board: b.clone(), file, artist: Default::default(), next: 0, next_sky: 0, next_map: 0 })
        }
        None => None,
    };
    let mut events = s.events.clone();
    events.sort_by(|a, b| b.at_s.total_cmp(&a.at_s)); // soonest last, ready to pop
    let mut progress: Vec<Progress> =
        vehicles.iter().map(|v| Progress { summary: DroneSummary { id: v.id(), ..Default::default() }, ..Default::default() }).collect();
    let mut flying: HashMap<u64, InFlight> = HashMap::new();
    let mut doubles: HashSet<u64> = HashSet::new();
    let (mut next_id, mut next_message) = (1u64, 1u64);
    let mut queue: Vec<(Time, NodeId, NodeId, Vec<u8>)> = vec![];
    let (mut frames, mut to_drones, mut notes) = (vec![], vec![], vec![]);
    let (mut mesh_send, mut sat_send): (Vec<PacketMeta>, Vec<PacketMeta>) = (vec![], vec![]);
    let (mut to_satellite, mut to_mesh) = (0, 0);
    let (mut in_vehicles, mut in_net, mut in_sat, mut in_world) = (Duration::ZERO, Duration::ZERO, Duration::ZERO, Duration::ZERO);
    let n = vehicles.len();
    let mut loops = LoopWatch::default();
    let mut deaf = dm_core::rng::Rng::new(s.seed, 300);
    let mut encounters = Encounters::new(&s.collisions);
    let mut avoided = 0;
    let mut modes: Vec<u32> = vec![0; n];
    // Drones that follow a leader, or have no autopilot, cannot give way.
    let is_follower = |id: NodeId| s.drone_messages.follow.iter().any(|f| f.drone == id);
    let leader_of = |id: NodeId| s.drone_messages.follow.iter().find(|f| f.drone == id).map_or(id, |f| f.leader);
    let mut brains: Vec<Agree> = if agree {
        let speeds = s.vehicles.iter().flat_map(|g| std::iter::repeat_n((g.speed_ms, g.finish), g.count));
        speeds
            .zip(&plans)
            .zip(&vehicles)
            .map(|(((speed, finish), p), v)| {
                let mut way: Vec<Vec3> = p.route.iter().map(|r| r.0).collect();
                if finish == dm_config::Finish::Rtl {
                    // Home is reached at height; landing is left to ArduPilot.
                    let z = way.last().map_or(p.start.z, |l| l.z).min(p.start.z - 15.0);
                    way.push(v3(p.start.x, p.start.y, z));
                }
                Agree::new(v.id(), &s.avoidance, site, is_follower(v.id()) || !v.wants_mission(), speed, way)
            })
            .collect()
    } else {
        vec![]
    };
    // Drone messages: each drone's latest own position, when it next shares it, and when each
    // drone last heard each other drone.
    let mut own: Vec<Option<Vec<u8>>> = vec![None; n];
    let mut next_share: Vec<Time> = (0..n as u64).map(|i| share_every * i / n as u64).collect();
    let mut heard_at: Vec<Vec<Option<Time>>> = vec![vec![None; n]; n];
    let mut last_position: Vec<Time> = vec![0; n];
    let telemetry_gap = from_secs(1.0 / s.ground.telemetry_hz as f64);
    let mut next_direct: Vec<Time> = s.drone_messages.direct.iter().map(|d| from_secs(d.start_s)).collect();
    let mut next_age = SECOND;
    let sample = from_secs(1.0 / s.record.trajectory_hz);
    let (mut next_sample, mut next_cleanup, mut last_report) = (0, SECOND, Instant::now());
    let end = from_secs(s.duration_s);
    let mut now: Time = 0;

    let ended_because = loop {
        while events.last().is_some_and(|e| from_secs(e.at_s) <= now) {
            let e = events.pop().unwrap();
            for n in nodes.iter_mut().filter(|n| e.node.is_none_or(|x| x == n.id)) {
                match e.action {
                    Action::RadioOff => n.radio_on = false,
                    Action::RadioOn => n.radio_on = true,
                    Action::SatelliteOff => n.satellite_on = false,
                    Action::SatelliteOn => n.satellite_on = true,
                }
            }
            rec.event(secs(now), e.node.unwrap_or(0), "scheduled", &format!("{:?} on {}", e.action, e.node.map_or("all nodes".into(), |n| format!("node {n}"))))?;
        }

        // 1. Fly every drone to the end of this window.
        let clock = Instant::now();
        for k in 1..=steps {
            let w = wind.step(step_us as f64 * 1e-6);
            for v in &mut vehicles {
                let p = v.state().pos;
                v.begin_step(step_us, w, world.ground(p.x, p.y))?;
            }
            for v in &mut vehicles {
                v.end_step()?;
                v.take_outgoing(&mut frames);
                queue.extend(frames.drain(..).map(|f| (now + step * k as Time, v.id(), GROUND, f)));
            }
        }
        in_vehicles += clock.elapsed();
        now += window;

        // 2. Note what the drones did.
        for (_, from, _, f) in &queue {
            let i = *from as usize - 1;
            if agree {
                brains[i].own(f);
            }
            if let Some(t) = &mut team {
                t.own(*from, f);
            }
            match mav::parse(f).filter(|m| m.valid) {
                Some(m) if m.id == mav::MISSION_ITEM_REACHED => {
                    let p = &mut progress[i].summary;
                    p.reached_last_waypoint |= m.u16(0) == last_waypoint[i];
                    rec.event(secs(now), *from, "waypoint_reached", &m.u16(0).to_string())?;
                }
                Some(m) if m.id == mav::STATUSTEXT => rec.event(secs(now), *from, "autopilot", &m.text(1))?,
                _ => {}
            }
        }
        for (i, v) in vehicles.iter().enumerate() {
            let st = v.state();
            let n = &mut nodes[i + 1];
            (n.pos, n.vel, n.antenna) = (st.pos, st.vel, st.attitude.rotate(v3(0.0, 0.0, -1.0)));
            let p = &mut progress[i];
            let away = st.pos - nodes[0].pos;
            p.summary.farthest_m = p.summary.farthest_m.max(away.x.hypot(away.y));
            if st.mode != modes[i] {
                if st.mode == mav::MODE_AVOID {
                    avoided += 1;
                    rec.event(secs(now), v.id(), "avoiding", "ArduPilot's own avoidance")?;
                }
                modes[i] = st.mode;
            }
            if st.armed != p.was_armed {
                p.was_armed = st.armed;
                rec.event(secs(now), v.id(), if st.armed { "armed" } else { "disarmed" }, "")?;
                if !st.armed {
                    p.summary.landed = -st.pos.z - world.ground(st.pos.x, st.pos.y) < 1.0 && !p.summary.crashed;
                    p.summary.finished_at_s = Some(secs(now));
                    // A path vehicle has no mission messages; landing means it did the route.
                    let followed = s.drone_messages.follow.iter().any(|f| f.drone == v.id()) && p.summary.landed;
                    p.summary.reached_last_waypoint |= (!v.wants_mission() && !p.summary.crashed) || followed;
                }
            }
        }
        for (i, n) in nodes.iter_mut().enumerate().filter(|_| !jammers.list.is_empty()) {
            if exposure.due(i, now, n.pos) {
                n.jam_dbm = jammers.at(secs(now), &*world, n.pos, n.antenna);
                if i > 0 && jammers.any_gps() && receivers.update(i, now, jammers.gps_at(secs(now), &*world, n.pos)) {
                    let works = receivers.list[i].2;
                    vehicles[i - 1].gps(works)?;
                    rec.event(secs(now), n.id, if works { "gps_back" } else { "gps_lost" }, &format!("jamming {:.0} dBm", receivers.list[i].0))?;
                }
            }
        }
        if let Some(t) = team.as_mut().filter(|_| now >= next_reading) {
            next_reading = now + SECOND / 2;
            for (n, _) in nodes[1..].iter().zip(&progress).filter(|x| x.1.was_armed && !x.1.summary.crashed) {
                let mesh = meter.read(n.id as usize, n.jam_dbm);
                let (jam, _, fix) = receivers.list[n.id as usize];
                let gps = if jammers.any_gps() { meter.read_gps(jam, s.gps.reading_error_db) } else { jam::GPS_NOISE };
                t.measured(now, n.id, mesh, gps, fix);
            }
        }
        let mut hit = false;
        for v in vehicles.iter_mut().filter(|_| has_world) {
            let p = &mut progress[v.id() as usize - 1];
            if !p.summary.crashed && world.inside_building(v.state().pos) {
                p.summary.crashed = true;
                p.summary.finished_at_s.get_or_insert(secs(now));
                v.crash(false);
                rec.event(secs(now), v.id(), "crashed", "hit a building")?;
                hit = true;
            }
        }
        if hit && s.world.on_crash == OnCrash::EndRun {
            break "a drone hit a building";
        }
        let flying_at: Vec<Option<Vec3>> = vehicles
            .iter()
            .zip(&progress)
            .map(|(v, p)| {
                let st = v.state();
                (p.was_armed && !p.summary.crashed && -st.pos.z - world.ground(st.pos.x, st.pos.y) > 1.0).then_some(st.pos)
            })
            .collect();
        let known = encounters.done.len();
        let hits = encounters.update(now, &flying_at);
        for e in encounters.done[known..].iter().filter(|e| !e.collided) {
            rec.event(secs(now), e.a, "near_miss", &format!("came within {:.1} m of drone {}", e.closest_m, e.b))?;
        }
        for &(a, b) in &hits {
            for (me, other) in [(a, b), (b, a)] {
                let p = &mut progress[me];
                if !p.summary.crashed {
                    p.summary.crashed = true;
                    p.summary.finished_at_s.get_or_insert(secs(now));
                    vehicles[me].crash(true);
                }
                rec.event(secs(now), me as NodeId + 1, "crashed", &format!("hit drone {}", other + 1))?;
            }
        }
        if !hits.is_empty() && s.world.on_crash == OnCrash::EndRun {
            break "two drones collided";
        }
        if now >= next_sample {
            next_sample += sample;
            for v in &vehicles {
                rec.trajectory(now, v.id(), &v.state())?;
            }
            for f in s.drone_messages.follow.iter() {
                let (me, lead) = (vehicles[f.drone as usize - 1].state(), vehicles[f.leader as usize - 1].state());
                if me.mode == mav::MODE_FOLLOW && me.armed {
                    let (sin, cos) = f.bearing_deg.to_radians().sin_cos();
                    let want = lead.pos + v3(f.distance_m * cos, f.distance_m * sin, -f.above_m);
                    let age = heard_at[f.drone as usize - 1][f.leader as usize - 1].map_or(secs(now), |t| secs(now - t));
                    rec.following(now, f.drone, f.leader, (me.pos - want).norm(), age)?;
                }
            }
        }

        if share_every > 0 {
            // A drone's position goes to its neighbours, and to the ground at the usual rate.
            let mut kept = vec![];
            for q in queue.drain(..) {
                let i = q.1 as usize - 1;
                if mav::parse(&q.3).is_some_and(|m| m.id == mav::GLOBAL_POSITION_INT) {
                    own[i] = Some(q.3.clone());
                    // A tenth less, so that slightly early messages are not skipped.
                    if q.0 < last_position[i] + telemetry_gap * 9 / 10 {
                        continue;
                    }
                    last_position[i] = q.0;
                }
                kept.push(q);
            }
            queue = kept;
            if now >= next_age {
                next_age += SECOND;
                for (i, from) in heard_at.iter().enumerate() {
                    let ages: Vec<f64> = from.iter().flatten().map(|t| secs(now - *t)).filter(|a| *a <= 10.0).collect();
                    rec.neighbours(now, i as NodeId + 1, &ages, 2.0)?;
                }
            }
        }

        // 3. Ground station traffic, then the route for each packet.
        ground.tick(now, &mut to_drones);
        ground.read_qgroundcontrol(&mut to_drones)?;
        queue.extend(to_drones.drain(..).map(|(id, f)| (now, GROUND, id, f)));
        for c in links.choose(now, |d| sat.as_ref().is_some_and(|s| d == GROUND || s.view(d).is_some())) {
            to_satellite += (c.now == Route::Satellite) as usize;
            to_mesh += (c.now == Route::Mesh) as usize;
            let mut why = format!("{} to {}: {} -> {}, mesh last heard {:.2} s ago", c.at, c.to, c.from.as_str(), c.now.as_str(), c.quiet_s);
            if let (Route::Satellite, Some(v)) = (c.now, sat.as_ref().and_then(|s| s.view(c.at.max(c.to)))) {
                why += &format!(", satellite {} at {:.0} deg, {:.1} ms", v.name, v.elevation_deg, v.delay_ms);
            }
            rec.event(secs(now), c.at, "route_change", &why)?;
        }
        let mut outgoing: Vec<(Time, NodeId, NodeId, Vec<u8>, Kind)> =
            pack(&mut queue).into_iter().map(|(t, a, b, p)| (t, a, b, p, Kind::Mavlink)).collect();
        for (i, d) in s.drone_messages.direct.iter().enumerate() {
            if now >= next_direct[i] {
                next_direct[i] += from_secs(d.every_s);
                outgoing.push((now, d.from, d.to, direct_payload(d), Kind::Direct));
            }
        }
        for i in 0..n {
            if share_every > 0 && now >= next_share[i] {
                next_share[i] += share_every;
                if let Some(mut f) = own[i].take() {
                    if agree {
                        brains[i].intent().add_to(&mut f);
                    }
                    let meta = PacketMeta { id: next_id, src: i as NodeId + 1, dst: EVERYONE, bytes: f.len() as u16, sent: now };
                    next_id += 1;
                    mesh_send.push(meta);
                    flying.insert(meta.id, InFlight { meta, link: "mesh", kind: Kind::Position, lost: None, heard: vec![], message: 0, payload: f });
                }
            }
        }
        if let Some(t) = &mut team {
            for (src, payload) in t.talk(now, |d| progress[d as usize - 1].was_armed && !progress[d as usize - 1].summary.crashed) {
                let meta = PacketMeta { id: next_id, src, dst: EVERYONE, bytes: payload.len() as u16, sent: now };
                next_id += 1;
                mesh_send.push(meta);
                flying.insert(meta.id, InFlight { meta, link: "mesh", kind: Kind::Map, lost: None, heard: vec![], message: 0, payload });
            }
        }
        for (sent, src, dst, payload, kind) in outgoing {
            let route = links.route(src, dst);
            let message = next_message;
            next_message += 1;
            for (use_it, link, list) in [
                (route != Route::Satellite, "mesh", &mut mesh_send),
                (route != Route::Mesh && sat.is_some(), "satellite", &mut sat_send),
            ] {
                if use_it {
                    let meta = PacketMeta { id: next_id, src, dst, bytes: payload.len() as u16, sent };
                    next_id += 1;
                    list.push(meta);
                    flying.insert(meta.id, InFlight { meta, link, kind, lost: None, heard: vec![], message, payload: payload.clone() });
                }
            }
        }
        links.probes(now, |src, dst, share| {
            let meta = PacketMeta { id: next_id, src, dst, bytes: PROBE_BYTES as u16, sent: now };
            next_id += 1;
            mesh_send.push(meta);
            flying.insert(meta.id, InFlight { meta, link: "mesh", kind: Kind::Probe, lost: None, heard: vec![], message: 0, payload: vec![(share * 255.0) as u8] });
        });

        // 4. See what is in the way, then run both networks to the same time.
        let blocked = if has_world {
            let clock = Instant::now();
            let b = obstructions.update(&*world, &nodes);
            in_world += clock.elapsed();
            b
        } else {
            vec![]
        };
        let clock = Instant::now();
        let Traffic { delivered: mut arrived, mut lost } = net.advance(&Step { until: now, nodes: &nodes, send: &mesh_send, blocked: &blocked })?;
        in_net += clock.elapsed();
        mesh_send.clear();
        if let Some(sat) = &mut sat {
            let clock = Instant::now();
            let t = sat.advance(&Step { until: now, nodes: &nodes, send: &sat_send, blocked: &[] })?;
            arrived.extend(t.delivered);
            lost.extend(t.lost);
            sat_send.clear();
            for (t, id, name) in sat.take_changes() {
                rec.event(secs(t), id, "satellite", &name)?;
            }
            in_sat += clock.elapsed();
        }
        arrived.sort_by_key(|d| (d.at, d.id, d.to));

        // 5. Hand over what arrived. The drones act on it from the next step.
        for l in lost {
            if let Some(p) = flying.get_mut(&l.id) {
                p.lost = Some((l.reason, l.node, now));
                if let Some(v) = show.as_mut().filter(|_| p.link == "mesh" && p.meta.dst != EVERYONE) {
                    v.artist.lost(l.node, p.meta.dst);
                }
                if l.reason == Reason::Looped {
                    loops.seen(&p.meta, now);
                }
            }
        }
        for Delivery { id, at, to, relays } in arrived {
            let Some(p) = flying.get_mut(&id) else { continue };
            if p.link == "mesh" {
                let share = p.payload.first().filter(|_| p.kind == Kind::Probe).map(|b| *b as f64 / 255.0);
                links.heard(to, p.meta.src, at, share);
            }
            if p.meta.dst == EVERYONE {
                p.heard.push(to);
                if let Some(t) = team.as_mut().filter(|_| p.kind == Kind::Map) {
                    t.hear(at, to, p.meta.src, &p.payload);
                    if let Some(v) = &mut show {
                        v.artist.heard(p.meta.src, to);
                    }
                    continue;
                }
                if to != GROUND && !(s.drone_messages.position_loss > 0.0 && deaf.uniform() < s.drone_messages.position_loss) {
                    heard_at[to as usize - 1][p.meta.src as usize - 1] = Some(at);
                    let (frame, intent) = Intent::split(&p.payload);
                    // ArduPilot uses the position of the drone it follows, and with its own
                    // avoidance those of all others. Members of one formation are not a threat.
                    let leads = s.drone_messages.follow.iter().any(|f| f.drone == to && f.leader == p.meta.src);
                    let together = leader_of(to) == leader_of(p.meta.src);
                    if leads || (s.avoidance.method == Avoid::Ardupilot && !together) {
                        vehicles[to as usize - 1].deliver(frame)?;
                    }
                    if agree && !together {
                        brains[to as usize - 1].hear(at, p.meta.src, frame, intent);
                    }
                }
                continue;
            }
            let p = flying.remove(&id).unwrap();
            if repeats(p.meta.src, &relays) {
                loops.seen(&p.meta, at);
            }
            if let Some(v) = &mut show {
                v.artist.delivered(p.link, p.meta.src, &relays, p.meta.dst, secs(at - p.meta.sent) * 1000.0);
            }
            rec.packet(row(&p), Outcome::Delivered { at, relays: &relays })?;
            if p.kind != Kind::Mavlink || (links.route(p.meta.src, p.meta.dst) == Route::Both && !doubles.insert(p.message)) {
                continue;
            }
            if p.meta.dst == GROUND {
                let mut split = mav::Splitter::default();
                split.push(&p.payload, &mut frames);
                for f in frames.drain(..) {
                    ground.hear(at, p.meta.src, &f, &mut to_drones, &mut notes);
                }
            } else {
                if let Some(t) = team.as_mut().filter(|_| p.meta.src == GROUND) {
                    t.heard_ground(at, p.meta.dst);
                }
                vehicles[p.meta.dst as usize - 1].deliver(&p.payload)?;
            }
        }
        for (b, v) in brains.iter_mut().zip(vehicles.iter_mut()) {
            let before = b.avoided;
            b.tick(now, &mut frames);
            for f in frames.drain(..) {
                v.deliver(&f)?;
            }
            if b.avoided > before {
                rec.event(secs(now), v.id(), "avoiding", &format!("changing height to {:.0} m", b.intent().height.unwrap_or(0.0)))?;
            }
        }
        if let Some(t) = &mut team {
            let mut failed = Ok(());
            t.tick(now, |id, f| if let Err(e) = vehicles[id as usize - 1].deliver(&f) { failed = Err(e) }, &mut search_events);
            failed?;
            for search::Event(id, what, text) in search_events.drain(..) {
                rec.event(secs(now), id, what, &text)?;
            }
        }
        for n in notes.drain(..) {
            match n {
                Note::Event(id, what, detail) => rec.event(secs(now), id, what, &detail)?,
                Note::RoundTrip(id, ms) => rec.round_trip(now, id, ms)?,
            }
        }
        if now >= next_cleanup {
            next_cleanup += SECOND;
            let over = |p: &InFlight| {
                let limit = if p.link == "mesh" { GIVE_UP_MESH } else { GIVE_UP_SATELLITE };
                let broadcast = p.meta.dst == EVERYONE && p.meta.sent + SECOND < now;
                broadcast || p.meta.sent + limit < now || p.lost.is_some_and(|l| l.2 + CONFIRM < now)
            };
            let mut old: Vec<u64> = flying.iter().filter(|(_, p)| over(p)).map(|(id, _)| *id).collect();
            old.sort_unstable();
            for id in old {
                let p = flying.remove(&id).unwrap();
                rec.packet(row(&p), ending(&p))?;
            }
            if doubles.len() > 200_000 {
                let keep = next_message - 100_000;
                doubles.retain(|m| *m >= keep);
            }
            rec.flush()?;
        }

        if let Some(v) = &mut show {
            for (t, n, kind, text) in rec.take_marks().into_iter().filter(|m| dm_view::worth_marking(&m.2, &m.3)) {
                v.artist.note(t, n, &kind, &text);
            }
            if now >= v.next {
                v.next += from_secs(1.0 / dm_view::HZ);
                let drones: Vec<_> = vehicles.iter().zip(&progress).map(|(v, p)| (v.state(), p.summary.crashed)).collect();
                let sky: Option<Vec<_>> = sat.as_ref().filter(|_| now >= v.next_sky).map(|s| {
                    v.next_sky = now + 2 * SECOND;
                    let at = s.sky().positions(now);
                    let dot = |d: (String, f64, f64, bool, bool)| dm_view::Dot { name: d.0, azimuth: d.1, elevation: d.2, hidden: d.3, in_use: d.4 };
                    nodes.iter().skip(1).map(|n| (n.id, s.above(&at, n).into_iter().map(dot).collect())).collect()
                });
                if let Some(t) = team.as_ref().filter(|_| now >= v.next_map) {
                    v.next_map = now + 2 * SECOND;
                    v.artist.extra = format!(",\"m\":{}", t.drawing());
                }
                let line = v.artist.draw(now, &drones, sky.as_deref());
                writeln!(v.file, "{line}")?;
                v.board.add(&line);
            }
        }

        // 6. Pace, report and decide whether to stop.
        if s.time.speed > 0.0 {
            let due = Duration::from_secs_f64(secs(now) / s.time.speed);
            if let Some(wait) = due.checked_sub(flight.elapsed()) {
                std::thread::sleep(wait);
            }
        }
        if !o.quiet && last_report.elapsed() > Duration::from_secs(2) {
            last_report = Instant::now();
            let up = progress.iter().filter(|p| p.was_armed).count();
            eprintln!("  {:7.1} s simulated, {up} flying, {:.1}x real time", secs(now), secs(now) / flight.elapsed().as_secs_f64());
        }
        if now >= end {
            break "time limit";
        }
        if s.stop_when_landed && progress.iter().all(|p| p.summary.finished_at_s.is_some() && (!p.was_armed || p.summary.crashed)) {
            break "all drones landed";
        }
        // Some may never have been able to take off, for want of GPS.
        if team.is_some() && s.stop_when_landed && now > from_secs(s.ground.start_at_s + 60.0) && progress.iter().all(|p| !p.was_armed) {
            break "nobody is flying";
        }
    };

    if let Some(v) = &mut show {
        v.file.flush()?;
    }
    let mut left: Vec<InFlight> = flying.into_values().collect();
    left.sort_by_key(|p| p.meta.id);
    for p in &left {
        // Anything on the mesh for over a second would normally have arrived.
        let late = p.link == "mesh" && p.meta.sent + SECOND < now;
        rec.packet(row(p), if late || p.lost.is_some() || p.meta.dst == EVERYONE { ending(p) } else { Outcome::Unfinished })?;
    }
    for (p, v) in progress.iter_mut().zip(&vehicles) {
        p.summary.battery_used_ah = (v.state().battery_used_ah * 1000.0).round() / 1000.0;
        p.summary.farthest_m = (p.summary.farthest_m * 10.0).round() / 10.0;
    }
    avoided += brains.iter().map(|b| b.avoided).sum::<usize>();
    let separation = encounters.finish(avoided);
    rec.encounters(encounters.done.iter().map(|e| (e.start_s, e.a, e.b, e.closest_m, e.closest_at_s, e.collided)))?;
    rec.event(secs(now), 0, "end", ended_because)?;
    rec.flush()?;
    let found = match team {
        Some(t) => {
            let ends: Vec<search::End> = progress
                .iter()
                .zip(&vehicles)
                .map(|(p, v)| search::End {
                    id: v.id(),
                    crashed: p.summary.crashed,
                    flew: p.was_armed || p.summary.landed || p.summary.crashed,
                    landed: p.summary.landed && !p.was_armed,
                    pos: v.state().pos,
                    at_s: p.summary.finished_at_s.unwrap_or(secs(now)),
                    fix: receivers.list[v.id() as usize].2,
                })
                .collect();
            Some(t.finish(out, &jammers, secs(now), &ends)?)
        }
        None => None,
    };
    let flight_s = flight.elapsed().as_secs_f64();
    let (a, b, c, d) = (in_vehicles.as_secs_f64(), in_net.as_secs_f64(), in_sat.as_secs_f64(), in_world.as_secs_f64());
    let cs = |x: f64| (x * 100.0).round() / 100.0;
    let summary = Summary {
        scenario: s.name.clone(),
        seed: s.seed,
        ground_position: s.ground.position,
        simulated_s: secs(now),
        ended_because: ended_because.into(),
        drones_completed: progress.iter().filter(|p| p.summary.reached_last_waypoint).count(),
        drones: progress.into_iter().map(|p| p.summary).collect(),
        links: rec.link_summary(),
        round_trips: rec.round_trip_summary(),
        loops: loops.sum,
        position_sharing: rec.sharing_summary(),
        following: rec.following_summary(),
        separation,
        search: found,
        switches_to_satellite: to_satellite,
        switches_to_mesh: to_mesh,
        wall_time: WallTime {
            total_s: cs(whole.elapsed().as_secs_f64()),
            preparation_s: cs(preparation_s),
            flight_s: cs(flight_s),
            times_real_time: cs(secs(now) / flight_s),
            vehicles_s: cs(a),
            network_s: cs(b),
            satellite_s: cs(c),
            world_s: cs(d),
            other_s: cs(flight_s - a - b - c - d),
        },
    };
    rec.write_json("summary.json", &summary)?;
    if !s.record.autopilot_logs {
        // Only useful when something went wrong, in which case this line is not reached.
        drop(vehicles);
        let _ = std::fs::remove_dir_all(out.join("autopilot"));
    }
    Ok(summary)
}

fn row(p: &InFlight) -> PacketRow<'static> {
    PacketRow {
        id: p.meta.id,
        sent: p.meta.sent,
        src: p.meta.src,
        dst: p.meta.dst,
        bytes: p.meta.bytes as usize,
        kind: p.kind.as_str(),
        link: p.link,
    }
}

/// How a packet that never arrived is recorded.
fn ending(p: &InFlight) -> Outcome<'_> {
    if p.meta.dst == EVERYONE {
        Outcome::Heard(&p.heard)
    } else {
        Outcome::Lost(p.lost.map(|l| (l.0, l.1)))
    }
}

/// Direct messages carry no meaning yet; only their size matters to the network.
fn direct_payload(d: &Direct) -> Vec<u8> {
    vec![0; d.bytes as usize]
}

/// Joins small frames that share a sender, receiver and moment into one packet, as real radios do.
fn pack(queue: &mut Vec<(Time, NodeId, NodeId, Vec<u8>)>) -> Vec<(Time, NodeId, NodeId, Vec<u8>)> {
    queue.sort_by_key(|q| (q.1, q.2)); // keeps time order within each pair
    let mut out: Vec<(Time, NodeId, NodeId, Vec<u8>)> = vec![];
    for (t, src, dst, f) in queue.drain(..) {
        match out.last_mut() {
            Some(p) if p.1 == src && p.2 == dst && p.3.len() + f.len() <= MAX_PACKET => {
                p.0 = t;
                p.3.extend(f);
            }
            _ => out.push((t, src, dst, f)),
        }
    }
    out.sort_by_key(|p| p.0);
    out
}

type Fleet = (Vec<Box<dyn Vehicle>>, Vec<Member>);

fn launch(l: &Loaded, paths: &Paths, out: &Path, o: &Options, site: Geo, world: &dyn World, plans: &[plan::Plan]) -> Result<Fleet> {
    let s = &l.scenario;
    let (mut vehicles, mut members): Fleet = (vec![], vec![]);
    for g in &s.vehicles {
        let file = match &g.mission {
            Some(f) => {
                let p = l.file(f);
                Some(mission::from_file(&std::fs::read_to_string(&p)?).with_context(|| format!("in {}", p.display()))?)
            }
            None => None,
        };
        for k in 0..g.count {
            let id = vehicles.len() as NodeId + 1;
            let (start, route) = (plans[vehicles.len()].start, &plans[vehicles.len()].route);
            let follow: Option<Follow> = s.drone_messages.follow.iter().find(|f| f.drone == id).cloned();
            match g.kind {
                VehicleKind::Path => {
                    let track = match &g.track {
                        Some(f) => {
                            let p = l.file(f);
                            let text = std::fs::read_to_string(&p).with_context(|| format!("cannot read {}", p.display()))?;
                            dm_vehicle::read_track(&text, g.track_drone + k as NodeId).with_context(|| format!("in {}", p.display()))?
                        }
                        None => vec![],
                    };
                    let start = track.first().map_or(start, |p| p.pos);
                    let route = route.clone();
                    let end = route.last().map_or(start, |r| r.0);
                    vehicles.push(Box::new(PathVehicle::new(PathStart {
                        id,
                        site,
                        start,
                        landing: -world.ground(end.x, end.y),
                        route,
                        speed_ms: g.speed_ms,
                        finish: g.finish,
                        telemetry_hz: s.ground.telemetry_hz,
                        position_hz: s.drone_messages.position_hz,
                        track,
                        obeys: (g.searches() && s.search.method != SearchMethod::Off).then_some((g.gcs_failsafe, g.gcs_failsafe_s)),
                    })));
                    members.push(Member { id, mission: None, leader: None });
                }
                VehicleKind::ArduCopter => {
                    let m = match (&follow, &file) {
                        (Some(_), _) => mission::for_follower(g, site, start),
                        (None, Some(m)) => m.clone(),
                        (None, None) => mission::from_route(g, site, start, route),
                    };
                    let height = g.route.first().map_or(10.0, |w| w[2]);
                    let leader = follow.as_ref().map(|f| (f.leader, height));
                    let mut extra = avoid::ardupilot_params(&s.avoidance, follow.is_some());
                    let leaders: std::collections::BTreeSet<NodeId> = s.drone_messages.follow.iter().map(|f| f.leader).collect();
                    if let Some(place) = leaders.iter().position(|l| *l == id) {
                        // A leader climbs before it turns for home. Its followers may be waiting on
                        // the way, at the height of its route.
                        let top = plans[id as usize - 1].route.iter().map(|r| start.z - r.0.z).fold(10.0, f64::max);
                        extra.push(("RTL_ALT_M", top + 8.0 * (place + 1) as f64));
                    }
                    let v = ArduCopter::launch(Launch {
                        paths,
                        id,
                        instance: o.instance_base + id - 1,
                        start: site.offset(start),
                        offset: start,
                        airframe: g.airframe.clone(),
                        params: &g.params,
                        failsafe: g.gcs_failsafe,
                        failsafe_s: g.gcs_failsafe_s,
                        extra,
                        follow,
                        physics_hz: s.time.physics_hz,
                        seed: s.seed,
                        dir: out.join(format!("autopilot/drone{id}")),
                        keep_logs: s.record.autopilot_logs,
                    })?;
                    vehicles.push(Box::new(v));
                    members.push(Member { id, mission: Some(m), leader });
                }
            }
        }
    }
    Ok((vehicles, members))
}

/// Start the drones, upload missions and wait for ArduPilot's checks. This uses a perfect
/// direct connection, like a cable on the bench, and happens before simulated time zero.
#[allow(clippy::too_many_arguments)]
fn prepare(
    vehicles: &mut [Box<dyn Vehicle>],
    ground: &mut GroundStation,
    wind: &mut Wind,
    world: &dyn World,
    rec: &mut Recorder,
    step_us: u32,
    steps: u32,
    o: &Options,
) -> Result<()> {
    const LIMIT_S: f64 = 180.0;
    let (mut now, mut frames, mut out, mut notes, mut texts) = (0, vec![], vec![], vec![], vec![]);
    if !o.quiet {
        eprintln!("Preparing {} drone(s)...", vehicles.len());
    }
    while !ground.ready() {
        for _ in 0..steps {
            let w = wind.step(step_us as f64 * 1e-6);
            for v in vehicles.iter_mut() {
                let p = v.state().pos;
                v.begin_step(step_us, w, world.ground(p.x, p.y))?;
            }
            for v in vehicles.iter_mut() {
                v.end_step()?;
            }
            now += step_us as Time * 1000;
        }
        for v in vehicles.iter_mut() {
            v.take_outgoing(&mut frames);
            for f in frames.drain(..) {
                if let Some(m) = mav::parse(&f).filter(|m| m.valid && m.id == mav::STATUSTEXT) {
                    texts.push((now, v.id(), m.text(1)));
                }
                ground.hear(now, v.id(), &f, &mut out, &mut notes);
            }
        }
        ground.prepare(now, &mut out);
        for (id, f) in out.drain(..) {
            vehicles[id as usize - 1].deliver(&f)?;
        }
        if secs(now) > LIMIT_S {
            let last: Vec<String> = texts.iter().rev().take(8).map(|(_, id, t)| format!("  drone {id}: {t}")).collect();
            bail!("not ready after {LIMIT_S} simulated seconds: {}\nLast messages:\n{}", ground.waiting_for(), last.join("\n"));
        }
    }
    // Times before the run are negative.
    for (t, id, text) in texts {
        rec.event(secs(t) - secs(now), id, "autopilot", &text)?;
    }
    ground.restart_clock();
    Ok(())
}
