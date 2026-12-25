//! The coordinator: owns the clock and moves everything forward together.
mod ground;
mod links;
mod mission;

use anyhow::{bail, Context, Result};
use dm_config::{Action, Loaded, Paths, VehicleKind};
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::{
    from_secs, mavlink as mav, secs, Delivery, Network, NodeId, NodeState, PacketMeta, Route, Satellite, Time, Vehicle, GROUND, SECOND,
};
use dm_record::{LinkSummary, Outcome, PacketRow, Recorder, RoundTrips};
use dm_vehicle::{ArduCopter, Launch, PathStart, PathVehicle, Wind};
use ground::{GroundStation, Note};
use links::Links;
use mission::Mission;
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;
use std::time::{Duration, Instant};

/// Largest group of MAVLink frames put in one packet.
const MAX_PACKET: usize = 1000;
/// Packets not seen after this long are counted as lost.
const GIVE_UP: Time = 10 * SECOND;
const PROBE_BYTES: usize = 16;

pub struct Options {
    /// First ArduPilot instance number. Runs at the same time need separate ranges.
    pub instance_base: u16,
    pub quiet: bool,
}

#[derive(Debug, Default, Serialize)]
pub struct DroneSummary {
    pub id: NodeId,
    pub reached_last_waypoint: bool,
    pub landed: bool,
    pub farthest_m: f64,
    pub finished_at_s: Option<f64>,
    pub battery_used_ah: f64,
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
    pub switches_to_satellite: usize,
    pub switches_to_mesh: usize,
    pub wall_time: WallTime,
}

struct InFlight {
    meta: PacketMeta,
    link: &'static str,
    probe: bool,
    /// The same for both copies when a packet is sent by both routes.
    message: u64,
    payload: Vec<u8>,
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
    let mut rec = Recorder::new(out, s.record.packets)?;
    std::fs::write(out.join("settings.toml"), l.to_toml()?)?;

    let site = Geo { lat_deg: s.site.latitude, lon_deg: s.site.longitude, alt_m: s.site.altitude_m };
    let (mut vehicles, missions) = launch(l, paths, out, o, site)?;
    let mut ground = GroundStation::new(&s.ground, missions.iter().map(|(id, m, _)| (*id, m.clone())).collect())?;
    let last_waypoint: Vec<u16> = missions.iter().map(|m| m.2).collect();
    let mut wind = Wind::new(&s.wind, s.seed);

    let step_us = 1_000_000 / s.time.physics_hz;
    let step = step_us as Time * 1000;
    let steps = (s.time.network_window_ms * s.time.physics_hz as f64 / 1000.0).round() as u32;
    let window = step * steps as Time;

    prepare(&mut vehicles, &mut ground, &mut wind, &mut rec, step_us, steps, o)?;
    let preparation_s = whole.elapsed().as_secs_f64();
    let flight = Instant::now();

    let mut net: Box<dyn Network> = dm_network::build(&s.network, paths, vehicles.len(), s.seed)?;
    let mut sat: Option<Box<dyn Satellite>> =
        if s.satellite.enabled { Some(Box::new(dm_satellite::OrbitLinks::new(l)?)) } else { None };
    let mut links = Links::new(&s.link_policy, vehicles.len(), sat.is_some());

    let (gn, ge) = (s.ground.position[0], s.ground.position[1]);
    let mut nodes: Vec<NodeState> = (0..=vehicles.len() as NodeId)
        .map(|id| NodeState {
            id,
            pos: v3(gn, ge, -s.ground.antenna_height_m),
            vel: Vec3::ZERO,
            antenna: v3(0.0, 0.0, -1.0),
            radio_on: true,
            satellite_on: true,
        })
        .collect();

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
    let (mut in_vehicles, mut in_net, mut in_sat) = (Duration::ZERO, Duration::ZERO, Duration::ZERO);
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
                v.begin_step(step_us, w)?;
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
            if st.armed != p.was_armed {
                p.was_armed = st.armed;
                rec.event(secs(now), v.id(), if st.armed { "armed" } else { "disarmed" }, "")?;
                if !st.armed {
                    p.summary.landed = st.pos.z > -1.0;
                    p.summary.finished_at_s = Some(secs(now));
                    // A path vehicle has no mission messages; landing means it did the route.
                    p.summary.reached_last_waypoint |= !v.wants_mission();
                }
            }
        }
        if now >= next_sample {
            next_sample += sample;
            for v in &vehicles {
                rec.trajectory(now, v.id(), &v.state())?;
            }
        }

        // 3. Ground station traffic, then the route for each packet.
        ground.tick(now, &mut to_drones);
        ground.from_qgroundcontrol(&mut to_drones)?;
        queue.extend(to_drones.drain(..).map(|(id, f)| (now, GROUND, id, f)));
        for c in links.choose(now, |d| sat.as_ref().is_some_and(|s| s.view(d).is_some())) {
            to_satellite += (c.now == Route::Satellite) as usize;
            to_mesh += (c.now == Route::Mesh) as usize;
            let mut why = format!("{} to {}: {} -> {}, mesh last heard {:.2} s ago", c.at, c.to, c.from.as_str(), c.now.as_str(), c.quiet_s);
            if let (Route::Satellite, Some(v)) = (c.now, sat.as_ref().and_then(|s| s.view(c.at.max(c.to)))) {
                why += &format!(", satellite {} at {:.0} deg, {:.1} ms", v.name, v.elevation_deg, v.delay_ms);
            }
            rec.event(secs(now), c.at, "route_change", &why)?;
        }
        for (sent, src, dst, payload) in pack(&mut queue) {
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
                    flying.insert(meta.id, InFlight { meta, link, probe: false, message, payload: payload.clone() });
                }
            }
        }
        links.probes(now, |src, dst| {
            let meta = PacketMeta { id: next_id, src, dst, bytes: PROBE_BYTES as u16, sent: now };
            next_id += 1;
            mesh_send.push(meta);
            flying.insert(meta.id, InFlight { meta, link: "mesh", probe: true, message: 0, payload: vec![] });
        });

        // 4. Run both networks to the same time.
        let clock = Instant::now();
        let mut arrived = net.advance(now, &nodes, &mesh_send)?;
        in_net += clock.elapsed();
        mesh_send.clear();
        if let Some(sat) = &mut sat {
            let clock = Instant::now();
            arrived.extend(sat.advance(now, &nodes, &sat_send)?);
            sat_send.clear();
            in_sat += clock.elapsed();
        }
        arrived.sort_by_key(|d| (d.at, d.id));

        // 5. Hand over what arrived. The drones act on it from the next step.
        for Delivery { id, at, relays } in arrived {
            let Some(p) = flying.remove(&id) else { continue };
            rec.packet(row(&p), Outcome::Delivered { at, relays: &relays })?;
            if p.link == "mesh" {
                links.heard(p.meta.dst, p.meta.src, at);
            }
            if p.probe || (links.route(p.meta.src, p.meta.dst) == Route::Both && !doubles.insert(p.message)) {
                continue;
            }
            if p.meta.dst == GROUND {
                let mut split = mav::Splitter::default();
                split.push(&p.payload, &mut frames);
                for f in frames.drain(..) {
                    ground.hear(at, p.meta.src, &f, &mut to_drones, &mut notes);
                }
            } else {
                vehicles[p.meta.dst as usize - 1].deliver(&p.payload)?;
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
            let mut old: Vec<u64> = flying.iter().filter(|(_, p)| p.meta.sent + GIVE_UP < now).map(|(id, _)| *id).collect();
            old.sort_unstable();
            for id in old {
                rec.packet(row(&flying.remove(&id).unwrap()), Outcome::Lost)?;
            }
            if doubles.len() > 200_000 {
                let keep = next_message - 100_000;
                doubles.retain(|m| *m >= keep);
            }
            rec.flush()?;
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
        if s.stop_when_landed && progress.iter().all(|p| p.summary.finished_at_s.is_some() && !p.was_armed) {
            break "all drones landed";
        }
    };

    let mut left: Vec<InFlight> = flying.into_values().collect();
    left.sort_by_key(|p| p.meta.id);
    for p in &left {
        // Anything older than a second would normally have arrived.
        rec.packet(row(p), if p.meta.sent + SECOND < now { Outcome::Lost } else { Outcome::Unfinished })?;
    }
    for (p, v) in progress.iter_mut().zip(&vehicles) {
        p.summary.battery_used_ah = (v.state().battery_used_ah * 1000.0).round() / 1000.0;
        p.summary.farthest_m = (p.summary.farthest_m * 10.0).round() / 10.0;
    }
    rec.event(secs(now), 0, "end", ended_because)?;
    rec.flush()?;
    let flight_s = flight.elapsed().as_secs_f64();
    let (a, b, c) = (in_vehicles.as_secs_f64(), in_net.as_secs_f64(), in_sat.as_secs_f64());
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
            other_s: cs(flight_s - a - b - c),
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
        kind: if p.probe { "probe" } else { "mavlink" },
        link: p.link,
    }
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

type Fleet = (Vec<Box<dyn Vehicle>>, Vec<(NodeId, Option<Mission>, u16)>);

fn launch(l: &Loaded, paths: &Paths, out: &Path, o: &Options, site: Geo) -> Result<Fleet> {
    let s = &l.scenario;
    let (mut vehicles, mut missions): Fleet = (vec![], vec![]);
    for g in &s.vehicles {
        let file = match &g.mission {
            Some(f) => {
                let p = l.file(f);
                Some(mission::from_file(&std::fs::read_to_string(&p)?).with_context(|| format!("in {}", p.display()))?)
            }
            None => None,
        };
        for i in 0..g.count {
            let id = vehicles.len() as NodeId + 1;
            let [n, e] = g.formation.position(i);
            let start = v3(n, e, 0.0);
            match g.kind {
                VehicleKind::Path => {
                    vehicles.push(Box::new(PathVehicle::new(PathStart {
                        id,
                        site,
                        start,
                        route: mission::waypoints(g, start),
                        speed_ms: g.speed_ms,
                        finish: g.finish,
                        telemetry_hz: s.ground.telemetry_hz,
                    })));
                    missions.push((id, None, 0));
                }
                VehicleKind::ArduCopter => {
                    let m = file.clone().unwrap_or_else(|| mission::from_route(g, site, start));
                    let v = ArduCopter::launch(Launch {
                        paths,
                        id,
                        instance: o.instance_base + id - 1,
                        start: site.offset(start),
                        offset: start,
                        airframe: g.airframe.clone(),
                        params: &g.params,
                        failsafe: g.gcs_failsafe,
                        physics_hz: s.time.physics_hz,
                        seed: s.seed,
                        dir: out.join(format!("autopilot/drone{id}")),
                        keep_logs: s.record.autopilot_logs,
                    })?;
                    vehicles.push(Box::new(v));
                    missions.push((id, Some(m.clone()), m.last_waypoint));
                }
            }
        }
    }
    Ok((vehicles, missions))
}

/// Start the drones, upload missions and wait for ArduPilot's checks. This uses a perfect
/// direct connection, like a cable on the bench, and happens before simulated time zero.
fn prepare(
    vehicles: &mut [Box<dyn Vehicle>],
    ground: &mut GroundStation,
    wind: &mut Wind,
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
                v.begin_step(step_us, w)?;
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
