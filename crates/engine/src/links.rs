//! Watches the mesh from both ends of every drone's link and asks the policy where to send.
use dm_config::LinkPolicyCfg;
use dm_core::{from_secs, LinkObservation, LinkPolicy, NodeId, Route, Time, GROUND};

pub struct End {
    pub at: NodeId,
    pub to: NodeId,
    pub route: Route,
    policy: Box<dyn LinkPolicy>,
    last_heard: Time,
    steady_since: Time,
    next_probe: Time,
}

pub struct Links {
    /// For drone d: ends[2(d-1)] is on the drone, ends[2(d-1)+1] is at the ground station.
    pub ends: Vec<End>,
    probe_every: Time,
    probing: bool,
}

pub struct Change {
    pub at: NodeId,
    pub to: NodeId,
    pub from: Route,
    pub now: Route,
    pub quiet_s: f64,
}

impl Links {
    pub fn new(c: &LinkPolicyCfg, drones: usize, satellite: bool) -> Links {
        let every = from_secs(c.probe_every_s);
        let ends = (0..drones * 2)
            .map(|i| {
                let drone = (i / 2 + 1) as NodeId;
                let (at, to) = if i % 2 == 0 { (drone, GROUND) } else { (GROUND, drone) };
                End {
                    at,
                    to,
                    route: Route::Mesh,
                    policy: dm_policy::build(c),
                    last_heard: 0,
                    steady_since: 0,
                    next_probe: every * i as u64 / (drones as u64 * 2),
                }
            })
            .collect();
        Links { ends, probe_every: every, probing: satellite }
    }

    fn index(at: NodeId, other: NodeId) -> usize {
        if at == GROUND {
            2 * (other as usize - 1) + 1
        } else {
            2 * (at as usize - 1)
        }
    }

    pub fn route(&self, at: NodeId, to: NodeId) -> Route {
        self.ends[Self::index(at, to)].route
    }

    /// Something arrived over the mesh.
    pub fn heard(&mut self, at: NodeId, from: NodeId, now: Time) {
        let gap = self.probe_every * 5 / 2;
        let e = &mut self.ends[Self::index(at, from)];
        if now.saturating_sub(e.last_heard) > gap {
            e.steady_since = now;
        }
        e.last_heard = e.last_heard.max(now);
    }

    /// Ends that should test the mesh now.
    pub fn probes(&mut self, now: Time, mut send: impl FnMut(NodeId, NodeId)) {
        if !self.probing {
            return;
        }
        for e in &mut self.ends {
            if now >= e.next_probe {
                e.next_probe += self.probe_every;
                send(e.at, e.to);
            }
        }
    }

    pub fn choose(&mut self, now: Time, satellite: impl Fn(NodeId) -> bool) -> Vec<Change> {
        let mut changes = vec![];
        for e in &mut self.ends {
            let seen = LinkObservation {
                now,
                current: e.route,
                mesh_last_heard: e.last_heard,
                mesh_steady_since: e.steady_since,
                satellite_available: satellite(e.at.max(e.to)),
            };
            let route = e.policy.choose(&seen);
            if route != e.route {
                let quiet_s = dm_core::secs(now.saturating_sub(e.last_heard));
                changes.push(Change { at: e.at, to: e.to, from: e.route, now: route, quiet_s });
                e.route = route;
            }
        }
        changes
    }
}
