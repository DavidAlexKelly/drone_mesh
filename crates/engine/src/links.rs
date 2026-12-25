//! Watches the mesh from both ends of each link and asks the policy where to send.
use dm_config::LinkPolicyCfg;
use dm_core::{from_secs, LinkObservation, LinkPolicy, NodeId, Route, Time, GROUND};
use std::collections::BTreeMap;

struct End {
    route: Route,
    policy: Box<dyn LinkPolicy>,
    last_heard: Time,
    steady_since: Time,
    next_probe: Time,
    /// When recent test packets arrived.
    tests: std::collections::VecDeque<Time>,
    /// Share of our test packets that the other end says it hears.
    theirs: f64,
}

impl End {
    fn share(&mut self, now: Time, window: Time, every: Time) -> f64 {
        while self.tests.front().is_some_and(|t| *t + window < now) {
            self.tests.pop_front();
        }
        // At the start there has been no time to hear a full set.
        if now < 2 * window { 1.0 } else { (self.tests.len() as f64 * every as f64 / window as f64).min(1.0) }
    }
}

/// One entry for each end of each pair that exchanges messages: (where it is, who it talks to).
pub struct Links {
    ends: BTreeMap<(NodeId, NodeId), End>,
    probe_every: Time,
    probing: bool,
    window: Time,
}

pub struct Change {
    pub at: NodeId,
    pub to: NodeId,
    pub from: Route,
    pub now: Route,
    pub quiet_s: f64,
}

impl Links {
    /// Every drone has a link to the ground station. `pairs` adds links between drones.
    pub fn new(c: &LinkPolicyCfg, drones: usize, pairs: &[(NodeId, NodeId)], satellite: bool) -> Links {
        let every = from_secs(c.probe_every_s);
        let ground = (1..=drones as NodeId).map(|d| (d, GROUND));
        let mut keys: Vec<(NodeId, NodeId)> = ground.chain(pairs.iter().copied()).flat_map(|(a, b)| [(a, b), (b, a)]).collect();
        // Keep the first of any repeats, so the order stays the same.
        let mut seen = std::collections::BTreeSet::new();
        keys.retain(|k| seen.insert(*k));
        let n = keys.len() as u64;
        let ends = keys
            .into_iter()
            .enumerate()
            .map(|(i, k)| {
                let end = End {
                    route: Route::Mesh,
                    policy: dm_policy::build(c),
                    last_heard: 0,
                    steady_since: 0,
                    next_probe: every * i as u64 / n,
                    tests: Default::default(),
                    theirs: 1.0,
                };
                (k, end)
            })
            .collect();
        Links { ends, probe_every: every, probing: satellite, window: from_secs(c.failover_after_s) }
    }

    pub fn route(&self, at: NodeId, to: NodeId) -> Route {
        self.ends.get(&(at, to)).map_or(Route::Mesh, |e| e.route)
    }

    /// Something arrived over the mesh. A test packet says how well the other end hears us.
    pub fn heard(&mut self, at: NodeId, from: NodeId, now: Time, test: Option<f64>) {
        let gap = self.probe_every * 5 / 2;
        let Some(e) = self.ends.get_mut(&(at, from)) else { return };
        if now.saturating_sub(e.last_heard) > gap {
            e.steady_since = now;
        }
        e.last_heard = e.last_heard.max(now);
        if let Some(share) = test {
            e.tests.push_back(now);
            e.theirs = share;
        }
    }

    /// Ends that should test the mesh now, with the share of the other end's tests each has heard.
    pub fn probes(&mut self, now: Time, mut send: impl FnMut(NodeId, NodeId, f64)) {
        if !self.probing {
            return;
        }
        for ((at, to), e) in &mut self.ends {
            if now >= e.next_probe {
                e.next_probe += self.probe_every;
                send(*at, *to, e.share(now, self.window, self.probe_every));
            }
        }
    }

    /// `satellite` says whether a node can use a satellite now.
    pub fn choose(&mut self, now: Time, satellite: impl Fn(NodeId) -> bool) -> Vec<Change> {
        let mut changes = vec![];
        for ((at, to), e) in &mut self.ends {
            // A link that works one way only is no use for flying.
            let share = e.share(now, self.window, self.probe_every).min(e.theirs);
            let seen = LinkObservation {
                now,
                current: e.route,
                mesh_last_heard: e.last_heard,
                mesh_steady_since: e.steady_since,
                mesh_share: share,
                satellite_available: satellite(*at) && satellite(*to),
            };
            let route = e.policy.choose(&seen);
            if route != e.route {
                let quiet_s = dm_core::secs(now.saturating_sub(e.last_heard));
                changes.push(Change { at: *at, to: *to, from: e.route, now: route, quiet_s });
                e.route = route;
            }
        }
        changes
    }
}
