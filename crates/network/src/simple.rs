use anyhow::Result;
use dm_config::SimpleNet;
use dm_core::rng::Rng;
use dm_core::{Delivery, Loss, Network, NodeId, Reason, Step, Time, Traffic, EVERYONE};
use std::collections::HashMap;

/// One hop with set delay, variation, loss, data rate and range.
pub struct Simple {
    c: SimpleNet,
    rng: Rng,
    busy_until: HashMap<NodeId, Time>,
    flying: Vec<Delivery>,
    /// Extra loss between pairs, smaller id first.
    blocked: HashMap<(NodeId, NodeId), f32>,
}

impl Simple {
    pub fn new(c: SimpleNet, seed: u64) -> Simple {
        Simple { c, rng: Rng::new(seed, 100), busy_until: HashMap::new(), flying: vec![], blocked: HashMap::new() }
    }
}

impl Network for Simple {
    fn name(&self) -> &str {
        "simple"
    }
    fn advance(&mut self, s: &Step) -> Result<Traffic> {
        for p in s.blocked {
            self.blocked.insert((p.a.min(p.b), p.a.max(p.b)), p.db);
        }
        let mut out = Traffic::default();
        for p in s.send {
            let mut at = p.sent;
            if self.c.rate_kbps > 0.0 {
                let free = self.busy_until.entry(p.src).or_insert(0);
                at = at.max(*free) + (p.bytes as f64 * 8.0 / self.c.rate_kbps * 1e6) as Time;
                *free = at;
            }
            let from = s.nodes.iter().find(|n| n.id == p.src);
            let to = s.nodes.iter().filter(|n| if p.dst == EVERYONE { n.id != p.src } else { n.id == p.dst });
            for b in to {
                let jitter = if self.c.jitter_ms > 0.0 { (self.rng.normal() * self.c.jitter_ms).abs() } else { 0.0 };
                let at = at + ((self.c.delay_ms + jitter) * 1e6) as Time;
                // Always draw, so that one lost packet does not shift later random numbers.
                let lost = self.rng.uniform() < self.c.loss;
                let Some(a) = from else { continue };
                let wall = self.blocked.get(&(a.id.min(b.id), a.id.max(b.id))).copied().unwrap_or(0.0) as f64;
                let reason = if !a.radio_on || !b.radio_on {
                    Reason::RadioOff
                } else if a.jam_dbm.max(b.jam_dbm) > self.c.jammed_above_dbm {
                    Reason::Jammed
                } else if self.c.range_m > 0.0 && (a.pos - b.pos).norm() > self.c.range_m {
                    Reason::OutOfRange
                } else if wall > self.c.blocked_above_db {
                    Reason::Blocked
                } else if lost {
                    Reason::Random
                } else {
                    self.flying.push(Delivery { id: p.id, at, to: b.id, relays: vec![] });
                    continue;
                };
                if p.dst != EVERYONE {
                    out.lost.push(Loss { id: p.id, reason, node: p.src });
                }
            }
        }
        let (mut done, rest): (Vec<_>, Vec<_>) = self.flying.drain(..).partition(|d| d.at <= s.until);
        self.flying = rest;
        done.sort_by_key(|d| (d.at, d.id, d.to));
        out.delivered = done;
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dm_core::math::{v3, Vec3};
    use dm_core::{NodeState, PacketMeta, PairLoss};
    fn node(id: NodeId, north: f64) -> NodeState {
        NodeState { id, pos: v3(north, 0.0, 0.0), vel: Vec3::ZERO, antenna: v3(0.0, 0.0, -1.0), radio_on: true, satellite_on: true, jam_dbm: dm_core::NO_JAMMING }
    }
    fn packets(n: u64, dst: NodeId) -> Vec<PacketMeta> {
        (0..n).map(|id| PacketMeta { id, src: 1, dst, bytes: 125, sent: 0 }).collect()
    }
    fn go(s: &mut Simple, until: Time, send: &[PacketMeta], blocked: &[PairLoss]) -> Traffic {
        let nodes = [node(0, 0.0), node(1, 50.0), node(2, 60.0)];
        s.advance(&Step { until, nodes: &nodes, send, blocked }).unwrap()
    }
    #[test]
    fn delay_and_rate() {
        let mut s = Simple::new(SimpleNet { delay_ms: 10.0, rate_kbps: 1000.0, ..Default::default() }, 1);
        assert!(go(&mut s, 10_900_000, &packets(2, 0), &[]).delivered.is_empty());
        let d = go(&mut s, 13_000_000, &[], &[]).delivered;
        assert_eq!(d.iter().map(|d| d.at).collect::<Vec<_>>(), [11_000_000, 12_000_000]);
    }
    #[test]
    fn loss_range_and_walls() {
        let mut s = Simple::new(SimpleNet { loss: 0.3, ..Default::default() }, 1);
        let t = go(&mut s, 1_000_000_000, &packets(10_000, 0), &[]);
        assert!((6800..7200).contains(&t.delivered.len()) && t.delivered.len() + t.lost.len() == 10_000);
        let mut s = Simple::new(SimpleNet { range_m: 40.0, ..Default::default() }, 1);
        let t = go(&mut s, 1_000_000_000, &packets(5, 0), &[]);
        assert!(t.delivered.is_empty() && t.lost.iter().all(|l| l.reason == Reason::OutOfRange));
        let mut s = Simple::new(SimpleNet::default(), 1);
        let t = go(&mut s, 1_000_000_000, &packets(5, 0), &[PairLoss { a: 1, b: 0, db: 30.0 }]);
        assert!(t.lost.len() == 5 && t.lost[0].reason == Reason::Blocked);
        assert_eq!(go(&mut s, 2_000_000_000, &packets(5, 0), &[PairLoss { a: 0, b: 1, db: 0.0 }]).delivered.len(), 5);
    }
    #[test]
    fn broadcasts_reach_all_in_range() {
        let mut s = Simple::new(SimpleNet { range_m: 40.0, ..Default::default() }, 1);
        let t = go(&mut s, 1_000_000_000, &packets(1, EVERYONE), &[]);
        assert!(t.delivered.len() == 1 && t.delivered[0].to == 2 && t.lost.is_empty());
    }
}
