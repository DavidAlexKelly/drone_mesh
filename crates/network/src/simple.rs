use anyhow::Result;
use dm_config::SimpleNet;
use dm_core::rng::Rng;
use dm_core::{Delivery, Network, NodeId, NodeState, PacketMeta, Time};
use std::collections::HashMap;

/// One hop with set delay, variation, loss, data rate and range.
pub struct Simple {
    c: SimpleNet,
    rng: Rng,
    busy_until: HashMap<NodeId, Time>,
    flying: Vec<Delivery>,
}

impl Simple {
    pub fn new(c: SimpleNet, seed: u64) -> Simple {
        Simple { c, rng: Rng::new(seed, 100), busy_until: HashMap::new(), flying: vec![] }
    }
}

impl Network for Simple {
    fn name(&self) -> &str {
        "simple"
    }
    fn advance(&mut self, until: Time, nodes: &[NodeState], send: &[PacketMeta]) -> Result<Vec<Delivery>> {
        for p in send {
            let mut at = p.sent;
            if self.c.rate_kbps > 0.0 {
                let free = self.busy_until.entry(p.src).or_insert(0);
                at = at.max(*free) + (p.bytes as f64 * 8.0 / self.c.rate_kbps * 1e6) as Time;
                *free = at;
            }
            let jitter = if self.c.jitter_ms > 0.0 { (self.rng.normal() * self.c.jitter_ms).abs() } else { 0.0 };
            at += ((self.c.delay_ms + jitter) * 1e6) as Time;
            let find = |id| nodes.iter().find(|n| n.id == id);
            let reachable = match (find(p.src), find(p.dst)) {
                (Some(a), Some(b)) => {
                    a.radio_on && b.radio_on && (self.c.range_m == 0.0 || (a.pos - b.pos).norm() <= self.c.range_m)
                }
                _ => false,
            };
            // Always draw, so that one lost packet does not shift later random numbers.
            let lost = self.rng.uniform() < self.c.loss;
            if reachable && !lost {
                self.flying.push(Delivery { id: p.id, at, relays: vec![] });
            }
        }
        let (mut done, rest): (Vec<_>, Vec<_>) = self.flying.drain(..).partition(|d| d.at <= until);
        self.flying = rest;
        done.sort_by_key(|d| (d.at, d.id));
        Ok(done)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dm_core::math::{v3, Vec3};
    fn node(id: NodeId, north: f64) -> NodeState {
        NodeState { id, pos: v3(north, 0.0, 0.0), vel: Vec3::ZERO, antenna: v3(0.0, 0.0, -1.0), radio_on: true, satellite_on: true }
    }
    fn packets(n: u64) -> Vec<PacketMeta> {
        (0..n).map(|id| PacketMeta { id, src: 1, dst: 0, bytes: 125, sent: 0 }).collect()
    }
    #[test]
    fn delay_and_rate() {
        let mut s = Simple::new(SimpleNet { delay_ms: 10.0, rate_kbps: 1000.0, ..Default::default() }, 1);
        let nodes = [node(0, 0.0), node(1, 50.0)];
        assert!(s.advance(10_900_000, &nodes, &packets(2)).unwrap().is_empty());
        let d = s.advance(13_000_000, &nodes, &[]).unwrap();
        assert_eq!(d.iter().map(|d| d.at).collect::<Vec<_>>(), [11_000_000, 12_000_000]);
    }
    #[test]
    fn loss_and_range() {
        let nodes = [node(0, 0.0), node(1, 50.0)];
        let mut s = Simple::new(SimpleNet { loss: 0.3, ..Default::default() }, 1);
        let got = s.advance(1_000_000_000, &nodes, &packets(10_000)).unwrap().len();
        assert!((6800..7200).contains(&got), "{got}");
        let mut s = Simple::new(SimpleNet { range_m: 40.0, ..Default::default() }, 1);
        assert!(s.advance(1_000_000_000, &nodes, &packets(5)).unwrap().is_empty());
    }
}
