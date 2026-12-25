//! Works out which pairs of nodes have something between them, but only after they move.
use dm_core::math::Vec3;
use dm_core::{NodeState, PairLoss, World};

pub struct Obstructions {
    moved_m: f64,
    frequency_hz: f64,
    last: Vec<Option<Vec3>>,
    now: Vec<f32>,
}

impl Obstructions {
    pub fn new(nodes: usize, moved_m: f64, frequency_hz: f64) -> Obstructions {
        Obstructions { moved_m, frequency_hz, last: vec![None; nodes], now: vec![0.0; nodes * nodes] }
    }

    /// Pairs whose loss has changed.
    pub fn update(&mut self, world: &dyn World, nodes: &[NodeState]) -> Vec<PairLoss> {
        let n = nodes.len();
        let moved: Vec<bool> = nodes.iter().zip(&self.last).map(|(s, l)| l.is_none_or(|p| (p - s.pos).norm() >= self.moved_m)).collect();
        let mut out = vec![];
        for i in 0..n {
            for j in 0..i {
                if !moved[i] && !moved[j] {
                    continue;
                }
                let db = world.obstruction_db(nodes[i].pos, nodes[j].pos, self.frequency_hz) as f32;
                let old = &mut self.now[i * n + j];
                if (db - *old).abs() > 0.1 || (db == 0.0) != (*old == 0.0) {
                    *old = db;
                    out.push(PairLoss { a: nodes[i].id, b: nodes[j].id, db });
                }
            }
        }
        for i in 0..n {
            if moved[i] {
                self.last[i] = Some(nodes[i].pos);
            }
        }
        out
    }
}
