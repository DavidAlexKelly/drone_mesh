//! Finds the buildings near a point or a line without checking them all.
use crate::buildings::Building;
use dm_core::math::Vec3;
use std::collections::HashMap;

const CELL_M: f64 = 40.0;

#[derive(Default)]
pub struct Index {
    cells: HashMap<(i32, i32), Vec<u32>>,
}

fn cell(n: f64, e: f64) -> (i32, i32) {
    ((n / CELL_M).floor() as i32, (e / CELL_M).floor() as i32)
}

impl Index {
    pub fn add(&mut self, i: usize, b: &Building) {
        let (a, z) = (cell(b.low.0, b.low.1), cell(b.high.0, b.high.1));
        for r in a.0..=z.0 {
            for c in a.1..=z.1 {
                self.cells.entry((r, c)).or_default().push(i as u32);
            }
        }
    }

    pub fn at(&self, n: f64, e: f64) -> &[u32] {
        self.cells.get(&cell(n, e)).map_or(&[], |v| v)
    }

    /// Buildings in every square the line passes through, in order of number, each once.
    pub fn along(&self, a: Vec3, b: Vec3) -> Vec<u32> {
        if self.cells.is_empty() {
            return vec![];
        }
        let (mut at, end) = (cell(a.x, a.y), cell(b.x, b.y));
        let (dn, de) = (b.x - a.x, b.y - a.y);
        // How far along the line the next edge is, in each direction, and how far apart edges are.
        let side = |from: f64, d: f64, c: i32| {
            if d.abs() < 1e-12 {
                return (0, f64::INFINITY, f64::INFINITY);
            }
            let edge = (c + (d > 0.0) as i32) as f64 * CELL_M;
            (d.signum() as i32, (edge - from) / d, CELL_M / d.abs())
        };
        let (sn, mut tn, gn) = side(a.x, dn, at.0);
        let (se, mut te, ge) = side(a.y, de, at.1);
        let mut out = vec![];
        let most = (end.0 - at.0).abs() + (end.1 - at.1).abs();
        for _ in 0..=most {
            if let Some(v) = self.cells.get(&at) {
                out.extend_from_slice(v);
            }
            if tn < te {
                at.0 += sn;
                tn += gn;
            } else {
                at.1 += se;
                te += ge;
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}
