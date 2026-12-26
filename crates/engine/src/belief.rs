//! What each node believes about the jammer, worked out from everyone's noise readings.
//!
//! The area is cut into squares, and each square is paired with a range of transmit powers. Every
//! reading makes some of those pairs more likely and others less.
use crate::jam::{add_db, Loss, GPS_NOISE};
use dm_core::math::{v3, Vec3};
use dm_core::rng::Rng;
use dm_core::{NodeId, World, NO_JAMMING, RADIO_NOISE};
use dm_world::Map;
use std::collections::HashMap;
use std::sync::Arc;

/// One averaged pair of noise readings, as it is sent over the mesh: whole metres and half dB.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    pub node: NodeId,
    pub number: u16,
    pub pos: Vec3,
    /// In the mesh's channel, and in the GPS band.
    pub dbm: f64,
    pub gps_dbm: f64,
}

impl Report {
    pub const BYTES: usize = 11;
    pub fn rounded(self) -> Report {
        Report { pos: v3(self.pos.x.round(), self.pos.y.round(), self.pos.z.round()), dbm: (self.dbm * 2.0).round() / 2.0, gps_dbm: (self.gps_dbm * 2.0).round() / 2.0, ..self }
    }
    pub fn put(&self, b: &mut Vec<u8>) {
        b.push(self.node as u8);
        b.extend(self.number.to_le_bytes());
        for v in [self.pos.x, self.pos.y, self.pos.z] {
            b.extend((v.round() as i16).to_le_bytes());
        }
        b.extend([self.dbm, self.gps_dbm].map(|v| (-v * 2.0).round().clamp(0.0, 255.0) as u8));
    }
    pub fn get(b: &[u8]) -> Option<Report> {
        let b: &[u8; 11] = b.get(..11)?.try_into().ok()?;
        let at = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]) as f64;
        Some(Report { node: b[0] as NodeId, number: u16::from_le_bytes([b[1], b[2]]), pos: v3(at(3), at(5), at(7)), dbm: -(b[9] as f64) / 2.0, gps_dbm: -(b[10] as f64) / 2.0 })
    }
}

/// The squares in which the jammer may be. It is assumed to stand on the ground, or on a roof.
pub struct Squares {
    pub at: Vec<Vec3>,
    pub side: usize,
    pub step: f64,
}

impl Squares {
    pub fn new(centre: [f64; 2], size: f64, step: f64, map: Option<&Map>) -> Squares {
        let side = (size / step).round().max(2.0) as usize;
        let step = size / side as f64;
        let from = |c: f64, i: usize| c - size / 2.0 + (i as f64 + 0.5) * step;
        let at = (0..side * side)
            .map(|k| {
                let (n, e) = (from(centre[0], k / side), from(centre[1], k % side));
                let Some(m) = map else { return v3(n, e, -2.0) };
                // The open place nearest the middle of the square, or else the roof there.
                let mut spots: Vec<(f64, f64)> = (0..25).map(|i| ((i / 5) as f64 / 5.0 - 0.4, (i % 5) as f64 / 5.0 - 0.4)).collect();
                spots.sort_by(|a, b| a.0.hypot(a.1).total_cmp(&b.0.hypot(b.1)));
                let open = spots.iter().map(|s| (n + s.0 * step, e + s.1 * step)).find(|(n, e)| m.top(*n, *e) - m.ground(*n, *e) < 0.5);
                let (n, e) = open.unwrap_or((n, e));
                v3(n, e, -m.top(n, e) - 2.0)
            })
            .collect();
        Squares { at, side, step }
    }
}

/// One radio band that the drones listen to.
pub struct Band {
    pub loss: Loss,
    /// The receiver's own noise.
    pub floor: f64,
    /// Transmit powers that are considered, in dBm.
    pub powers: Vec<f64>,
}

impl Band {
    pub fn mesh(loss: Loss) -> Band {
        Band { loss, floor: RADIO_NOISE, powers: (0..16).map(|k| 3.0 * k as f64).collect() }
    }
    /// A jammer may well leave GPS alone, so that is considered too.
    pub fn gps(loss: Loss) -> Band {
        Band { loss, floor: GPS_NOISE, powers: std::iter::once(NO_JAMMING).chain((0..15).map(|k| 3.0 * k as f64 - 15.0)).collect() }
    }
}

/// How the drones expect signals to fade: the same kind of sums as the simulator's, but without its
/// local ups and downs, and without the site map unless they carry one.
pub struct Guess {
    pub squares: Squares,
    /// The mesh's channel, and the GPS band if the drones watch it.
    pub bands: Vec<Band>,
    world: Option<Arc<dyn World>>,
    reading_db: f64,
    model_db: f64,
    /// Work shared between nodes that hold the same report.
    done: HashMap<(NodeId, u16), Fits>,
}

/// For each band, the log of how well each pair of square and power explains a reading.
type Fits = Arc<Vec<Vec<f32>>>;

const UP: Vec3 = v3(0.0, 0.0, -1.0);

impl Guess {
    pub fn new(squares: Squares, bands: Vec<Band>, world: Option<Arc<dyn World>>, reading_db: f64, model_db: f64) -> Guess {
        Guess { squares, bands, world, reading_db, model_db, done: HashMap::new() }
    }

    fn path(&self, band: usize, from: Vec3, to: Vec3) -> f64 {
        let l = &self.bands[band].loss;
        l.distance((from - to).norm()) + self.world.as_ref().map_or(0.0, |w| w.obstruction_db(from, to, l.frequency_hz))
    }

    /// Expected loss between two mesh radios, both with upright aerials.
    pub fn between(&self, a: Vec3, b: Vec3) -> f64 {
        self.path(0, a, b) + self.bands[0].loss.aerial(a, UP, b) + self.bands[0].loss.aerial(b, UP, a)
    }

    /// Expected loss from a jammer at `from` to a level drone at `to`.
    pub fn to_drone(&self, band: usize, from: Vec3, to: Vec3) -> f64 {
        self.path(band, from, to) + self.bands[band].loss.aerial(to, UP, from)
    }

    fn fit(&mut self, r: &Report) -> Fits {
        if let Some(v) = self.done.get(&(r.node, r.number)) {
            return v.clone();
        }
        let v: Fits = Arc::new((0..self.bands.len()).map(|b| self.fit_band(b, r.pos, [r.dbm, r.gps_dbm][b])).collect());
        self.done.insert((r.node, r.number), v.clone());
        v
    }

    fn fit_band(&self, b: usize, pos: Vec3, dbm: f64) -> Vec<f32> {
        let band = &self.bands[b];
        let mut v = Vec::with_capacity(self.squares.at.len() * band.powers.len());
        for s in &self.squares.at {
            let loss = self.to_drone(b, *s, pos);
            // The more that is in the way, the less a prediction is worth.
            let hidden = loss - band.loss.distance((*s - pos).norm()) - band.loss.aerial(pos, UP, *s);
            let model_db = self.model_db.hypot(hidden / 2.0);
            for power in &band.powers {
                let jam = power - loss;
                let total = add_db(band.floor, jam);
                // Where the radio's own noise dominates, errors in the jamming hardly show.
                let share = 10f64.powf((jam - total) / 10.0);
                let size = (self.reading_db.powi(2) + (model_db * share).powi(2)).sqrt();
                let z = (dbm - total) / size;
                // The last term stops one odd reading from ruling a place out for good.
                v.push(((-0.5 * z * z).exp() / size + 1e-3).ln() as f32);
            }
        }
        v
    }
}

#[derive(Clone, Debug)]
pub struct Estimate {
    pub north: f64,
    pub east: f64,
    /// Holds 90% of the chance.
    pub radius_m: f64,
    pub power_dbm: f64,
    /// The same in the GPS band, and how likely it is that the jammer sends there at all.
    pub gps_dbm: f64,
    pub gps_chance: f64,
    /// Chance for each square.
    pub chance: Vec<f64>,
}

/// The reports one node has, and what follows from them.
pub struct Store {
    /// Per drone, in order, with none missing.
    pub reports: Vec<Vec<Report>>,
    /// For each band.
    score: Vec<Vec<f32>>,
}

/// A possible jammer: its square, and its power in the mesh's channel and in the GPS band.
pub type Draw = (usize, f64, f64);

/// Readings nearer together than this share most of their errors, because the same local bumps affect
/// them. Each new one there counts for less.
const SHARED: f64 = 30.0;

impl Store {
    pub fn new(nodes: usize, g: &Guess) -> Store {
        Store { reports: vec![vec![]; nodes], score: g.bands.iter().map(|b| vec![0.0; g.squares.at.len() * b.powers.len()]).collect() }
    }

    /// False if it was known already, or if an earlier one is still missing.
    pub fn add(&mut self, r: Report, g: &mut Guess) -> bool {
        if self.reports.get(r.node as usize).is_none_or(|l| l.len() != r.number as usize) {
            return false;
        }
        // Counts how many readings already describe this place.
        let weight = self.news(r.pos) as f32;
        self.reports[r.node as usize].push(r);
        for (score, fit) in self.score.iter_mut().zip(g.fit(&r).iter()) {
            for (s, f) in score.iter_mut().zip(fit) {
                *s += weight * f;
            }
        }
        true
    }

    /// How much of a reading at this place would be new, from 1 down towards 0.
    pub fn news(&self, at: Vec3) -> f64 {
        let near: f64 = self.reports.iter().flatten().map(|p| (-((at - p.pos).norm() / SHARED).powi(2)).exp()).sum();
        1.0 / (1.0 + near)
    }

    pub fn count(&self) -> usize {
        self.reports.iter().map(Vec::len).sum()
    }

    /// For each band, the chance of each power in each square, given that it is that square. And the
    /// chance of each square, from all bands together.
    fn chances(&self, g: &Guess) -> (Vec<Vec<f64>>, Vec<f64>) {
        let mut square = vec![0.0; g.squares.at.len()];
        let powers = self
            .score
            .iter()
            .zip(&g.bands)
            .map(|(score, b)| {
                let mut out = Vec::with_capacity(score.len());
                for (part, sum) in score.chunks(b.powers.len()).zip(&mut square) {
                    let top = part.iter().copied().fold(f32::MIN, f32::max);
                    let from = out.len();
                    out.extend(part.iter().map(|s| ((s - top) as f64).exp()));
                    let all: f64 = out[from..].iter().sum();
                    out[from..].iter_mut().for_each(|p| *p /= all);
                    *sum += top as f64 + all.ln();
                }
                out
            })
            .collect();
        let top = square.iter().copied().fold(f64::MIN, f64::max);
        square.iter_mut().for_each(|s| *s = (*s - top).exp());
        let all: f64 = square.iter().sum();
        square.iter_mut().for_each(|s| *s /= all);
        (powers, square)
    }

    pub fn estimate(&self, g: &Guess) -> Estimate {
        let (powers, chance) = self.chances(g);
        let q = &g.squares;
        let n = q.side as i64;
        // The block of 3 by 3 squares that holds most, then the middle of the chance around it.
        let block = |i: usize| {
            let (r, c) = (i as i64 / n, i as i64 % n);
            (-1..=1).flat_map(|a| (-1..=1).map(move |b| (r + a, c + b))).filter(|(a, b)| (0..n).contains(a) && (0..n).contains(b)).map(|(a, b)| chance[(a * n + b) as usize]).sum::<f64>()
        };
        let best = (0..chance.len()).map(|i| (block(i), i)).max_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1;
        let from = |i: usize, n: f64, e: f64| (q.at[i].x - n).hypot(q.at[i].y - e);
        let (mut north, mut east, mut sum) = (0.0, 0.0, 0.0);
        for (i, c) in chance.iter().enumerate().filter(|(i, _)| from(*i, q.at[best].x, q.at[best].y) < 3.0 * q.step) {
            north += c * q.at[i].x;
            east += c * q.at[i].y;
            sum += c;
        }
        let (north, east) = (north / sum, east / sum);
        let mut order: Vec<(f64, f64)> = chance.iter().enumerate().map(|(i, c)| (from(i, north, east), *c)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut held = 0.0;
        let radius_m = order.iter().find(|(_, c)| { held += c; held >= 0.9 }).map_or(q.step * 0.75, |o| o.0.max(q.step * 0.75));
        // Average power over all squares, leaving out the chance that it does not send at all.
        let mean = |b: usize| {
            let (list, k) = (&g.bands[b].powers, g.bands[b].powers.len());
            let all = powers[b].iter().enumerate().filter(|(i, _)| list[i % k] > NO_JAMMING).map(|(i, c)| (c * chance[i / k], list[i % k]));
            let (sum, held) = all.fold((0.0, 0.0), |a, (c, p)| (a.0 + c * p, a.1 + c));
            (if held > 0.0 { sum / held } else { NO_JAMMING }, held)
        };
        let power_dbm = mean(0).0;
        let (gps_dbm, gps_chance) = if g.bands.len() > 1 { mean(1) } else { (NO_JAMMING, 0.0) };
        Estimate { north, east, radius_m, power_dbm, gps_dbm, gps_chance, chance }
    }

    /// Possible jammers, drawn in proportion to their chance.
    pub fn draw(&self, count: usize, g: &Guess, rng: &mut Rng) -> Vec<Draw> {
        let (powers, square) = self.chances(g);
        let pick = |p: &[f64], x: f64| {
            let mut sum = 0.0;
            p.iter().position(|c| { sum += c; sum >= x }).unwrap_or(p.len() - 1)
        };
        (0..count)
            .map(|_| {
                let s = pick(&square, rng.uniform());
                let mut power = |b: usize| {
                    let k = g.bands[b].powers.len();
                    g.bands[b].powers[pick(&powers[b][s * k..(s + 1) * k], rng.uniform())]
                };
                (s, power(0), if g.bands.len() > 1 { power(1) } else { NO_JAMMING })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dm_config::NetworkCfg;

    fn guess() -> Guess {
        Guess::new(Squares::new([0.0, 0.0], 800.0, 25.0, None), vec![Band::mesh(Loss::new(&NetworkCfg::default())), Band::gps(Loss::gps(2.1, 5.0))], None, 2.0, 6.0)
    }

    #[test]
    fn reports_survive_the_trip() {
        let r = Report { node: 7, number: 513, pos: v3(-321.4, 88.6, -72.2), dbm: -83.3, gps_dbm: -101.0 }.rounded();
        let mut b = vec![];
        r.put(&mut b);
        assert_eq!((b.len(), Report::get(&b)), (Report::BYTES, Some(r)));
        assert_eq!(Report::get(&b[..9]), None);
    }

    #[test]
    fn readings_around_a_jammer_find_it() {
        let mut g = guess();
        let mut s = Store::new(2, &g);
        let mut rng = Rng::new(5, 0);
        let jammer = v3(120.0, -210.0, -2.0);
        let before = s.estimate(&g).radius_m;
        for k in 0..40u16 {
            let a = k as f64 * 0.7;
            let pos = v3(330.0 * a.cos(), 330.0 * a.sin(), -70.0);
            let dbm = add_db(RADIO_NOISE, 20.0 - g.to_drone(0, jammer, pos) + 4.0 * rng.normal()) + 2.0 * rng.normal();
            // This one leaves GPS alone.
            let gps_dbm = GPS_NOISE + 2.0 * rng.normal();
            assert!(s.add(Report { node: 1, number: k, pos, dbm, gps_dbm }.rounded(), &mut g));
        }
        let e = s.estimate(&g);
        let off = (e.north - jammer.x).hypot(e.east - jammer.y);
        assert!(off < 60.0 && e.radius_m < 300.0 && before > 500.0, "{off} m out, {} then {}", before, e.radius_m);
        assert!(e.gps_chance < 0.5 || e.gps_dbm < 0.0, "{} {}", e.gps_chance, e.gps_dbm);
        assert!((e.power_dbm - 20.0).abs() < 4.0, "{} dBm", e.power_dbm);
        let close = s.draw(100, &g, &mut rng).iter().filter(|(i, _, _)| (g.squares.at[*i] - jammer).norm() < 250.0).count();
        assert!(close > 80, "{close} of 100 near it");
    }

    #[test]
    fn missing_reports_wait_for_their_turn() {
        let mut g = guess();
        let mut s = Store::new(2, &g);
        let r = |number| Report { node: 1, number, pos: v3(0.0, 0.0, -70.0), dbm: -94.0, gps_dbm: -108.0 };
        assert!(!s.add(r(1), &mut g) && s.add(r(0), &mut g) && !s.add(r(0), &mut g) && s.add(r(1), &mut g));
        assert_eq!(s.count(), 2);
    }
}
