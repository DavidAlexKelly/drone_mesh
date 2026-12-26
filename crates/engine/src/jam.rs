//! Where the jammers really are, and how strong they are at any point. The drones never see this
//! directly: they only lose packets and read a noisy noise meter.
use dm_config::{Antenna, Loaded, NetworkCfg};
use dm_core::math::{v3, Vec3};
use dm_core::rng::Rng;
use dm_core::{Time, World, NO_JAMMING, RADIO_NOISE};
use dm_world::Map;

/// Distance and aerial loss, the same as in `ns3-adapter/dronemesh-ns3.cc`.
#[derive(Clone, Debug)]
pub struct Loss {
    first_metre: f64,
    exponent: f64,
    /// The deepest dip of a rod aerial, as a share of its power. None for even aerials.
    rod: Option<f64>,
    /// Extra loss for anything below the aerial.
    below_db: f64,
    pub frequency_hz: f64,
}

impl Loss {
    pub fn new(c: &NetworkCfg) -> Loss {
        let hz = c.frequency_mhz * 1e6;
        Loss {
            first_metre: 20.0 * (4.0 * std::f64::consts::PI * hz / 299_792_458.0).log10(),
            exponent: c.loss_exponent,
            rod: (c.antenna == Antenna::Dipole).then(|| 10f64.powf(-c.antenna_null_db / 10.0)),
            below_db: 0.0,
            frequency_hz: hz,
        }
    }

    /// For the GPS band: the same fading with distance, and an aerial that faces the sky.
    pub fn gps(exponent: f64, below_db: f64) -> Loss {
        let hz = 1575.42e6;
        Loss { first_metre: 20.0 * (4.0 * std::f64::consts::PI * hz / 299_792_458.0).log10(), exponent, rod: None, below_db, frequency_hz: hz }
    }

    pub fn distance(&self, d: f64) -> f64 {
        self.first_metre + 10.0 * self.exponent * d.max(1.0).log10()
    }

    /// Loss from the aerial at `at`, which points along `rod`, towards or from `other`.
    pub fn aerial(&self, at: Vec3, rod: Vec3, other: Vec3) -> f64 {
        let Some(floor) = self.rod else { return if other.z > at.z { self.below_db } else { 0.0 } };
        let gap = other - at;
        let c = gap.dot(rod) / gap.norm().max(1e-6);
        -10.0 * (1.0 - c * c).max(floor).log10()
    }
}

pub fn add_db(a: f64, b: f64) -> f64 {
    10.0 * (10f64.powf(a / 10.0) + 10f64.powf(b / 10.0)).log10()
}

/// A smooth random field: local ups and downs in dB. Points `distance_m` apart still share 37% of them.
struct Bumps(Vec<(Vec3, f64)>, f64);

impl Bumps {
    fn new(size_db: f64, distance_m: f64, rng: &mut Rng) -> Bumps {
        const WAVES: usize = 64;
        let k = |r: &mut Rng| v3(r.normal(), r.normal(), r.normal()) * (std::f64::consts::SQRT_2 / distance_m);
        let waves = (0..WAVES).map(|_| (k(rng), std::f64::consts::TAU * rng.uniform())).collect();
        Bumps(waves, size_db * (2.0 / WAVES as f64).sqrt())
    }
    fn at(&self, p: Vec3) -> f64 {
        if self.1 == 0.0 { 0.0 } else { self.1 * self.0.iter().map(|(k, a)| (k.dot(p) + a).cos()).sum::<f64>() }
    }
}

pub struct Jammer {
    pub pos: Vec3,
    pub power_dbm: f64,
    pub gps_dbm: Option<f64>,
    on: (f64, f64),
    bumps: Bumps,
    gps_bumps: Bumps,
}

pub struct Jammers {
    pub list: Vec<Jammer>,
    pub loss: Loss,
    pub gps_loss: Loss,
}

impl Jammers {
    pub fn new(l: &Loaded, map: Option<&Map>) -> Jammers {
        let s = &l.scenario;
        let (mut place, mut shape) = (Rng::new(s.seed, 400), Rng::new(s.seed, 401));
        let ground = |n: f64, e: f64| map.map_or(0.0, |m| m.ground(n, e));
        let top = |n: f64, e: f64| map.map_or(0.0, |m| m.top(n, e));
        let list = s
            .jammers
            .iter()
            .enumerate()
            .map(|(k, j)| {
                let [n, e] = j.position.unwrap_or_else(|| {
                    // In the middle 80%, on open ground.
                    let half = s.search.size_m * 0.4;
                    let mut p = s.search.centre;
                    for _ in 0..1000 {
                        p = [0, 1].map(|i| s.search.centre[i] + half * (2.0 * place.uniform() - 1.0));
                        let far = (p[0] - s.ground.position[0]).hypot(p[1] - s.ground.position[1]);
                        if top(p[0], p[1]) - ground(p[0], p[1]) < 0.5 && far >= j.away_from_launch_m {
                            break;
                        }
                    }
                    p
                });
                Jammer {
                    pos: v3(n, e, -top(n, e) - j.height_m),
                    power_dbm: j.power_dbm,
                    on: (j.from_s, j.to_s),
                    gps_dbm: j.gps_power_dbm,
                    bumps: Bumps::new(j.shadowing_db, j.shadowing_distance_m, &mut shape),
                    gps_bumps: Bumps::new(j.shadowing_db, j.shadowing_distance_m, &mut Rng::new(s.seed, 410 + k as u64)),
                }
            })
            .collect();
        Jammers { list, loss: Loss::new(&s.network), gps_loss: Loss::gps(s.network.loss_exponent, s.gps.from_below_db) }
    }

    /// Total jamming in the GPS band at a receiver, in dBm.
    pub fn gps_at(&self, now_s: f64, world: &dyn World, p: Vec3) -> f64 {
        let mut sum = 0.0;
        for (j, power) in self.list.iter().filter(|j| (j.on.0..j.on.1).contains(&now_s)).filter_map(|j| Some((j, j.gps_dbm?))) {
            let db = self.gps_loss.distance((j.pos - p).norm()) + self.gps_loss.aerial(p, UP, j.pos) + world.obstruction_db(j.pos, p, self.gps_loss.frequency_hz);
            sum += 10f64.powf((power - db + j.gps_bumps.at(p)) / 10.0);
        }
        if sum > 0.0 { (10.0 * sum.log10()).max(NO_JAMMING) } else { NO_JAMMING }
    }

    pub fn any_gps(&self) -> bool {
        self.list.iter().any(|j| j.gps_dbm.is_some())
    }

    /// Total jamming in dBm at a radio whose aerial points along `rod`.
    pub fn at(&self, now_s: f64, world: &dyn World, p: Vec3, rod: Vec3) -> f64 {
        let mut sum = 0.0;
        for j in self.list.iter().filter(|j| (j.on.0..j.on.1).contains(&now_s)) {
            let db = self.loss.distance((j.pos - p).norm()) + self.loss.aerial(p, rod, j.pos) + world.obstruction_db(j.pos, p, self.loss.frequency_hz);
            sum += 10f64.powf((j.power_dbm - db + j.bumps.at(p)) / 10.0);
        }
        if sum > 0.0 { (10.0 * sum.log10()).max(NO_JAMMING) } else { NO_JAMMING }
    }
}

/// A radio's own reading of the background noise.
pub struct Meter {
    rng: Rng,
    bias: Vec<f64>,
    error_db: f64,
}

impl Meter {
    pub fn new(seed: u64, nodes: usize, error_db: f64, bias_db: f64) -> Meter {
        let mut r = Rng::new(seed, 402);
        let bias = (0..nodes).map(|_| r.normal() * bias_db).collect();
        Meter { rng: r, bias, error_db }
    }
    /// Real radios give whole dB, over a limited range.
    pub fn read(&mut self, node: usize, jam_dbm: f64) -> f64 {
        (add_db(RADIO_NOISE, jam_dbm) + self.bias[node] + self.rng.normal() * self.error_db).round().clamp(-100.0, -20.0)
    }
    /// GPS receivers report how hard they are being jammed, too.
    pub fn read_gps(&mut self, jam_dbm: f64, error_db: f64) -> f64 {
        (add_db(GPS_NOISE, jam_dbm) + self.rng.normal() * error_db).round().clamp(-120.0, -20.0)
    }
}

/// Noise in a GPS receiver's own band, about 2 MHz wide: heat plus 3 dB.
pub const GPS_NOISE: f64 = -108.0;
const UP: Vec3 = v3(0.0, 0.0, -1.0);

/// Whether each drone's GPS receiver has a fix.
pub struct Receivers {
    c: dm_config::Gps,
    /// Jamming at each, when that last allowed a fix to be found again, and whether it has one.
    pub list: Vec<(f64, Option<Time>, bool)>,
}

impl Receivers {
    pub fn new(c: dm_config::Gps, nodes: usize) -> Receivers {
        Receivers { c, list: vec![(NO_JAMMING, None, true); nodes] }
    }
    /// True when it has just lost or found its fix.
    pub fn update(&mut self, i: usize, now: Time, jam_dbm: f64) -> bool {
        let (level, calm, fix) = &mut self.list[i];
        *level = jam_dbm;
        *calm = if jam_dbm <= self.c.back_below_dbm { calm.or(Some(now)) } else { None };
        let before = *fix;
        *fix = if before { jam_dbm <= self.c.lost_above_dbm } else { calm.is_some_and(|t| now >= t + dm_core::from_secs(self.c.back_after_s)) };
        *fix != before
    }
}

/// Keeps each node's jamming up to date without working it out at every step.
pub struct Exposure {
    last: Vec<Option<(Vec3, Time)>>,
}

impl Exposure {
    pub fn new(nodes: usize) -> Exposure {
        Exposure { last: vec![None; nodes] }
    }
    /// Due again after moving a metre, or after a tenth of a second.
    pub fn due(&mut self, i: usize, now: Time, p: Vec3) -> bool {
        let due = self.last[i].is_none_or(|(q, t)| (p - q).norm() > 1.0 || now >= t + dm_core::SECOND / 10);
        if due {
            self.last[i] = Some((p, now));
        }
        due
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bumps_have_the_asked_size_and_are_smooth() {
        let mut r = Rng::new(3, 1);
        let mut near = 0.0;
        let mut v = vec![];
        for _ in 0..200 {
            let b = Bumps::new(4.0, 30.0, &mut r);
            for i in 0..10 {
                let p = v3(200.0 * i as f64, -90.0 * i as f64, 0.0);
                v.push(b.at(p));
                near += (b.at(p) - b.at(p + v3(3.0, 0.0, 0.0))).abs() / 2000.0;
            }
        }
        let size = (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        assert!((size - 4.0).abs() < 0.4 && near < 0.5, "{size} {near}");
    }

    #[test]
    fn loss_matches_the_ns3_side() {
        // The adapter prints 80.2 dB at 100 m with exponent 2 and no dip: free space at 2437 MHz.
        let l = Loss::new(&NetworkCfg { loss_exponent: 2.0, ..Default::default() });
        assert!((l.distance(100.0) - 80.18).abs() < 0.05);
        let up = v3(0.0, 0.0, -1.0);
        assert!(l.aerial(Vec3::ZERO, up, v3(10.0, 0.0, 0.0)).abs() < 1e-9);
        assert!((l.aerial(Vec3::ZERO, up, v3(0.0, 0.0, -10.0)) - 12.0).abs() < 1e-9);
    }

    #[test]
    fn a_quiet_meter_reads_the_radio_noise() {
        let mut m = Meter::new(1, 2, 2.0, 0.0);
        let mean = (0..4000).map(|_| m.read(1, NO_JAMMING)).sum::<f64>() / 4000.0;
        assert!((mean - RADIO_NOISE).abs() < 0.2, "{mean}");
    }
}
