//! Flight physics for a four-motor drone in ArduPilot's "X" layout.
use dm_config::{Airframe, Wind as WindCfg};
use dm_core::math::{v3, Quat, Vec3};
use dm_core::rng::Rng;

pub const G: f64 = 9.80665;
const AIR: f64 = 1.225;
/// ArduPilot's default motor range within the 1000 to 2000 signal.
const SPIN_MIN: f64 = 0.15;
const SPIN_MAX: f64 = 0.95;
/// Motor angle from the nose (degrees, clockwise) and yaw effect, in ArduPilot's order.
const MOTORS: [(f64, f64); 4] = [(45.0, 1.0), (-135.0, 1.0), (-45.0, -1.0), (135.0, -1.0)];

pub struct Quad {
    a: Airframe,
    rng: Rng,
    /// North, east, down from this drone's own start.
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub rate: Vec3,
    thrust: [f64; 4],
    max_thrust: f64,
    pub volts: f64,
    pub amps: f64,
    pub used_ah: f64,
    pub on_ground: bool,
    /// Has hit something. It stays put with its motors dead.
    pub crashed: bool,
    /// Crashed in the air, and dropping.
    pub falling: bool,
    /// What the accelerometer and gyroscope read, noise included.
    pub accel_reading: Vec3,
    pub gyro_reading: Vec3,
}

/// A dead drone tumbling down: it speeds up to about 20 m/s and loses its sideways speed.
pub fn fall(v: Vec3, dt: f64) -> Vec3 {
    let drag = G / 20.0 / 20.0 * v.norm();
    v + (v3(0.0, 0.0, G) - v * drag) * dt
}

impl Quad {
    pub fn new(a: Airframe, seed: u64, id: u16) -> Quad {
        let curve = |x: f64| (1.0 - a.thrust_expo) * x + a.thrust_expo * x * x;
        let max_thrust = a.mass_kg * G / 4.0 / curve(a.hover_throttle);
        Quad {
            rng: Rng::new(seed, 1000 + id as u64),
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            att: Quat::default(),
            rate: Vec3::ZERO,
            thrust: [0.0; 4],
            max_thrust,
            volts: a.battery_full_v,
            amps: 0.0,
            used_ah: 0.0,
            on_ground: true,
            crashed: false,
            falling: false,
            accel_reading: v3(0.0, 0.0, -G),
            gyro_reading: Vec3::ZERO,
            a,
        }
    }

    /// `ground` is the "down" position of the ground beneath the drone.
    pub fn step(&mut self, pwm: &[u16; 4], wind: Vec3, ground: f64, dt: f64) {
        if self.crashed {
            self.thrust = [0.0; 4];
            self.falling &= self.pos.z < ground;
            self.vel = if self.falling { fall(self.vel, dt) } else { Vec3::ZERO };
            self.pos += self.vel * dt;
            self.pos.z = self.pos.z.min(ground.max(self.pos.z - self.vel.z * dt));
            self.rate = Vec3::ZERO;
            self.read_sensors(self.att.rotate_inverse(v3(0.0, 0.0, -G)));
            return;
        }
        let a = &self.a;
        // Thrust falls with the square of battery voltage.
        let sag = (self.volts / a.battery_full_v).powi(2);
        let follow = 1.0 - (-dt / a.motor_lag_s.max(1e-4)).exp();
        for (t, &p) in self.thrust.iter_mut().zip(pwm) {
            let x = (((p as f64 - 1000.0) / 1000.0 - SPIN_MIN) / (SPIN_MAX - SPIN_MIN)).clamp(0.0, 1.0);
            let want = self.max_thrust * sag * ((1.0 - a.thrust_expo) * x + a.thrust_expo * x * x);
            *t += (want - *t) * follow;
        }
        let total: f64 = self.thrust.iter().sum();

        // Battery: power rises with thrust to the power 1.5.
        let hover = a.mass_kg * G;
        let watts = a.hover_current_a * a.battery_full_v * (total / hover).powf(1.5);
        self.amps = watts / self.volts.max(1.0);
        self.used_ah += self.amps * dt / 3600.0;
        let left = (1.0 - self.used_ah / a.battery_ah).max(0.0);
        // Voltage falls gently, then quickly over the last tenth.
        let level = if left > 0.1 { 0.15 + 0.85 * (left - 0.1) / 0.9 } else { left * 1.5 };
        self.volts = (a.battery_empty_v + (a.battery_full_v - a.battery_empty_v) * level
            - self.amps * a.battery_resistance_ohm)
            .max(0.0);
        if left == 0.0 {
            self.volts = 0.0;
        }

        // Turning forces.
        let mut torque = Vec3::ZERO;
        for (&t, &(deg, yaw)) in self.thrust.iter().zip(&MOTORS) {
            let (s, c) = f64::to_radians(deg).sin_cos();
            torque += v3(-s * a.arm_m * t, c * a.arm_m * t, yaw * 0.05 * a.arm_m * t);
        }
        let turn = v3(
            torque.x / a.inertia[0] - a.spin_damping * self.rate.x,
            torque.y / a.inertia[1] - a.spin_damping * self.rate.y,
            torque.z / a.inertia[2] - a.spin_damping * self.rate.z,
        );

        // Straight-line forces, in body axes. The accelerometer feels these but not gravity.
        let air = self.att.rotate_inverse(self.vel - wind);
        let drag = air * -(0.5 * AIR * a.drag_area_m2 * air.norm()) + v3(air.x, air.y, 0.5 * air.z) * -a.rotor_drag * (total / hover).sqrt();
        let felt = (v3(0.0, 0.0, -total) + drag) * (1.0 / a.mass_kg);
        let accel = self.att.rotate(felt) + v3(0.0, 0.0, G);

        let resting = self.pos.z >= ground && accel.z >= 0.0;
        if resting {
            // Sitting on level ground: held still and upright, keeping its heading.
            let (_, _, yaw) = self.att.euler();
            self.att = Quat::from_euler(0.0, 0.0, yaw);
            self.pos.z = ground;
            self.vel = Vec3::ZERO;
            self.rate = Vec3::ZERO;
            self.read_sensors(v3(0.0, 0.0, -G));
        } else {
            self.rate += turn * dt;
            self.att = self.att.integrate(self.rate, dt);
            self.vel += accel * dt;
            self.pos += self.vel * dt;
            if self.pos.z > ground {
                self.pos.z = ground;
                self.vel = v3(0.0, 0.0, self.vel.z.min(0.0));
            }
            self.read_sensors(felt);
        }
        self.on_ground = resting;
    }

    fn read_sensors(&mut self, felt: Vec3) {
        let (sa, sg) = (self.a.accel_noise, self.a.gyro_noise);
        let r = &mut self.rng;
        self.accel_reading = felt + v3(r.normal(), r.normal(), r.normal()) * sa;
        self.gyro_reading = self.rate + v3(r.normal(), r.normal(), r.normal()) * sg;
    }
}

/// Steady wind plus gusts that build and fade. Shared by every drone in a run.
pub struct Wind {
    mean: Vec3,
    gust: Vec3,
    strength: f64,
    time_s: f64,
    rng: Rng,
}

impl Wind {
    pub fn new(c: &WindCfg, seed: u64) -> Wind {
        let (s, co) = c.from_deg.to_radians().sin_cos();
        Wind {
            mean: v3(-co, -s, 0.0) * c.speed_ms,
            gust: Vec3::ZERO,
            strength: c.gust_ms,
            time_s: c.gust_time_s,
            rng: Rng::new(seed, 900),
        }
    }
    pub fn step(&mut self, dt: f64) -> Vec3 {
        if self.strength > 0.0 {
            let keep = (-dt / self.time_s).exp();
            let kick = self.strength * (1.0 - keep * keep).sqrt();
            let n = v3(self.rng.normal(), self.rng.normal(), 0.3 * self.rng.normal());
            self.gust = self.gust * keep + n * kick;
        }
        self.mean + self.gust
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn calm() -> Airframe {
        Airframe { accel_noise: 0.0, gyro_noise: 0.0, battery_ah: 1e9, battery_resistance_ohm: 0.0, ..Default::default() }
    }
    fn pwm(x: f64) -> u16 {
        (1000.0 + 1000.0 * (SPIN_MIN + x * (SPIN_MAX - SPIN_MIN))) as u16
    }

    #[test]
    fn hover_throttle_holds_height() {
        let mut q = Quad::new(calm(), 1, 1);
        q.pos.z = -50.0;
        q.thrust = [3.0 * G / 4.0; 4];
        for _ in 0..1000 {
            q.step(&[pwm(0.39); 4], Vec3::ZERO, 0.0, 0.001);
        }
        assert!(q.vel.z.abs() < 0.05, "{:?}", q.vel);
    }
    #[test]
    fn free_fall_reads_near_zero_and_falls_at_g() {
        let mut q = Quad::new(calm(), 1, 1);
        q.pos.z = -500.0;
        for _ in 0..500 {
            q.step(&[1000; 4], Vec3::ZERO, 0.0, 0.001);
        }
        assert!((q.vel.z - G * 0.5).abs() < 0.1);
        assert!(q.accel_reading.norm() < 0.6);
    }
    #[test]
    fn motors_turn_the_right_way() {
        // More thrust on the left (motors 2 and 3) rolls right.
        let run = |p: [f64; 4]| {
            let mut q = Quad::new(calm(), 1, 1);
            q.pos.z = -100.0;
            for _ in 0..50 {
                q.step(&p.map(pwm), Vec3::ZERO, 0.0, 0.001);
            }
            q.rate
        };
        assert!(run([0.4, 0.45, 0.45, 0.4]).x > 0.01);
        // More at the front (1 and 3) pitches up.
        assert!(run([0.45, 0.4, 0.45, 0.4]).y > 0.01);
        // Motors 1 and 2 turn anticlockwise, which pushes the nose clockwise.
        assert!(run([0.45, 0.45, 0.4, 0.4]).z > 0.001);
    }
    #[test]
    fn rests_on_the_ground() {
        let mut q = Quad::new(calm(), 1, 1);
        for _ in 0..100 {
            q.step(&[1000; 4], v3(5.0, 0.0, 0.0), 0.0, 0.001);
        }
        assert_eq!(q.pos, Vec3::ZERO);
        assert!((q.accel_reading.z + G).abs() < 1e-9);
    }
    #[test]
    fn stands_on_a_hill_and_stops_when_it_crashes() {
        let mut q = Quad::new(calm(), 1, 1);
        q.pos.z = -12.0;
        for _ in 0..3000 {
            q.step(&[1000; 4], Vec3::ZERO, -10.0, 0.001);
        }
        assert!(q.pos.z == -10.0 && q.on_ground);
        q.crashed = true;
        for _ in 0..1000 {
            q.step(&[1900; 4], Vec3::ZERO, -10.0, 0.001);
        }
        assert_eq!(q.pos.z, -10.0);
    }
    #[test]
    fn drifts_towards_wind_speed() {
        let mut q = Quad::new(calm(), 1, 1);
        q.pos.z = -1000.0;
        q.thrust = [3.0 * G / 4.0; 4];
        for _ in 0..60_000 {
            q.step(&[pwm(0.39); 4], v3(4.0, 0.0, 0.0), 0.0, 0.001);
        }
        assert!((q.vel.x - 4.0).abs() < 0.3, "{:?}", q.vel);
    }
    #[test]
    fn wind_direction_and_gust_strength() {
        let c = WindCfg { speed_ms: 5.0, from_deg: 270.0, gust_ms: 1.0, gust_time_s: 1.0 };
        let mut w = Wind::new(&c, 3);
        let v: Vec<Vec3> = (0..400_000).map(|_| w.step(0.01)).collect();
        let mean = v.iter().map(|x| x.y).sum::<f64>() / v.len() as f64;
        let sd = (v.iter().map(|x| (x.y - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt();
        assert!((mean - 5.0).abs() < 0.1 && (sd - 1.0).abs() < 0.1, "{mean} {sd}");
    }
}
