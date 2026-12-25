//! Small 3D maths. Axes are North, East, Down in metres unless a name says otherwise.
use std::ops::{Add, AddAssign, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

pub const fn v3(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

impl Vec3 {
    pub const ZERO: Vec3 = v3(0.0, 0.0, 0.0);
    pub fn dot(self, o: Vec3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: Vec3) -> Vec3 {
        v3(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}
impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, o: Vec3) -> Vec3 {
        v3(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Vec3) {
        *self = *self + o;
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, o: Vec3) -> Vec3 {
        v3(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, k: f64) -> Vec3 {
        v3(self.x * k, self.y * k, self.z * k)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    fn neg(self) -> Vec3 {
        self * -1.0
    }
}

/// Unit quaternion that rotates body axes into the North-East-Down frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 }
    }
}

impl Quat {
    pub fn from_euler(roll: f64, pitch: f64, yaw: f64) -> Quat {
        let (sr, cr) = (roll / 2.0).sin_cos();
        let (sp, cp) = (pitch / 2.0).sin_cos();
        let (sy, cy) = (yaw / 2.0).sin_cos();
        Quat {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }
    /// Roll, pitch and yaw in radians.
    pub fn euler(self) -> (f64, f64, f64) {
        let Quat { w, x, y, z } = self;
        let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
        let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        (roll, pitch, yaw)
    }
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = v3(self.x, self.y, self.z);
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }
    pub fn rotate_inverse(self, v: Vec3) -> Vec3 {
        Quat { w: self.w, x: -self.x, y: -self.y, z: -self.z }.rotate(v)
    }
    /// Advance by a body rotation rate (rad/s) for `dt` seconds.
    pub fn integrate(self, rate: Vec3, dt: f64) -> Quat {
        let angle = rate.norm() * dt;
        if angle < 1e-15 {
            return self;
        }
        let axis = rate * (1.0 / rate.norm());
        let (s, c) = (angle / 2.0).sin_cos();
        let d = Quat { w: c, x: axis.x * s, y: axis.y * s, z: axis.z * s };
        let q = Quat {
            w: self.w * d.w - self.x * d.x - self.y * d.y - self.z * d.z,
            x: self.w * d.x + self.x * d.w + self.y * d.z - self.z * d.y,
            y: self.w * d.y - self.x * d.z + self.y * d.w + self.z * d.x,
            z: self.w * d.z + self.x * d.y - self.y * d.x + self.z * d.w,
        };
        let n = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        Quat { w: q.w / n, x: q.x / n, y: q.y / n, z: q.z / n }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn euler_round_trip() {
        let q = Quat::from_euler(0.3, -0.4, 2.0);
        let (r, p, y) = q.euler();
        assert!((r - 0.3).abs() < 1e-12 && (p + 0.4).abs() < 1e-12 && (y - 2.0).abs() < 1e-12);
    }
    #[test]
    fn yaw_90_turns_north_to_east() {
        let v = Quat::from_euler(0.0, 0.0, std::f64::consts::FRAC_PI_2).rotate(v3(1.0, 0.0, 0.0));
        assert!((v - v3(0.0, 1.0, 0.0)).norm() < 1e-12);
    }
    #[test]
    fn integrate_matches_euler() {
        let mut q = Quat::default();
        for _ in 0..1000 {
            q = q.integrate(v3(0.5, 0.0, 0.0), 0.001);
        }
        assert!((q.euler().0 - 0.5).abs() < 1e-9);
    }
}
