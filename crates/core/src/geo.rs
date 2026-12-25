//! Latitude/longitude conversions near the site, and Earth-centred positions.
use crate::math::{v3, Vec3};

pub const EARTH_A: f64 = 6_378_137.0;
pub const EARTH_F: f64 = 1.0 / 298.257_223_563;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geo {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

impl Geo {
    /// Move by a North-East-Down offset. Uses ArduPilot's scaling, so both agree.
    pub fn offset(self, ned: Vec3) -> Geo {
        const M_PER_DEG: f64 = 111_318.845_024_53;
        let lat = self.lat_deg + ned.x / M_PER_DEG;
        let mid = ((self.lat_deg + lat) / 2.0).to_radians().cos().max(0.01);
        Geo { lat_deg: lat, lon_deg: self.lon_deg + ned.y / (M_PER_DEG * mid), alt_m: self.alt_m - ned.z }
    }
    /// The North-East-Down offset that leads from here to `to`. The reverse of [`Geo::offset`].
    pub fn ned(self, to: Geo) -> Vec3 {
        const M_PER_DEG: f64 = 111_318.845_024_53;
        let mid = ((self.lat_deg + to.lat_deg) / 2.0).to_radians().cos().max(0.01);
        v3((to.lat_deg - self.lat_deg) * M_PER_DEG, (to.lon_deg - self.lon_deg) * M_PER_DEG * mid, self.alt_m - to.alt_m)
    }
    /// Earth-centred, Earth-fixed position in metres (WGS84).
    pub fn ecef(self) -> Vec3 {
        let (sp, cp) = self.lat_deg.to_radians().sin_cos();
        let (sl, cl) = self.lon_deg.to_radians().sin_cos();
        let e2 = EARTH_F * (2.0 - EARTH_F);
        let n = EARTH_A / (1.0 - e2 * sp * sp).sqrt();
        v3((n + self.alt_m) * cp * cl, (n + self.alt_m) * cp * sl, (n * (1.0 - e2) + self.alt_m) * sp)
    }
    /// Unit vector pointing straight up, in Earth-centred axes.
    pub fn up(self) -> Vec3 {
        let (sp, cp) = self.lat_deg.to_radians().sin_cos();
        let (sl, cl) = self.lon_deg.to_radians().sin_cos();
        v3(cp * cl, cp * sl, sp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ecef_known_points() {
        let p = Geo { lat_deg: 0.0, lon_deg: 0.0, alt_m: 0.0 }.ecef();
        assert!((p.x - EARTH_A).abs() < 1e-6);
        let p = Geo { lat_deg: 90.0, lon_deg: 0.0, alt_m: 0.0 }.ecef();
        assert!((p.z - 6_356_752.314).abs() < 0.01);
    }
}
