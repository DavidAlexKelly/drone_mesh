//! British National Grid (EPSG:27700) to latitude and longitude, and back.
//!
//! Uses the standard seven-number shift, which is within about 5 m of the exact OSTN15 grid. Every
//! layer of a map gets the same shift, so the layers stay lined up with each other.
use dm_core::math::{v3, Vec3};

const A: f64 = 6_377_563.396;
const B: f64 = 6_356_256.909;
const F0: f64 = 0.999_601_271_7;
const LAT0: f64 = 49.0;
const LON0: f64 = -2.0;
const E0: f64 = 400_000.0;
const N0: f64 = -100_000.0;

fn arc(lat: f64) -> f64 {
    let n = (A - B) / (A + B);
    let (n2, n3) = (n * n, n * n * n);
    let (d, s) = (lat - LAT0.to_radians(), lat + LAT0.to_radians());
    B * F0
        * ((1.0 + n + 1.25 * n2 + 1.25 * n3) * d - (3.0 * n + 3.0 * n2 + 2.625 * n3) * d.sin() * s.cos()
            + (1.875 * n2 + 1.875 * n3) * (2.0 * d).sin() * (2.0 * s).cos()
            - 35.0 / 24.0 * n3 * (3.0 * d).sin() * (3.0 * s).cos())
}

fn radii(lat: f64) -> (f64, f64, f64) {
    let e2 = 1.0 - (B * B) / (A * A);
    let w = 1.0 - e2 * lat.sin().powi(2);
    let nu = A * F0 / w.sqrt();
    let rho = A * F0 * (1.0 - e2) / w.powf(1.5);
    (nu, rho, nu / rho - 1.0)
}

fn to_cartesian(lat: f64, lon: f64, a: f64, e2: f64) -> Vec3 {
    let nu = a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    v3(nu * lat.cos() * lon.cos(), nu * lat.cos() * lon.sin(), nu * (1.0 - e2) * lat.sin())
}

fn from_cartesian(p: Vec3, a: f64, e2: f64) -> (f64, f64) {
    let r = p.x.hypot(p.y);
    let mut lat = p.z.atan2(r * (1.0 - e2));
    for _ in 0..8 {
        let nu = a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
        lat = (p.z + e2 * nu * lat.sin()).atan2(r);
    }
    (lat, p.y.atan2(p.x))
}

fn shift(p: Vec3) -> Vec3 {
    let sec = |s: f64| (s / 3600.0).to_radians();
    let (rx, ry, rz, k) = (sec(0.15), sec(0.247), sec(0.842), 1.0 - 20.489e-6);
    v3(446.448 + k * (p.x - rz * p.y + ry * p.z), -125.157 + k * (rz * p.x + p.y - rx * p.z), 542.06 + k * (-ry * p.x + rx * p.y + p.z))
}

const WGS_A: f64 = 6_378_137.0;
const WGS_E2: f64 = 0.006_694_379_990_14;

/// Easting and northing in metres to latitude and longitude in degrees.
pub fn to_lat_lon(east: f64, north: f64) -> (f64, f64) {
    let mut lat = LAT0.to_radians();
    loop {
        let gap = north - N0 - arc(lat);
        lat += gap / (A * F0);
        if gap.abs() < 1e-5 {
            break;
        }
    }
    let (nu, rho, eta) = radii(lat);
    let (t, sec) = (lat.tan(), 1.0 / lat.cos());
    let (t2, t4) = (t * t, t * t * t * t);
    let d = east - E0;
    let phi = lat - d.powi(2) * t / (2.0 * rho * nu) + d.powi(4) * t / (24.0 * rho * nu.powi(3)) * (5.0 + 3.0 * t2 + eta - 9.0 * t2 * eta)
        - d.powi(6) * t / (720.0 * rho * nu.powi(5)) * (61.0 + 90.0 * t2 + 45.0 * t4);
    let lam = LON0.to_radians() + d * sec / nu - d.powi(3) * sec / (6.0 * nu.powi(3)) * (nu / rho + 2.0 * t2)
        + d.powi(5) * sec / (120.0 * nu.powi(5)) * (5.0 + 28.0 * t2 + 24.0 * t4)
        - d.powi(7) * sec / (5040.0 * nu.powi(7)) * (61.0 + 662.0 * t2 + 1320.0 * t4 + 720.0 * t4 * t2);
    let (lat, lon) = from_cartesian(shift(to_cartesian(phi, lam, A, 1.0 - (B * B) / (A * A))), WGS_A, WGS_E2);
    (lat.to_degrees(), lon.to_degrees())
}

/// Latitude and longitude in degrees to easting and northing.
pub fn from_lat_lon(lat: f64, lon: f64) -> (f64, f64) {
    // Walk to the answer: near any point the grid is almost flat.
    let (mut e, mut n) = (E0 + (lon - LON0) * 111_320.0 * lat.to_radians().cos(), N0 + (lat - LAT0) * 111_200.0);
    for _ in 0..20 {
        let (a, o) = to_lat_lon(e, n);
        let (de, dn) = ((lon - o) * 111_320.0 * lat.to_radians().cos(), (lat - a) * 111_230.0);
        // Grid north turns slightly from true north away from the middle of the country.
        let turn = ((lon - LON0).to_radians() * lat.to_radians().sin()).sin_cos();
        e += de * turn.1 - dn * turn.0;
        n += dn * turn.1 + de * turn.0;
        if de.hypot(dn) < 1e-4 {
            break;
        }
    }
    (e, n)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn matches_proj() {
        // From PROJ, using the same shift.
        for (e, n, lon, lat) in PROJ {
            let (a, o) = to_lat_lon(e, n);
            assert!((a - lat).abs() < 2e-8 && (o - lon).abs() < 2e-8, "{a} {o}");
            let (x, y) = from_lat_lon(a, o);
            assert!((x - e).abs() < 1e-3 && (y - n).abs() < 1e-3, "{x} {y}");
        }
    }
    const PROJ: [(f64, f64, f64, f64); 3] = [
        (537_500.0, 180_200.0, -0.020283616, 51.504014824),
        (527_700.0, 186_200.0, -0.159227543, 51.560232714),
        (400_000.0, 300_000.0, -2.001433116, 52.597792431),
    ];
}
