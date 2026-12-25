//! Buildings as outlines with a flat roof.
use crate::diffraction::{edge_loss, edge_v, profile_loss};
use anyhow::{Context, Result};
use dm_core::geo::Geo;
use dm_core::math::Vec3;
use serde_json::Value;

type Point = (f64, f64); // north, east

#[derive(Clone, Debug)]
pub struct Building {
    pub outline: Vec<Point>,
    /// Roof height above the site origin.
    pub roof: f64,
    /// Pieces of one building share a number, so that it is only counted once.
    pub group: Option<u32>,
    pub(crate) low: Point,
    pub(crate) high: Point,
}

fn cross(a: Point, b: Point) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

impl Building {
    pub fn new(outline: Vec<Point>, roof: f64) -> Building {
        let fold = |f: fn(f64, f64) -> f64, s: f64| outline.iter().fold((s, s), |m, p| (f(m.0, p.0), f(m.1, p.1)));
        let (low, high) = (fold(f64::min, f64::INFINITY), fold(f64::max, f64::NEG_INFINITY));
        Building { outline, roof, group: None, low, high }
    }

    pub fn contains(&self, n: f64, e: f64) -> bool {
        if n < self.low.0 || n > self.high.0 || e < self.low.1 || e > self.high.1 {
            return false;
        }
        let mut inside = false;
        let k = self.outline.len();
        for i in 0..k {
            let (a, b) = (self.outline[i], self.outline[(i + 1) % k]);
            if (a.1 > e) != (b.1 > e) && n < (b.0 - a.0) * (e - a.1) / (b.1 - a.1) + a.0 {
                inside = !inside;
            }
        }
        inside
    }

    /// Where the line from `a` to `b` first enters and last leaves the outline, as shares of
    /// its length.
    pub fn crossing(&self, a: Vec3, b: Vec3) -> Option<(f64, f64)> {
        if a.x.min(b.x) > self.high.0 || a.x.max(b.x) < self.low.0 || a.y.min(b.y) > self.high.1 || a.y.max(b.y) < self.low.1 {
            return None;
        }
        let way = (b.x - a.x, b.y - a.y);
        let (mut first, mut last) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut note = |t: f64| (first, last) = (first.min(t), last.max(t));
        let k = self.outline.len();
        for i in 0..k {
            let (p, q) = (self.outline[i], self.outline[(i + 1) % k]);
            let side = (q.0 - p.0, q.1 - p.1);
            let det = cross(way, side);
            if det.abs() < 1e-12 {
                continue;
            }
            let from = (p.0 - a.x, p.1 - a.y);
            let (t, u) = (cross(from, side) / det, cross(from, way) / det);
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                note(t);
            }
        }
        if self.contains(a.x, a.y) {
            note(0.0);
        }
        if self.contains(b.x, b.y) {
            note(1.0);
        }
        (last > first).then_some((first, last))
    }

    /// Whether the straight line passes through the building.
    pub fn hides(&self, a: Vec3, b: Vec3) -> bool {
        self.crossing(a, b).is_some_and(|(s, t)| {
            let height = |x: f64| -(a.z + (b.z - a.z) * x);
            height(s).min(height(t)) < self.roof
        })
    }

    /// The signal takes the easiest way: over the roof, round either side, or through the walls.
    pub fn loss(&self, a: Vec3, b: Vec3, wavelength: f64, wall_db: f64) -> f64 {
        let Some((s, t)) = self.crossing(a, b) else { return 0.0 };
        let way = (b.x - a.x, b.y - a.y);
        let length = way.0.hypot(way.1);
        if length < 0.1 {
            return if self.hides(a, b) { 2.0 * wall_db } else { 0.0 };
        }
        let over = profile_loss(&[(s * length, self.roof), (t * length, self.roof)], length, -a.z, -b.z, wavelength);
        if !self.hides(a, b) {
            return over;
        }
        // Widest corner on each side of the line.
        let (mut left, mut right) = ((0.0, 0.5), (0.0, 0.5));
        for p in &self.outline {
            let from = (p.0 - a.x, p.1 - a.y);
            let off = cross(way, from) / length;
            let along = ((way.0 * from.0 + way.1 * from.1) / (length * length)).clamp(0.0, 1.0);
            if off > left.0 {
                left = (off, along);
            }
            if -off > right.0 {
                right = (-off, along);
            }
        }
        let round = |(off, along): (f64, f64)| edge_loss(edge_v(off, along * length, (1.0 - along) * length, wavelength));
        over.min(round(left)).min(round(right)).min(2.0 * wall_db)
    }
}

/// Reads GeoJSON outlines, such as OpenStreetMap exports. `ground` gives terrain height.
pub fn from_geojson(text: &str, site: Geo, ground: impl Fn(f64, f64) -> f64, default_height: f64) -> Result<Vec<Building>> {
    let v: Value = serde_json::from_str(text).context("not valid GeoJSON")?;
    let features = v["features"].as_array().context("GeoJSON needs a list called `features`")?;
    let origin = site.offset(Vec3::ZERO);
    let per_deg = 111_318.845_024_53;
    let mut out = vec![];
    for f in features {
        let g = &f["geometry"];
        let polygons: Vec<&Value> = match g["type"].as_str() {
            Some("Polygon") => vec![&g["coordinates"]],
            Some("MultiPolygon") => g["coordinates"].as_array().map(|a| a.iter().collect()).unwrap_or_default(),
            _ => continue,
        };
        // Tags may be numbers or text such as "12 m".
        let number = |k: &str| {
            let p = &f["properties"][k];
            p.as_f64().or_else(|| p.as_str()?.trim_end_matches(|c: char| !c.is_ascii_digit()).trim().parse().ok())
        };
        let height = number("height").or_else(|| number("building:levels").map(|l| l * 3.0)).unwrap_or(default_height);
        for p in polygons {
            // Only the outer edge matters; courtyards are treated as solid.
            let ring = p[0].as_array().context("a polygon has no outline")?;
            let mut outline: Vec<Point> = ring
                .iter()
                .filter_map(|c| {
                    let (lon, lat) = (c[0].as_f64()?, c[1].as_f64()?);
                    let n = (lat - origin.lat_deg) * per_deg;
                    let mid = ((lat + origin.lat_deg) / 2.0).to_radians().cos();
                    Some((n, (lon - origin.lon_deg) * per_deg * mid))
                })
                .collect();
            if outline.len() > 1 && outline.first() == outline.last() {
                outline.pop();
            }
            if outline.len() < 3 {
                continue;
            }
            let k = outline.len() as f64;
            let mid = outline.iter().fold((0.0, 0.0), |m, p| (m.0 + p.0 / k, m.1 + p.1 / k));
            let roof = ground(mid.0, mid.1) + height;
            let mut b = Building::new(outline, roof);
            b.group = f["properties"]["group"].as_u64().map(|g| g as u32);
            out.push(b);
        }
    }
    Ok(out)
}
