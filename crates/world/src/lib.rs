//! Terrain and buildings: what blocks radio, hides satellites, and can be hit.
mod buildings;
mod diffraction;
mod terrain;
pub use buildings::Building;
pub use diffraction::{edge_loss, edge_v, profile_loss};
pub use terrain::Terrain;

use anyhow::{ensure, Context, Result};
use dm_config::Loaded;
use dm_core::geo::Geo;
use dm_core::math::{v3, Vec3};
use dm_core::World;

/// Obstructions beyond this make no practical difference.
const MOST_DB: f64 = 80.0;

pub struct Map {
    site: Geo,
    terrain: Option<Terrain>,
    /// Terrain height at the site origin, above sea level.
    base: f64,
    buildings: Vec<Building>,
    wall_db: f64,
}

/// Nothing in the way, and flat ground.
pub struct Empty;

impl World for Empty {
    fn ground(&self, _: f64, _: f64) -> f64 {
        0.0
    }
    fn obstruction_db(&self, _: Vec3, _: Vec3, _: f64) -> f64 {
        0.0
    }
    fn inside_building(&self, _: Vec3) -> bool {
        false
    }
    fn sky_blocked(&self, _: Vec3, _: Vec3) -> bool {
        false
    }
}

/// `None` when the scenario has no terrain or buildings.
pub fn build(l: &Loaded) -> Result<Option<Map>> {
    let c = &l.scenario.world;
    if c.terrain.is_none() && c.buildings.is_none() && c.boxes.is_empty() {
        return Ok(None);
    }
    let s = &l.scenario.site;
    let site = Geo { lat_deg: s.latitude, lon_deg: s.longitude, alt_m: s.altitude_m };
    let terrain = c.terrain.as_ref().map(|t| Terrain::load(&l.file(t))).transpose()?;
    if let Some(t) = &terrain {
        ensure!(t.covers(s.latitude, s.longitude), "the terrain file does not cover the site ({}, {})", s.latitude, s.longitude);
    }
    let mut m = Map::new(site, terrain, c.wall_loss_db);
    if let Some(b) = &c.buildings {
        let path = l.file(b);
        let text = std::fs::read_to_string(&path)?;
        let list = buildings::from_geojson(&text, site, |n, e| m.ground(n, e), c.default_height_m);
        m.buildings = list.with_context(|| format!("in {}", path.display()))?;
    }
    for b in &c.boxes {
        let (n, e) = (b.size[0] / 2.0, b.size[1] / 2.0);
        let (sin, cos) = b.turn_deg.to_radians().sin_cos();
        let corner = |x: f64, y: f64| (b.centre[0] + x * cos - y * sin, b.centre[1] + x * sin + y * cos);
        let outline = vec![corner(-n, -e), corner(n, -e), corner(n, e), corner(-n, e)];
        m.add(outline, b.height_m);
    }
    Ok(Some(m))
}

impl Map {
    pub fn new(site: Geo, terrain: Option<Terrain>, wall_db: f64) -> Map {
        let base = terrain.as_ref().map_or(0.0, |t| t.height(site.lat_deg, site.lon_deg));
        Map { site, terrain, base, buildings: vec![], wall_db }
    }

    /// `height` is above the ground at the middle of the outline.
    pub fn add(&mut self, outline: Vec<(f64, f64)>, height: f64) {
        let k = outline.len() as f64;
        let mid = outline.iter().fold((0.0, 0.0), |m, p| (m.0 + p.0 / k, m.1 + p.1 / k));
        let roof = self.ground(mid.0, mid.1) + height;
        self.buildings.push(Building::new(outline, roof));
    }

    /// Building outlines as JSON, for drawing: a list of lists of [north, east].
    pub fn outlines_json(&self) -> String {
        let one = |b: &Building| b.outline.iter().map(|(n, e)| format!("[{n:.2},{e:.2}]")).collect::<Vec<_>>().join(",");
        format!("[{}]", self.buildings.iter().map(|b| format!("[{}]", one(b))).collect::<Vec<_>>().join(","))
    }

    pub fn building_count(&self) -> usize {
        self.buildings.len()
    }

    fn terrain_loss(&self, a: Vec3, b: Vec3, wavelength: f64) -> f64 {
        let Some(t) = &self.terrain else { return 0.0 };
        let length = (b.x - a.x).hypot(b.y - a.y);
        if length < 2.0 {
            return 0.0;
        }
        let n = ((length / (t.spacing() / 2.0).max(5.0)).ceil() as usize).clamp(8, 400);
        let points: Vec<(f64, f64)> = (1..n)
            .map(|i| {
                let k = i as f64 / n as f64;
                (k * length, self.ground(a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k))
            })
            .collect();
        profile_loss(&points, length, -a.z, -b.z, wavelength)
    }
}

impl World for Map {
    fn ground(&self, north: f64, east: f64) -> f64 {
        let Some(t) = &self.terrain else { return 0.0 };
        let g = self.site.offset(v3(north, east, 0.0));
        t.height(g.lat_deg, g.lon_deg) - self.base
    }

    fn obstruction_db(&self, a: Vec3, b: Vec3, frequency_hz: f64) -> f64 {
        let wavelength = 299_792_458.0 / frequency_hz;
        let buildings: f64 = self.buildings.iter().map(|x| x.loss(a, b, wavelength, self.wall_db)).sum();
        (buildings + self.terrain_loss(a, b, wavelength)).min(MOST_DB)
    }

    fn inside_building(&self, p: Vec3) -> bool {
        self.buildings.iter().any(|b| -p.z < b.roof - 0.05 && b.contains(p.x, p.y))
    }

    fn sky_blocked(&self, from: Vec3, towards: Vec3) -> bool {
        // Start just above, so that the ground a drone sits on does not count.
        let from = v3(from.x, from.y, from.z - 0.3);
        let rise = -towards.z;
        if rise <= 0.01 {
            return true;
        }
        let top = self.buildings.iter().map(|b| b.roof).fold(f64::MIN, f64::max);
        if top > -from.z {
            let end = from + towards * ((top + from.z) / rise);
            if self.buildings.iter().any(|b| b.hides(from, end)) {
                return true;
            }
        }
        if let Some(t) = &self.terrain {
            let top = t.highest as f64 - self.base;
            let mut d = 5.0;
            while -from.z + d * rise < top && d < 50_000.0 {
                let p = from + towards * d;
                if self.ground(p.x, p.y) > -p.z {
                    return true;
                }
                d *= 1.05;
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const F: f64 = 2.437e9;
    const SITE: Geo = Geo { lat_deg: 51.5, lon_deg: -1.5, alt_m: 100.0 };

    fn town() -> Map {
        let mut m = Map::new(SITE, None, 20.0);
        m.add(vec![(40.0, -30.0), (60.0, -30.0), (60.0, 30.0), (40.0, 30.0)], 20.0);
        m
    }

    #[test]
    fn building_blocks_low_and_clears_high() {
        let m = town();
        let low = m.obstruction_db(v3(0.0, 0.0, -5.0), v3(100.0, 0.0, -5.0), F);
        assert!(low > 20.0, "{low}");
        assert_eq!(m.obstruction_db(v3(0.0, 0.0, -60.0), v3(100.0, 0.0, -60.0), F), 0.0);
        assert_eq!(m.obstruction_db(v3(0.0, 50.0, -5.0), v3(100.0, 50.0, -5.0), F), 0.0);
        assert!(m.inside_building(v3(50.0, 0.0, -5.0)));
        assert!(!m.inside_building(v3(50.0, 0.0, -21.0)) && !m.inside_building(v3(0.0, 0.0, -5.0)));
    }
    #[test]
    fn over_the_roof_matches_theory() {
        // Very wide and thin, so only the roof matters.
        let mut m = Map::new(SITE, None, 100.0);
        m.add(vec![(499.9, -1e5), (500.1, -1e5), (500.1, 1e5), (499.9, 1e5)], 40.0);
        let got = m.obstruction_db(v3(0.0, 0.0, -30.0), v3(1000.0, 0.0, -30.0), F);
        let want = edge_loss(edge_v(10.0, 500.0, 500.0, 299_792_458.0 / F));
        assert!((got - want).abs() < 0.1, "{got} {want}");
    }
    #[test]
    fn same_both_ways() {
        let m = town();
        let (a, b) = (v3(3.0, 7.0, -4.0), v3(97.0, -12.0, -15.0));
        assert!((m.obstruction_db(a, b, F) - m.obstruction_db(b, a, F)).abs() < 1e-6);
    }
    #[test]
    fn ridge_blocks_radio_and_low_satellites() {
        // A ridge 60 m high running east to west, about 1 km north of the site.
        let (rows, cols, step) = (201, 21, 0.0002);
        let north = SITE.lat_deg + 0.02;
        let heights = (0..rows)
            .flat_map(|r| {
                let m = (north - r as f64 * step - SITE.lat_deg) * 111_319.0 - 1000.0;
                std::iter::repeat_n((100.0 + (60.0 - m.abs() * 0.3).max(0.0)) as f32, cols)
            })
            .collect();
        let t = Terrain::new(north, SITE.lon_deg - 0.002, (step, step), (rows, cols), heights, None).unwrap();
        let m = Map::new(SITE, Some(t), 20.0);
        assert!((m.ground(1000.0, 0.0) - 60.0).abs() < 4.0 && m.ground(0.0, 0.0).abs() < 1e-6);
        let across = |h: f64| m.obstruction_db(v3(0.0, 0.0, -h), v3(2000.0, 0.0, -h), F);
        assert!(across(20.0) > 20.0 && across(120.0) == 0.0);
        let up = |deg: f64| v3(deg.to_radians().cos(), 0.0, -deg.to_radians().sin());
        assert!(m.sky_blocked(v3(700.0, 0.0, -1.0), up(5.0)));
        assert!(!m.sky_blocked(v3(700.0, 0.0, -1.0), up(40.0)));
    }
    #[test]
    fn walls_hide_the_sky() {
        let m = town();
        let north = |deg: f64| v3(deg.to_radians().cos(), 0.0, -deg.to_radians().sin());
        assert!(m.sky_blocked(v3(30.0, 0.0, -1.0), north(30.0)));
        assert!(!m.sky_blocked(v3(30.0, 0.0, -1.0), north(80.0)));
        assert!(!m.sky_blocked(v3(30.0, 0.0, -30.0), north(10.0)));
    }
    #[test]
    fn reads_every_file_type() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
        let site = Geo { lat_deg: 51.505, lon_deg: -1.495, alt_m: 0.0 };
        for name in ["hill.tif", "hill.asc", "N51W002.hgt"] {
            let t = Terrain::load(&dir.join(name)).unwrap();
            assert!(t.covers(site.lat_deg, site.lon_deg), "{name}");
            // Test files hold height = 100 + 1000 (lat - 51.5) + 2000 (lon + 1.5).
            let h = t.height(site.lat_deg, site.lon_deg);
            assert!((h - 115.0).abs() < 1.1, "{name}: {h}");
        }
        let text = std::fs::read_to_string(dir.join("house.geojson")).unwrap();
        let b = buildings::from_geojson(&text, SITE, |_, _| 7.0, 6.0).unwrap();
        assert_eq!(b.len(), 2);
        assert!((b[0].roof - 19.0).abs() < 1e-9 && (b[1].roof - 16.0).abs() < 1e-9);
        assert!(b[0].contains(11.0, 7.0) && !b[0].contains(-11.0, 7.0));
    }
}
