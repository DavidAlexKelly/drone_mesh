//! Terrain and buildings: what blocks radio, hides satellites, and can be hit.
mod buildings;
mod diffraction;
mod index;
pub mod make;
pub mod osgb;
pub mod shapefile;
mod terrain;
pub use buildings::Building;
pub use diffraction::{edge_loss, edge_v, profile_loss};
pub use terrain::Terrain;
use index::Index;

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
    index: Index,
    highest_roof: f64,
    wall_db: f64,
    /// Heights above the ground of trees, their loss per metre, and the most they can take.
    trees: Option<Terrain>,
    tree_db: (f64, f64),
    /// Limits the loss behind buildings, as signals also bounce along streets.
    reflections: bool,
}

/// How much more a signal loses on average round corners than in plain sight along a city street:
/// the difference between the two street formulas in 3GPP TR 38.901, table 7.4.1-1.
fn street_excess(distance: f64, ghz: f64) -> f64 {
    let d = distance.max(10.0).log10();
    let seen = 32.4 + 21.0 * d + 20.0 * ghz.log10();
    let hidden = 35.3 * d + 22.4 + 21.3 * ghz.log10();
    (hidden - seen).max(0.0)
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
    if c.terrain.is_none() && c.buildings.is_none() && c.boxes.is_empty() && c.trees.is_none() {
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
        for b in list.with_context(|| format!("in {}", path.display()))? {
            m.put(b);
        }
    }
    m.trees = c.trees.as_ref().map(|t| Terrain::load(&l.file(t))).transpose()?;
    m.tree_db = (c.tree_loss_db_per_m, c.tree_loss_max_db);
    m.reflections = c.street_reflections;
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
        Map { site, terrain, base, buildings: vec![], index: Index::default(), highest_roof: f64::MIN, wall_db, trees: None, tree_db: (0.0, 0.0), reflections: false }
    }

    /// `height` is above the ground at the middle of the outline.
    pub fn add(&mut self, outline: Vec<(f64, f64)>, height: f64) {
        let k = outline.len() as f64;
        let mid = outline.iter().fold((0.0, 0.0), |m, p| (m.0 + p.0 / k, m.1 + p.1 / k));
        let roof = self.ground(mid.0, mid.1) + height;
        self.put(Building::new(outline, roof));
    }

    fn put(&mut self, b: Building) {
        self.highest_roof = self.highest_roof.max(b.roof);
        self.index.add(self.buildings.len(), &b);
        self.buildings.push(b);
    }

    /// Loss from every building on the way. Several can be passed one by one, or all at once by
    /// going over the highest; whichever loses less counts.
    fn building_loss(&self, a: Vec3, b: Vec3, wavelength: f64) -> f64 {
        let (mut sum, mut hit) = (0.0, vec![]);
        let mut groups: Vec<(u32, f64)> = vec![];
        for i in self.index.along(a, b) {
            let x = &self.buildings[i as usize];
            let db = x.loss(a, b, wavelength, self.wall_db);
            if db <= 0.0 {
                continue;
            }
            hit.push(x);
            match x.group {
                None => sum += db,
                Some(g) => match groups.iter_mut().find(|v| v.0 == g) {
                    Some(v) => v.1 = v.1.max(db),
                    None => groups.push((g, db)),
                },
            }
        }
        let sum = sum + groups.iter().map(|g| g.1).sum::<f64>();
        if hit.len() < 2 {
            return sum;
        }
        let length = (b.x - a.x).hypot(b.y - a.y);
        let mut roofs: Vec<(f64, f64)> =
            hit.iter().filter_map(|x| x.crossing(a, b).map(|(s, t)| [(s * length, x.roof), (t * length, x.roof)])).flatten().collect();
        roofs.sort_by(|p, q| p.0.total_cmp(&q.0));
        // Standing inside or on a roof puts an edge at the very end, where bending has no meaning.
        roofs.retain(|r| r.0 > 0.5 && r.0 < length - 0.5);
        if roofs.is_empty() { sum } else { sum.min(profile_loss(&roofs, length, -a.z, -b.z, wavelength)) }
    }

    /// Loss through leaves, from ITU-R P.833: steep at first, then levelling off.
    fn tree_loss(&self, a: Vec3, b: Vec3) -> f64 {
        let Some(t) = &self.trees else { return 0.0 };
        let length = (b - a).norm();
        // Skip the part of the line that is above every tree.
        let n = (length / 2.0).ceil().clamp(1.0, 2000.0);
        let mut through = 0.0;
        for i in 0..n as usize {
            let p = a + (b - a) * ((i as f64 + 0.5) / n);
            let g = self.site.offset(v3(p.x, p.y, 0.0));
            if !t.covers(g.lat_deg, g.lon_deg) {
                continue;
            }
            let h = t.height(g.lat_deg, g.lon_deg);
            if h > 2.0 && -p.z - self.ground(p.x, p.y) < h {
                through += length / n;
            }
        }
        let (per_m, most) = self.tree_db;
        if most <= 0.0 { 0.0 } else { most * (1.0 - (-through * per_m / most).exp()) }
    }

    /// Everything a viewer needs to draw the site.
    pub fn drawing_json(&self) -> String {
        let mut reach = 200.0f64;
        for b in &self.buildings {
            reach = reach.max(b.low.0.abs()).max(b.high.0.abs()).max(b.low.1.abs()).max(b.high.1.abs());
        }
        let reach = if self.trees.is_some() || self.terrain.is_some() { reach.max(500.0) } else { reach }.min(5000.0);
        let grid = |n: usize, f: &dyn Fn(f64, f64) -> f64| {
            let at = |i: usize| -reach + 2.0 * reach * i as f64 / (n - 1) as f64;
            let v: Vec<String> = (0..n * n).map(|i| format!("{:.1}", f(at(i / n), at(i % n)))).collect();
            format!("{{\"n\":{n},\"v\":[{}]}}", v.join(","))
        };
        let ground = if self.terrain.is_some() { grid(161, &|n, e| self.ground(n, e)) } else { "null".into() };
        let trees = match &self.trees {
            Some(t) => grid(201, &|n, e| {
                let g = self.site.offset(v3(n, e, 0.0));
                if t.covers(g.lat_deg, g.lon_deg) { t.height(g.lat_deg, g.lon_deg) } else { 0.0 }
            }),
            None => "null".into(),
        };
        let one = |b: &Building| {
            let base = b.outline.iter().map(|p| self.ground(p.0, p.1)).fold(f64::INFINITY, f64::min);
            format!("{{\"o\":[{}],\"b\":{base:.1},\"r\":{:.1}}}", b.outline.iter().map(|(n, e)| format!("[{n:.1},{e:.1}]")).collect::<Vec<_>>().join(","), b.roof)
        };
        let buildings: Vec<String> = self.buildings.iter().map(one).collect();
        format!("{{\"reach\":{reach:.0},\"ground\":{ground},\"trees\":{trees},\"buildings\":[{}]}}", buildings.join(","))
    }

    /// Height of the roof or ground at a point, above the site origin.
    pub fn top(&self, n: f64, e: f64) -> f64 {
        self.index.at(n, e).iter().map(|i| &self.buildings[*i as usize]).filter(|b| b.contains(n, e)).map(|b| b.roof).fold(self.ground(n, e), f64::max)
    }

    /// The first point where a straight flight meets a building or the ground, in metres north
    /// and east, with what it hits.
    pub fn first_hit(&self, a: Vec3, b: Vec3) -> Option<(f64, f64, &'static str)> {
        let n = ((b - a).norm() / 1.0).ceil().max(1.0);
        (0..=n as usize).map(|i| a + (b - a) * (i as f64 / n)).find_map(|p| {
            let what = if self.inside_building(p) {
                "a building"
            } else if -p.z < self.ground(p.x, p.y) - 0.5 {
                "the ground"
            } else {
                return None;
            };
            Some((p.x, p.y, what))
        })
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
        let mut buildings = self.building_loss(a, b, wavelength);
        if self.reflections && buildings > 0.0 {
            buildings = buildings.min(street_excess((b - a).norm(), frequency_hz / 1e9));
        }
        (buildings + self.tree_loss(a, b) + self.terrain_loss(a, b, wavelength)).min(MOST_DB)
    }

    fn inside_building(&self, p: Vec3) -> bool {
        self.index.at(p.x, p.y).iter().map(|i| &self.buildings[*i as usize]).any(|b| -p.z < b.roof - 0.05 && b.contains(p.x, p.y))
    }

    fn sky_blocked(&self, from: Vec3, towards: Vec3) -> bool {
        // Start just above, so that the ground a drone sits on does not count.
        let from = v3(from.x, from.y, from.z - 0.3);
        let rise = -towards.z;
        if rise <= 0.01 {
            return true;
        }
        let top = self.highest_roof;
        if top > -from.z {
            let end = from + towards * ((top + from.z) / rise);
            if self.index.along(from, end).iter().any(|i| self.buildings[*i as usize].hides(from, end)) {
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
    fn index_misses_nothing() {
        // The same losses as checking every building, over a random town.
        let mut rng = dm_core::rng::Rng::new(3, 1);
        let mut m = Map::new(SITE, None, 20.0);
        let mut r = |a: f64, b: f64| a + (b - a) * rng.uniform();
        for _ in 0..300 {
            let (n, e, w, d) = (r(-400.0, 400.0), r(-400.0, 400.0), r(5.0, 60.0), r(5.0, 60.0));
            m.add(vec![(n, e), (n + d, e), (n + d, e + w), (n, e + w)], r(5.0, 80.0));
        }
        for _ in 0..500 {
            let (a, b) = (v3(r(-500.0, 500.0), r(-500.0, 500.0), -r(1.0, 90.0)), v3(r(-500.0, 500.0), r(-500.0, 500.0), -r(1.0, 90.0)));
            let slow: Vec<u32> = (0..300).filter(|i| m.buildings[*i as usize].crossing(a, b).is_some()).collect();
            let fast: Vec<u32> = m.index.along(a, b).into_iter().filter(|i| m.buildings[*i as usize].crossing(a, b).is_some()).collect();
            assert_eq!(slow, fast);
            let inside = m.buildings.iter().any(|x| -a.z < x.roof - 0.05 && x.contains(a.x, a.y));
            assert_eq!(inside, m.inside_building(a));
        }
    }
    #[test]
    fn many_roofs_are_passed_together() {
        // Ten equal blocks in a row cost far less than ten times one, because the signal stays up.
        let mut m = Map::new(SITE, None, 100.0);
        for i in 0..10 {
            let n = 100.0 + 80.0 * i as f64;
            m.add(vec![(n, -1e4), (n + 20.0, -1e4), (n + 20.0, 1e4), (n, 1e4)], 30.0);
        }
        let row = m.obstruction_db(v3(0.0, 0.0, -25.0), v3(1000.0, 0.0, -25.0), F);
        assert!((10.0..45.0).contains(&row), "{row}");
        m.reflections = true;
        let street = m.obstruction_db(v3(0.0, 0.0, -2.0), v3(1000.0, 0.0, -2.0), F);
        assert!((street - street_excess(1000.0, 2.437)).abs() < 1e-9 && (30.0..36.0).contains(&street), "{street}");
    }
    #[test]
    fn trees_weaken_but_do_not_stop() {
        let mut m = Map::new(SITE, None, 20.0);
        let flat = vec![15.0; 21 * 21];
        m.trees = Some(Terrain::new(SITE.lat_deg + 0.001, SITE.lon_deg - 0.001, (0.0001, 0.0001), (21, 21), flat, None).unwrap());
        m.tree_db = (0.35, 36.0);
        let through = |len: f64, h: f64| m.obstruction_db(v3(0.0, 0.0, -h), v3(len, 0.0, -h), F);
        let want = 36.0 * (1.0 - (-50.0f64 * 0.35 / 36.0).exp());
        assert!((through(50.0, 5.0) - want).abs() < 1e-6);
        assert_eq!(through(50.0, 20.0), 0.0);
        assert!(m.first_hit(v3(0.0, 0.0, -5.0), v3(50.0, 0.0, -5.0)).is_none());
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
