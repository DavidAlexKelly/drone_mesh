//! Makes a small map of one site from survey data on the British National Grid: ground heights,
//! surface heights (which include roofs and trees) and building outlines.
use crate::osgb;
use crate::terrain::{flat_raster, Raster};
use anyhow::{ensure, Result};
use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::Path;

/// Spacing of the finished terrain and tree grids.
const GRID_M: f64 = 2.0;
/// Lower things are cars, walls and bushes.
const LOWEST_TREE_M: f64 = 2.5;
/// No tree is this tall, so it must be a building newer than the outlines.
const TALLEST_TREE_M: f64 = 35.0;
/// A roof is treated as flat if most of it is within this range.
const FLAT_M: f64 = 6.0;
const SMALLEST_PART_M2: usize = 40;

type Point = (f64, f64); // east, north

#[derive(Debug, Default, PartialEq)]
pub struct Made {
    pub latitude: f64,
    pub longitude: f64,
    pub altitude_m: f64,
    pub buildings: usize,
    pub parts: usize,
    pub tallest_m: f64,
    pub tree_share: f64,
}

/// One flat-roofed piece. Pieces of the same building share a group.
struct Part {
    group: usize,
    outline: Vec<Point>,
    height: f64,
    top: f64,
}

/// A set of 1 m squares, by column and row.
struct Cells {
    list: Vec<(i32, i32)>,
}

struct Site<'a> {
    ground: &'a Raster,
    surface: &'a Raster,
}

impl Site<'_> {
    fn above(&self, e: f64, n: f64) -> Option<f64> {
        Some(self.surface.nearest(e, n)? - self.ground.nearest(e, n)?)
    }
}

fn inside(ring: &[Point], e: f64, n: f64) -> bool {
    let k = ring.len();
    (0..k).filter(|&i| {
        let (a, b) = (ring[i], ring[(i + 1) % k]);
        (a.1 > n) != (b.1 > n) && e < (b.0 - a.0) * (n - a.1) / (b.1 - a.1) + a.0
    }).count() % 2 == 1
}

fn cells_in(ring: &[Point]) -> Cells {
    let fold = |f: fn(f64, f64) -> f64, s: f64| ring.iter().fold((s, s), |m, p| (f(m.0, p.0), f(m.1, p.1)));
    let (low, high) = (fold(f64::min, f64::INFINITY), fold(f64::max, f64::NEG_INFINITY));
    let mut list = vec![];
    for r in low.1.floor() as i32..=high.1.ceil() as i32 {
        for c in low.0.floor() as i32..=high.0.ceil() as i32 {
            if inside(ring, c as f64 + 0.5, r as f64 + 0.5) {
                list.push((c, r));
            }
        }
    }
    Cells { list }
}

fn share(sorted: &[f64], p: f64) -> f64 {
    sorted[((sorted.len() - 1) as f64 * p).round() as usize]
}

/// The height that best divides low from high (Otsu's method).
fn divide(sorted: &[f64]) -> f64 {
    let total: f64 = sorted.iter().sum();
    let n = sorted.len() as f64;
    let (mut sum, mut best) = (0.0, (f64::MIN, sorted[0]));
    for i in 0..sorted.len() - 1 {
        sum += sorted[i];
        let k = (i + 1) as f64;
        let gap = sum / k - (total - sum) / (n - k);
        let score = k * (n - k) * gap * gap;
        if score > best.0 {
            best = (score, (sorted[i] + sorted[i + 1]) / 2.0);
        }
    }
    best.1
}

/// Joined-up groups of squares.
fn islands(cells: &[(i32, i32)]) -> Vec<Vec<(i32, i32)>> {
    let mut left: std::collections::BTreeSet<(i32, i32)> = cells.iter().copied().collect();
    let mut out = vec![];
    while let Some(first) = left.pop_first() {
        let (mut group, mut todo) = (vec![], vec![first]);
        while let Some((c, r)) = todo.pop() {
            group.push((c, r));
            for next in [(c + 1, r), (c - 1, r), (c, r + 1), (c, r - 1)] {
                if left.remove(&next) {
                    todo.push(next);
                }
            }
        }
        out.push(group);
    }
    out
}

/// The longest edge round a joined-up group of squares, simplified.
fn trace(cells: &[(i32, i32)]) -> Vec<Point> {
    let have: std::collections::HashSet<(i32, i32)> = cells.iter().copied().collect();
    // Every side facing outwards, running with the inside on its left.
    let mut next: HashMap<(i32, i32), Vec<(i32, i32)>> = HashMap::new();
    let mut sides = 0;
    for &(c, r) in cells {
        for (gone, a, b) in [
            ((c, r - 1), (c, r), (c + 1, r)),
            ((c + 1, r), (c + 1, r), (c + 1, r + 1)),
            ((c, r + 1), (c + 1, r + 1), (c, r + 1)),
            ((c - 1, r), (c, r + 1), (c, r)),
        ] {
            if !have.contains(&gone) {
                next.entry(a).or_default().push(b);
                sides += 1;
            }
        }
    }
    let mut best: Vec<(i32, i32)> = vec![];
    // The lowest, left-most corner is always on the outer edge.
    let start = *next.keys().min_by_key(|p| (p.1, p.0)).unwrap();
    let mut at = start;
    for _ in 0..sides {
        best.push(at);
        let ways = next.get_mut(&at).unwrap();
        // Where two squares meet at a corner, turn right to stay on the same one.
        let pick = if ways.len() > 1 && best.len() > 1 {
            let from = best[best.len() - 2];
            let d = (at.0 - from.0, at.1 - from.1);
            ways.iter().position(|w| (d.0 * (w.1 - at.1) - d.1 * (w.0 - at.0)) > 0).unwrap_or(0)
        } else {
            0
        };
        at = ways.swap_remove(pick);
        if at == start {
            break;
        }
    }
    let ring: Vec<Point> = best.iter().map(|p| (p.0 as f64, p.1 as f64)).collect();
    // Simplify each half between two far corners.
    let far = (0..ring.len()).max_by(|&a, &b| {
        let d = |i: usize| (ring[i].0 - ring[0].0).hypot(ring[i].1 - ring[0].1);
        d(a).total_cmp(&d(b))
    });
    let far = far.unwrap();
    let mut out = simplify(&ring[..=far], 1.2);
    out.pop();
    let mut second = ring[far..].to_vec();
    second.push(ring[0]);
    let mut second = simplify(&second, 1.2);
    second.pop();
    out.extend(second);
    out
}

/// Douglas-Peucker: drops points that are within `slack` of the line through their neighbours.
fn simplify(p: &[Point], slack: f64) -> Vec<Point> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let (a, b) = (p[0], p[p.len() - 1]);
    let length = (b.0 - a.0).hypot(b.1 - a.1);
    let off = |q: Point| {
        if length < 1e-9 { (q.0 - a.0).hypot(q.1 - a.1) } else { ((b.0 - a.0) * (q.1 - a.1) - (b.1 - a.1) * (q.0 - a.0)).abs() / length }
    };
    let (i, worst) = (1..p.len() - 1).map(|i| (i, off(p[i]))).max_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
    if worst <= slack {
        return vec![a, b];
    }
    let mut out = simplify(&p[..=i], slack);
    out.pop();
    out.extend(simplify(&p[i..], slack));
    out
}

/// Splits a building into flat-roofed pieces, such as a tower standing on a wide base.
fn pieces(site: &Site, group: usize, outline: Vec<Point>, cells: Vec<(i32, i32)>, depth: usize, out: &mut Vec<Part>) {
    let at = |c: &(i32, i32)| site.above(c.0 as f64 + 0.5, c.1 as f64 + 0.5);
    let mut h: Vec<f64> = cells.iter().filter_map(at).collect();
    if h.len() < 4 || outline.len() < 3 {
        return;
    }
    h.sort_by(f64::total_cmp);
    let top = h[h.len() - 1];
    // Surveys catch the ground at a building's edges, so its lowest squares are not its roof.
    if share(&h, 0.9) - share(&h, 0.25) <= FLAT_M || depth == 0 || h.len() < 2 * SMALLEST_PART_M2 {
        out.push(Part { group, outline, height: share(&h, 0.7), top });
        return;
    }
    let cut = divide(&h);
    let (low, high): (Vec<_>, Vec<_>) = cells.into_iter().partition(|c| at(c).is_none_or(|x| x <= cut));
    let tall: Vec<_> = islands(&high).into_iter().filter(|i| i.len() >= SMALLEST_PART_M2).collect();
    let mut rest: Vec<f64> = low.iter().filter_map(at).collect();
    rest.sort_by(f64::total_cmp);
    if tall.is_empty() || rest.is_empty() {
        out.push(Part { group, outline, height: share(&h, 0.7), top });
        return;
    }
    let base = share(&rest, 0.7);
    if base >= 2.0 {
        out.push(Part { group, outline, height: base, top: rest[rest.len() - 1] });
    }
    for island in tall {
        pieces(site, group, trace(&island), island, depth - 1, out);
    }
}

fn write_grid(path: &Path, south: f64, west: f64, step: f64, rows: usize, cols: usize, value: impl Fn(f64, f64) -> f64) -> Result<()> {
    let mut t = format!("ncols {cols}\nnrows {rows}\nxllcenter {west:.8}\nyllcenter {south:.8}\ncellsize {step:.10}\nNODATA_value -9999\n");
    for r in (0..rows).rev() {
        for c in 0..cols {
            let (e, n) = osgb::from_lat_lon(south + r as f64 * step, west + c as f64 * step);
            let v = value(e, n);
            write!(t, "{}{}", if c > 0 { " " } else { "" }, if v == 0.0 { "0".into() } else { format!("{v:.1}") })?;
        }
        t.push('\n');
    }
    std::fs::write(path, t)?;
    Ok(())
}

/// `centre` is the site's easting and northing. Files go in `out`.
pub fn make(ground: &[std::path::PathBuf], surface: &[std::path::PathBuf], outlines: &[Vec<Point>], centre: Point, size: f64, out: &Path) -> Result<Made> {
    let half = size / 2.0;
    let (low, high) = ((centre.0 - half, centre.1 - half), (centre.0 + half, centre.1 + half));
    let ground = flat_raster(ground, low, high)?;
    let surface = flat_raster(surface, low, high)?;
    ensure!(ground.found > 0.9, "the ground heights cover only {:.0}% of the site", ground.found * 100.0);
    ensure!(surface.found > 0.5, "the surface heights cover only {:.0}% of the site", surface.found * 100.0);
    let site = Site { ground: &ground, surface: &surface };

    let mut parts = vec![];
    let (cols, rows) = (size as usize, size as usize);
    let mut covered = vec![false; cols * rows];
    let slot = |c: i32, r: i32| {
        let (x, y) = (c as f64 - low.0, r as f64 - low.1);
        (x >= 0.0 && y >= 0.0 && (x as usize) < cols && (y as usize) < rows).then(|| y as usize * cols + x as usize)
    };
    let mut count = 0;
    for ring in outlines {
        let cells = cells_in(ring);
        for &(c, r) in &cells.list {
            // One square wider, so that a building's edge is not taken for a hedge.
            for (dc, dr) in [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)] {
                if let Some(i) = slot(c + dc, r + dr) {
                    covered[i] = true;
                }
            }
        }
        let before = parts.len();
        pieces(&site, count, ring.clone(), cells.list, 4, &mut parts);
        count += (parts.len() > before) as usize;
    }
    // Tall things outside every outline are newer buildings.
    let mut extra = vec![];
    for r in 0..rows {
        for c in 0..cols {
            let (e, n) = (low.0 + c as f64 + 0.5, low.1 + r as f64 + 0.5);
            if !covered[r * cols + c] && site.above(e, n).is_some_and(|h| h > TALLEST_TREE_M) {
                extra.push((e.floor() as i32, n.floor() as i32));
            }
        }
    }
    for island in islands(&extra).into_iter().filter(|i| i.len() >= 2 * SMALLEST_PART_M2) {
        for &(c, r) in &island {
            if let Some(i) = slot(c, r) {
                covered[i] = true;
            }
        }
        let before = parts.len();
        pieces(&site, count, trace(&island), island, 3, &mut parts);
        count += (parts.len() > before) as usize;
    }

    std::fs::create_dir_all(out)?;
    let (lat, lon) = osgb::to_lat_lon(centre.0, centre.1);
    let step = GRID_M / 111_320.0;
    let r = (size / GRID_M) as usize + 1;
    let c = (size / (GRID_M * lat.to_radians().cos())) as usize + 1;
    let (south, west) = (lat - (r / 2) as f64 * step, lon - (c / 2) as f64 * step);
    write_grid(&out.join("terrain.asc"), south, west, step, r, c, |e, n| ground.smooth(e, n))?;
    let trees = std::cell::Cell::new(0usize);
    write_grid(&out.join("trees.asc"), south, west, step, r, c, |e, n| {
        let Some(i) = slot(e.floor() as i32, n.floor() as i32) else { return 0.0 };
        let h = if covered[i] { 0.0 } else { site.above(e, n).unwrap_or(0.0) };
        if !(LOWEST_TREE_M..=TALLEST_TREE_M).contains(&h) {
            return 0.0;
        }
        trees.set(trees.get() + 1);
        h
    })?;
    let mut t = String::from("{\"type\":\"FeatureCollection\",\"features\":[\n");
    for (i, p) in parts.iter().enumerate() {
        let ring: Vec<String> = p
            .outline
            .iter()
            .chain(std::iter::once(&p.outline[0]))
            .map(|q| osgb::to_lat_lon(q.0, q.1))
            .map(|(a, o)| format!("[{o:.8},{a:.8}]"))
            .collect();
        writeln!(
            t,
            "{}{{\"type\":\"Feature\",\"properties\":{{\"height\":{:.1},\"top\":{:.1},\"group\":{}}},\"geometry\":{{\"type\":\"Polygon\",\"coordinates\":[[{}]]}}}}",
            if i > 0 { "," } else { "" },
            p.height,
            p.top,
            p.group,
            ring.join(",")
        )?;
    }
    t.push_str("]}\n");
    std::fs::write(out.join("buildings.geojson"), t)?;
    Ok(Made {
        latitude: lat,
        longitude: lon,
        altitude_m: ground.smooth(centre.0, centre.1),
        buildings: count,
        parts: parts.len(),
        tallest_m: parts.iter().map(|p| p.height).fold(0.0, f64::max),
        tree_share: trees.get() as f64 / (r * c) as f64,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn invented_town() {
        // From scripts/practice_town.py: a plain block, a tower on a wide base, a tower missing from
        // the outlines, and a round wood.
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/town");
        let out = std::env::temp_dir().join(format!("dm-town-{}", std::process::id()));
        let c = (537_548.0, 180_306.0);
        let outlines = crate::shapefile::polygons(&data.join("TQ_Building.shp"), (c.0 - 150.0, c.1 - 150.0), (c.0 + 150.0, c.1 + 150.0)).unwrap();
        assert_eq!(outlines.len(), 2);
        let m = make(&[data.join("ground.tif")], &[data.join("surface.tif")], &outlines, c, 300.0, &out).unwrap();
        assert_eq!((m.buildings, m.parts), (3, 4));
        assert!((m.tallest_m - 90.0).abs() < 0.1 && (m.altitude_m - 8.0).abs() < 0.1, "{m:?}");
        let wood = std::f64::consts::PI * 25.0 * 25.0 / 90_000.0;
        assert!((m.tree_share - wood).abs() < 0.004, "{}", m.tree_share);

        // Read back the way a scenario would.
        let site = dm_core::geo::Geo { lat_deg: m.latitude, lon_deg: m.longitude, alt_m: m.altitude_m };
        let text = std::fs::read_to_string(out.join("buildings.geojson")).unwrap();
        let list = crate::buildings::from_geojson(&text, site, |_, _| 0.0, 6.0).unwrap();
        let mut roofs: Vec<f64> = list.iter().map(|b| b.roof).collect();
        roofs.sort_by(f64::total_cmp);
        for (got, want) in roofs.iter().zip([10.0, 12.0, 80.0, 90.0]) {
            assert!((got - want).abs() < 0.2, "{roofs:?}");
        }
        // The plain block stands 40 to 70 m east and 20 m south to 20 m north.
        let block = list.iter().find(|b| (b.roof - 12.0).abs() < 0.2).unwrap();
        for (n, e, inside) in [(0.0, 55.0, true), (18.0, 42.0, true), (0.0, 38.0, false), (22.5, 55.0, false), (-18.0, 68.0, true)] {
            assert_eq!(block.contains(n, e), inside, "{n} {e}");
        }
        let tower = list.iter().find(|b| (b.roof - 80.0).abs() < 0.2).unwrap();
        let base = list.iter().find(|b| (b.roof - 10.0).abs() < 0.2).unwrap();
        assert!(tower.group == base.group && tower.contains(-5.0, -70.0) && !tower.contains(-5.0, -55.0) && base.contains(-5.0, -55.0));
        let trees = crate::Terrain::load(&out.join("trees.asc")).unwrap();
        let at = |n: f64, e: f64| { let g = site.offset(dm_core::math::v3(n, e, 0.0)); trees.height(g.lat_deg, g.lon_deg) };
        assert!((at(70.0, 60.0) - 14.0).abs() < 0.2 && at(70.0, 90.0) == 0.0);
        std::fs::remove_dir_all(out).unwrap();
    }
}
