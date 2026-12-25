//! Ground heights from common elevation files.
use anyhow::{bail, ensure, Context, Result};
use std::path::Path;

/// Heights on a latitude and longitude grid. Row 0 is the northern edge.
pub struct Terrain {
    north: f64,
    west: f64,
    step_lat: f64,
    step_lon: f64,
    rows: usize,
    cols: usize,
    heights: Vec<f32>,
    pub lowest: f32,
    pub highest: f32,
}

impl Terrain {
    pub fn load(path: &Path) -> Result<Terrain> {
        let kind = path.extension().unwrap_or_default().to_string_lossy().to_lowercase();
        match kind.as_str() {
            "hgt" => hgt(path),
            "asc" => ascii(&std::fs::read_to_string(path)?),
            "tif" | "tiff" => geotiff(path),
            _ => bail!("use a .tif, .hgt or .asc elevation file"),
        }
        .with_context(|| format!("in {}", path.display()))
    }

    /// `north` and `west` are the centre of the first height.
    pub fn new(north: f64, west: f64, step: (f64, f64), size: (usize, usize), mut heights: Vec<f32>, missing: Option<f32>) -> Result<Terrain> {
        let (rows, cols) = size;
        ensure!(rows >= 2 && cols >= 2 && heights.len() == rows * cols, "expected {rows} x {cols} heights, found {}", heights.len());
        ensure!(step.0 > 0.0 && step.1 > 0.0, "the grid spacing must be above 0");
        let real = |h: f32| h.is_finite() && Some(h) != missing && h > -1000.0;
        let (mut lowest, mut highest) = (f32::MAX, f32::MIN);
        for &h in heights.iter().filter(|h| real(**h)) {
            (lowest, highest) = (lowest.min(h), highest.max(h));
        }
        ensure!(lowest <= highest, "the file holds no heights");
        // Gaps, usually sea, become the lowest height.
        heights.iter_mut().filter(|h| !real(**h)).for_each(|h| *h = lowest);
        Ok(Terrain { north, west, step_lat: step.0, step_lon: step.1, rows, cols, heights, lowest, highest })
    }

    pub fn covers(&self, lat: f64, lon: f64) -> bool {
        let (r, c) = ((self.north - lat) / self.step_lat, (lon - self.west) / self.step_lon);
        r >= -0.5 && c >= -0.5 && r <= self.rows as f64 - 0.5 && c <= self.cols as f64 - 0.5
    }

    /// Smoothly interpolated. Beyond the edge, the edge's height continues.
    pub fn height(&self, lat: f64, lon: f64) -> f64 {
        let r = ((self.north - lat) / self.step_lat).clamp(0.0, (self.rows - 1) as f64);
        let c = ((lon - self.west) / self.step_lon).clamp(0.0, (self.cols - 1) as f64);
        let (r0, c0) = ((r as usize).min(self.rows - 2), (c as usize).min(self.cols - 2));
        let (fr, fc) = (r - r0 as f64, c - c0 as f64);
        let h = |i: usize, j: usize| self.heights[(r0 + i) * self.cols + c0 + j] as f64;
        (h(0, 0) * (1.0 - fc) + h(0, 1) * fc) * (1.0 - fr) + (h(1, 0) * (1.0 - fc) + h(1, 1) * fc) * fr
    }

    /// Distance between heights, in metres.
    pub fn spacing(&self) -> f64 {
        self.step_lat * 111_000.0
    }
}

/// SRTM tiles, named by their south-west corner, such as N51W002.hgt.
fn hgt(path: &Path) -> Result<Terrain> {
    let name = path.file_stem().unwrap_or_default().to_string_lossy().to_uppercase();
    let part = |a: usize, b: usize, plus: &str, minus: &str| -> Option<f64> {
        let v: f64 = name.get(a + 1..b)?.parse().ok()?;
        match name.get(a..a + 1)? {
            x if x == plus => Some(v),
            x if x == minus => Some(-v),
            _ => None,
        }
    };
    let (Some(south), Some(west)) = (part(0, 3, "N", "S"), part(3, 7, "E", "W")) else {
        bail!("the file name should give its corner, like N51W002.hgt");
    };
    let raw = std::fs::read(path)?;
    let n = ((raw.len() / 2) as f64).sqrt() as usize;
    ensure!(n >= 2 && n * n * 2 == raw.len(), "not a square height tile");
    let heights = raw.chunks_exact(2).map(|b| i16::from_be_bytes([b[0], b[1]]) as f32).collect();
    let step = 1.0 / (n - 1) as f64;
    Terrain::new(south + 1.0, west, (step, step), (n, n), heights, Some(-32768.0))
}

fn ascii(text: &str) -> Result<Terrain> {
    let mut words = text.split_whitespace().peekable();
    let mut head = std::collections::HashMap::new();
    while words.peek().is_some_and(|w| w.starts_with(|c: char| c.is_ascii_alphabetic())) {
        let key = words.next().unwrap().to_lowercase();
        head.insert(key, words.next().context("short header")?.parse::<f64>()?);
    }
    let get = |k: &str| head.get(k).copied();
    let (rows, cols) = (get("nrows").context("nrows is missing")? as usize, get("ncols").context("ncols is missing")? as usize);
    let step = get("cellsize").context("cellsize is missing")?;
    let edge = |corner, centre| get(centre).or(get(corner).map(|v| v + step / 2.0));
    let west = edge("xllcorner", "xllcenter").context("xllcorner is missing")?;
    let south = edge("yllcorner", "yllcenter").context("yllcorner is missing")?;
    ensure!(west.abs() <= 180.0 && south.abs() <= 90.0 && step < 1.0, "the grid must use degrees of latitude and longitude");
    let heights = words.map(|w| w.parse::<f32>()).collect::<Result<Vec<_>, _>>()?;
    Terrain::new(south + step * (rows - 1) as f64, west, (step, step), (rows, cols), heights, get("nodata_value").map(|v| v as f32))
}

/// Heights on a flat metric grid, cut to one site. Row 0 is the southern edge.
pub struct Raster {
    low: (f64, f64),
    step: f64,
    rows: usize,
    cols: usize,
    /// NaN where unknown.
    heights: Vec<f32>,
    /// Share of the site with a height.
    pub found: f64,
    lowest: f64,
}

impl Raster {
    pub fn nearest(&self, e: f64, n: f64) -> Option<f64> {
        let (c, r) = (((e - self.low.0) / self.step).floor(), ((n - self.low.1) / self.step).floor());
        if c < 0.0 || r < 0.0 || c as usize >= self.cols || r as usize >= self.rows {
            return None;
        }
        Some(self.heights[r as usize * self.cols + c as usize] as f64).filter(|h| h.is_finite())
    }

    /// The average of the square metres round a point. Unknown areas, mostly water, take the
    /// lowest height, and points outside take the nearest edge.
    pub fn smooth(&self, e: f64, n: f64) -> f64 {
        let hold = |v: f64, low: f64, k: usize| v.clamp(low + 0.5 * self.step, low + (k as f64 - 0.5) * self.step);
        let (e, n) = (hold(e, self.low.0, self.cols), hold(n, self.low.1, self.rows));
        let near: Vec<f64> = [(0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)].iter().filter_map(|d| self.nearest(e + d.0, n + d.1)).collect();
        if near.is_empty() { self.lowest } else { near.iter().sum::<f64>() / near.len() as f64 }
    }
}

/// Joins GeoTIFFs on a flat metric grid, such as Environment Agency LiDAR, over one site.
pub fn flat_raster(files: &[std::path::PathBuf], low: (f64, f64), high: (f64, f64)) -> Result<Raster> {
    let mut out: Option<Raster> = None;
    for f in files {
        let t = read_tiff(f).with_context(|| format!("in {}", f.display()))?;
        ensure!(t.step.0 > 0.2 && t.west > 1000.0, "{} is not on a grid in metres", f.display());
        let step = t.step.0;
        let o = out.get_or_insert_with(|| {
            let (rows, cols) = (((high.1 - low.1) / step).round() as usize, ((high.0 - low.0) / step).round() as usize);
            Raster { low, step, rows, cols, heights: vec![f32::NAN; rows * cols], found: 0.0, lowest: 0.0 }
        });
        ensure!((o.step - step).abs() < 1e-6, "the height files have different spacings");
        for r in 0..o.rows {
            let n = low.1 + (r as f64 + 0.5) * step;
            let from = ((t.north - n) / t.step.1).round();
            if from < 0.0 || from as usize >= t.rows {
                continue;
            }
            for c in 0..o.cols {
                let e = low.0 + (c as f64 + 0.5) * step;
                let col = ((e - t.west) / t.step.0).round();
                if col < 0.0 || col as usize >= t.cols {
                    continue;
                }
                let h = t.heights[from as usize * t.cols + col as usize];
                if h.is_finite() && Some(h) != t.missing && (-100.0..2000.0).contains(&h) {
                    o.heights[r * o.cols + c] = h;
                }
            }
        }
    }
    let mut o = out.context("no height files were given")?;
    let known: Vec<f32> = o.heights.iter().copied().filter(|h| h.is_finite()).collect();
    o.found = known.len() as f64 / o.heights.len() as f64;
    o.lowest = known.iter().copied().fold(f32::INFINITY, f32::min) as f64;
    Ok(o)
}

struct Tiff {
    /// Middle of the first square.
    north: f64,
    west: f64,
    step: (f64, f64),
    rows: usize,
    cols: usize,
    heights: Vec<f32>,
    missing: Option<f32>,
    /// 1 for a flat projection, 2 for latitude and longitude.
    model: Option<u32>,
}

/// GeoTIFF in latitude and longitude, such as Copernicus GLO-30.
fn geotiff(path: &Path) -> Result<Terrain> {
    let t = read_tiff(path)?;
    ensure!(t.model.is_none_or(|v| v == 2), "the map must be in latitude and longitude (EPSG:4326), not a flat projection. For British grid files, use `dronemesh map build`");
    Terrain::new(t.north, t.west, (t.step.1, t.step.0), (t.rows, t.cols), t.heights, t.missing)
}

fn read_tiff(path: &Path) -> Result<Tiff> {
    use tiff::decoder::{Decoder, DecodingResult, Limits};
    use tiff::tags::Tag;
    let mut d = Decoder::new(std::io::BufReader::new(std::fs::File::open(path)?))?.with_limits(Limits::unlimited());
    let (cols, rows) = d.dimensions()?;
    // Either a scale and one known point, or a full matrix.
    let (scale, tie) = match d.get_tag_f64_vec(Tag::ModelTransformationTag) {
        Ok(m) if m.len() >= 8 => (vec![m[0], -m[5]], vec![0.0, 0.0, 0.0, m[3], m[7], 0.0]),
        _ => (
            d.get_tag_f64_vec(Tag::ModelPixelScaleTag).context("the file has no map position")?,
            d.get_tag_f64_vec(Tag::ModelTiepointTag).context("the file has no map position")?,
        ),
    };
    ensure!(scale.len() >= 2 && tie.len() >= 6, "the file's map position is incomplete");
    let keys = d.get_tag_u32_vec(Tag::GeoKeyDirectoryTag).unwrap_or_default();
    let key = |id: u32| keys.chunks_exact(4).skip(1).find(|k| k[0] == id && k[1] == 0).map(|k| k[3]);
    let missing = d.get_tag_ascii_string(Tag::GdalNodata).ok().and_then(|s| s.trim_matches(['\0', ' ']).parse().ok());
    // Heights describe the middle of each square, unless the file says they are points.
    let half = if key(1025) == Some(2) { 0.0 } else { 0.5 };
    let heights: Vec<f32> = match d.read_image()? {
        DecodingResult::F32(v) => v,
        DecodingResult::F64(v) => v.into_iter().map(|x| x as f32).collect(),
        DecodingResult::I16(v) => v.into_iter().map(f32::from).collect(),
        DecodingResult::U16(v) => v.into_iter().map(f32::from).collect(),
        DecodingResult::I32(v) => v.into_iter().map(|x| x as f32).collect(),
        _ => bail!("the heights use an unusual number format"),
    };
    let north = tie[4] - (half - tie[1]) * scale[1];
    let west = tie[3] + (half - tie[0]) * scale[0];
    Ok(Tiff { north, west, step: (scale[0], scale[1]), rows: rows as usize, cols: cols as usize, heights, missing, model: key(1024) })
}
