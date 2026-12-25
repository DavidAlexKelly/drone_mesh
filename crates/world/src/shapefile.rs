//! Reads polygons from an ESRI shapefile (.shp).
use anyhow::{bail, ensure, Context, Result};
use std::path::Path;

/// Outer edges, as (x, y) points without the repeated last point, that touch the given box.
/// Holes are left out; courtyards are handled through building heights.
pub fn polygons(path: &Path, low: (f64, f64), high: (f64, f64)) -> Result<Vec<Vec<(f64, f64)>>> {
    let raw = std::fs::read(path).with_context(|| format!("cannot read {}", path.display()))?;
    let big = |at: usize| raw.get(at..at + 4).map(|b| i32::from_be_bytes(b.try_into().unwrap()));
    let int = |at: usize| raw.get(at..at + 4).map(|b| i32::from_le_bytes(b.try_into().unwrap()));
    let num = |at: usize| raw.get(at..at + 8).map(|b| f64::from_le_bytes(b.try_into().unwrap()));
    ensure!(big(0) == Some(9994), "{} is not a shapefile", path.display());
    let mut out = vec![];
    let mut at = 100;
    while let (Some(_), Some(words)) = (big(at), big(at + 4)) {
        let body = at + 8;
        at = body + words as usize * 2;
        let kind = int(body).context("the shapefile ends early")?;
        if kind == 0 {
            continue;
        }
        if ![5, 15, 25].contains(&kind) {
            bail!("the shapefile holds shapes of type {kind}, not polygons");
        }
        let f = |k: usize| num(body + 4 + 8 * k).context("the shapefile ends early");
        if f(2)? < low.0 || f(0)? > high.0 || f(3)? < low.1 || f(1)? > high.1 {
            continue;
        }
        let n = |k: usize| int(body + k).map(|v| v as usize).context("the shapefile ends early");
        let (parts, points) = (n(36)?, n(40)?);
        for p in 0..parts {
            let from = n(44 + 4 * p)?;
            let to = if p + 1 < parts { n(48 + 4 * p)? } else { points };
            let xy = |i: usize| -> Result<(f64, f64)> {
                let a = body + 44 + 4 * parts + 16 * i;
                Ok((num(a).context("the shapefile ends early")?, num(a + 8).context("the shapefile ends early")?))
            };
            let mut ring = (from..to).map(xy).collect::<Result<Vec<_>>>()?;
            if ring.len() > 1 && ring.first() == ring.last() {
                ring.pop();
            }
            // Outer edges run clockwise in this format, holes the other way.
            let area: f64 = (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()])).map(|(a, b)| (b.0 - a.0) * (b.1 + a.1)).sum();
            if ring.len() >= 3 && area > 0.0 {
                out.push(ring);
            }
        }
    }
    Ok(out)
}
