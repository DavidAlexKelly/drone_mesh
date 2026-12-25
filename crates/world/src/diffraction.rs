//! How much signal is left after bending over or round an edge.
//! Follows ITU-R Recommendation P.526.

/// Loss in dB for one sharp edge. `v` is the edge's height above the direct line, scaled by
/// wavelength and distance; negative means the line clears it.
pub fn edge_loss(v: f64) -> f64 {
    if v <= -0.78 {
        return 0.0;
    }
    let x = v - 0.1;
    6.9 + 20.0 * ((x * x + 1.0).sqrt() + x).log10()
}

/// `height` is above the straight line between the ends, `d1` and `d2` the distances to them.
pub fn edge_v(height: f64, d1: f64, d2: f64, wavelength: f64) -> f64 {
    let (d1, d2) = (d1.max(0.5), d2.max(0.5));
    height * (2.0 * (d1 + d2) / (wavelength * d1 * d2)).sqrt()
}

/// Bullington's method: replaces a whole profile with one equivalent edge.
/// `points` are (distance from the first end, height) between two ends at `h1` and `h2`.
pub fn profile_loss(points: &[(f64, f64)], length: f64, h1: f64, h2: f64, wavelength: f64) -> f64 {
    let direct = (h2 - h1) / length;
    let inside = || points.iter().filter(|p| p.0 > 0.0 && p.0 < length);
    let steepest = inside().map(|&(d, h)| (h - h1) / d).fold(f64::NEG_INFINITY, f64::max);
    if steepest == f64::NEG_INFINITY {
        return 0.0;
    }
    if steepest < direct {
        // Every point is below the direct line. The nearest miss still counts.
        let v = inside().map(|&(d, h)| edge_v(h - h1 - direct * d, d, length - d, wavelength)).fold(f64::NEG_INFINITY, f64::max);
        return edge_loss(v);
    }
    let back = inside().map(|&(d, h)| (h - h2) / (length - d)).fold(f64::NEG_INFINITY, f64::max);
    let at = ((h2 - h1 + back * length) / (steepest + back)).clamp(0.0, length);
    let above = h1 + steepest * at - (h1 + direct * at);
    edge_loss(edge_v(above, at, length - at, wavelength))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn known_values() {
        // P.526: grazing gives about 6 dB, v = 1 about 14 dB, v = 2.4 about 21 dB.
        assert!((edge_loss(0.0) - 6.03).abs() < 0.05);
        assert!((edge_loss(1.0) - 13.9).abs() < 0.2);
        assert!((edge_loss(2.4) - 20.6).abs() < 0.3);
        assert_eq!(edge_loss(-1.0), 0.0);
    }
    #[test]
    fn one_ridge_equals_one_edge() {
        let w = 0.123;
        for (h, d1) in [(5.0, 300.0), (20.0, 100.0), (60.0, 500.0)] {
            let want = edge_loss(edge_v(h, d1, 1000.0 - d1, w));
            let got = profile_loss(&[(d1, 30.0 + h)], 1000.0, 30.0, 30.0, w);
            assert!((want - got).abs() < 1e-9, "{want} {got}");
        }
    }
}
