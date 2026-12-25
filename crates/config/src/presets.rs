//! Named groups of settings. They fill in whatever a scenario leaves out.
use anyhow::{bail, Result};
use toml::{Table, Value};

/// Radio environments for `network.preset`.
const RADIO: &[(&str, &str)] = &[
    // Exponent from Wi-Fi flights over a suburban campus with trees, out to 900 m, drone and
    // tower at the same height: https://arxiv.org/pdf/2003.13499
    ("open_field", "loss_exponent = 2.118\nfading = \"nakagami\"\nnakagami_m = 3.0"),
    // For radios with small built-in antennas, checked against 7 groups of real drone flights over
    // open ground, 10 to 270 m. See measurements/README.md. The large spread includes the effect of
    // which way the drone faces.
    ("open_field_built_in", "loss_exponent = 2.118\nantenna = \"isotropic\"\nfading = \"nakagami\"\nnakagami_m = 1.2"),
    // Assumptions, not measurements.
    ("suburban", "loss_exponent = 2.5\nfading = \"nakagami\"\nnakagami_m = 2.0"),
    ("urban", "loss_exponent = 2.8\nfading = \"nakagami\"\nnakagami_m = 1.5"),
];

const STARLINK: &str = r#"
min_elevation_deg = 25.0
# One way. Gives a round trip through the satellite of roughly 35 to 50 ms, as measured.
processing_ms = 15.0
jitter_ms = 2.0
rate_kbps = 10000.0
down_kbps = 100000.0
loss = 0.002
handover = "scheduled"
schedule_s = 15.0
schedule_offset_s = 12.0
handover_ms = 50.0
# Lengths measured by https://arxiv.org/html/2601.08439v1. The height is an estimate.
spike_after_ms = 140.0
spike_before_ms = 75.0
spike_ms = 40.0
frequency_ghz = 12.0
[constellation]
altitude_km = 550.0
inclination_deg = 53.0
planes = 72
satellites_per_plane = 22
phasing = 17
"#;

const IRIDIUM: &str = r#"
min_elevation_deg = 8.2
cross_links = true
# Terminal and network delay. An estimate: most published figures are for whole messages.
processing_ms = 250.0
jitter_ms = 80.0
# Certus 700.
rate_kbps = 352.0
down_kbps = 704.0
loss = 0.005
handover = "late"
handover_ms = 300.0
# From months of tests: https://publications.ffi.no/nb/item/asset/dspace:7100/21-01227.pdf
beam_change_s = 45.0
# That study saw gaps of 30 to 100 s, but not how often. Set outage_every_s to include them.
outage_every_s = 0.0
outage_s = 50.0
frequency_ghz = 1.6
[constellation]
altitude_km = 780.0
inclination_deg = 86.4
planes = 6
satellites_per_plane = 11
phasing = 1
polar = true
"#;

pub fn apply(t: &mut Table) -> Result<()> {
    if let Some(name) = t.get("network").and_then(|n| n.get("preset")).and_then(Value::as_str) {
        let Some((_, text)) = RADIO.iter().find(|r| r.0 == name) else {
            let names: Vec<&str> = RADIO.iter().map(|r| r.0).collect();
            bail!("network.preset: `{name}` is not one of {}", names.join(", "));
        };
        fill(t, "network", text);
    }
    let system = t.get("satellite").and_then(|n| n.get("system")).and_then(Value::as_str).unwrap_or("custom");
    match system {
        "starlink" => fill(t, "satellite", STARLINK),
        "iridium" => fill(t, "satellite", IRIDIUM),
        _ => {}
    }
    Ok(())
}

fn fill(t: &mut Table, section: &str, text: &str) {
    let preset: Table = toml::from_str(text).expect("presets are valid");
    if let Some(Value::Table(to)) = t.get_mut(section) {
        merge(to, preset);
    }
}

fn merge(to: &mut Table, from: Table) {
    for (k, v) in from {
        match (to.get_mut(&k), v) {
            (Some(Value::Table(a)), Value::Table(b)) => merge(a, b),
            (Some(_), _) => {}
            (None, v) => {
                to.insert(k, v);
            }
        }
    }
}
