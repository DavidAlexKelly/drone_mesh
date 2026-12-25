//! Scenario files: loading, command-line overrides and checks.
mod model;
mod paths;
mod presets;
pub use model::*;
pub use paths::Paths;

use anyhow::{bail, Context, Result};
use std::path::{Path, PathBuf};

pub const SCHEMA: u32 = 1;

/// A checked scenario plus where it came from.
#[derive(Clone, Debug)]
pub struct Loaded {
    pub scenario: Scenario,
    /// Relative files named in the scenario are looked up from here.
    pub dir: PathBuf,
}

impl Loaded {
    pub fn file(&self, p: &str) -> PathBuf {
        let p = Path::new(p);
        if p.is_absolute() {
            p.to_path_buf()
        } else {
            self.dir.join(p)
        }
    }
    /// The complete settings, defaults included, as TOML.
    pub fn to_toml(&self) -> Result<String> {
        Ok(toml::to_string_pretty(&self.scenario)?)
    }
}

/// Maps that `dronemesh map fetch` knows by name.
pub const KNOWN_MAPS: [&str; 2] = ["canary-wharf", "parliament-hill"];

pub fn load(path: &Path, overrides: &[String]) -> Result<Loaded> {
    let text = std::fs::read_to_string(path).with_context(|| format!("cannot read {}", path.display()))?;
    let scenario = parse(&text, overrides).with_context(|| format!("problem in {}", path.display()))?;
    let dir = path.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let loaded = Loaded { scenario, dir: dir.canonicalize()? };
    let mut missing = vec![];
    for v in &loaded.scenario.vehicles {
        missing.extend(v.mission.iter().chain(&v.track).map(|m| loaded.file(m)).filter(|p| !p.is_file()));
    }
    let w = &loaded.scenario.world;
    missing.extend([&w.terrain, &w.buildings, &w.trees].into_iter().flatten().map(|m| loaded.file(m)).filter(|p| !p.is_file()));
    missing.extend(loaded.scenario.satellite.orbits.iter().map(|m| loaded.file(m)).filter(|p| !p.is_file()));
    if !missing.is_empty() {
        let place = |p: &PathBuf| p.parent().and_then(|d| d.file_name()).unwrap_or_default().to_string_lossy().to_string();
        if let Some(name) = missing.iter().map(place).find(|n| KNOWN_MAPS.contains(&n.as_str())) {
            bail!("the map of {name} has not been made yet. Run: dronemesh map fetch {name}");
        }
        bail!("files named in the scenario do not exist: {missing:?}");
    }
    Ok(loaded)
}

pub fn parse(text: &str, overrides: &[String]) -> Result<Scenario> {
    let mut table: toml::Table = toml::from_str(text)?;
    for o in overrides {
        apply_override(&mut table, o)?;
    }
    presets::apply(&mut table)?;
    let s: Scenario = serde_path_to_error::deserialize(toml::Value::Table(table)).map_err(|e| {
        let path = e.path().to_string();
        let msg = e.into_inner().message().to_string();
        anyhow::anyhow!("setting `{path}`: {msg}")
    })?;
    let problems = s.problems();
    if !problems.is_empty() {
        bail!("{} setting(s) need fixing:\n  - {}", problems.len(), problems.join("\n  - "));
    }
    Ok(s)
}

/// Apply `a.b.c=value`. Numbers in the path pick list entries, such as `vehicles.0.count=3`.
fn apply_override(table: &mut toml::Table, text: &str) -> Result<()> {
    let (key, raw) = text.split_once('=').with_context(|| format!("`{text}` should look like name=value"))?;
    let value = toml::from_str::<toml::Table>(&format!("v = {raw}"))
        .ok()
        .and_then(|mut t| t.remove("v"))
        .unwrap_or_else(|| toml::Value::String(raw.to_string()));
    let parts: Vec<&str> = key.trim().split('.').collect();
    let (last, init) = parts.split_last().unwrap();
    let mut root = toml::Value::Table(std::mem::take(table));
    {
        let mut at = &mut root;
        for p in init {
            at = match at {
                toml::Value::Array(a) => {
                    let n = a.len();
                    p.parse::<usize>()
                        .ok()
                        .and_then(|i| a.get_mut(i))
                        .with_context(|| format!("`{key}`: `{p}` is not an entry from 0 to {}", n.max(1) - 1))?
                }
                toml::Value::Table(t) => {
                    t.entry(p.to_string()).or_insert_with(|| toml::Value::Table(Default::default()))
                }
                _ => bail!("`{key}`: `{p}` is inside a plain value"),
            };
        }
        match at {
            toml::Value::Table(t) => {
                t.insert(last.to_string(), value);
            }
            toml::Value::Array(a) => {
                let i: usize = last.parse().with_context(|| format!("`{key}`: `{last}` should be a number"))?;
                *a.get_mut(i).with_context(|| format!("`{key}`: no entry {i}"))? = value;
            }
            _ => bail!("`{key}` is inside a plain value"),
        }
    }
    if let toml::Value::Table(t) = root {
        *table = t;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    const MIN: &str = "schema = 1\n[[vehicles]]\nkind='path'\nroute=[[10,0,20]]\n";

    #[test]
    fn minimal_file_uses_defaults() {
        let s = parse(MIN, &[]).unwrap();
        assert_eq!(s.time.physics_hz, 1000);
        assert_eq!(s.vehicle_count(), 1);
    }
    #[test]
    fn overrides_reach_tables_and_lists() {
        let o = ["network.simple.loss=0.25", "vehicles.0.count=4", "name=hello"].map(String::from);
        let s = parse(MIN, &o).unwrap();
        assert_eq!((s.network.simple.loss, s.vehicle_count(), s.name.as_str()), (0.25, 4, "hello"));
    }
    #[test]
    fn typo_names_the_setting() {
        let e = parse(MIN, &["network.simple.lossy=1".into()]).unwrap_err().to_string();
        assert!(e.contains("network.simple") && e.contains("lossy"), "{e}");
        let e = parse(MIN, &["time.physics_hz=\"fast\"".into()]).unwrap_err().to_string();
        assert!(e.contains("time.physics_hz"), "{e}");
    }
    #[test]
    fn bad_values_are_all_listed() {
        let o = ["network.simple.loss=2", "time.physics_hz=300"].map(String::from);
        let e = parse(MIN, &o).unwrap_err().to_string();
        assert!(e.contains("network.simple.loss") && e.contains("time.physics_hz"), "{e}");
    }
    #[test]
    fn saved_settings_load_again() {
        let s = parse(MIN, &[]).unwrap();
        let again = parse(&toml::to_string_pretty(&s).unwrap(), &[]).unwrap();
        assert_eq!(format!("{s:?}"), format!("{again:?}"));
    }
    #[test]
    fn presets_fill_gaps_only() {
        let o = ["satellite.system=iridium", "satellite.min_elevation_deg=12"].map(String::from);
        let s = parse(MIN, &o).unwrap().satellite;
        assert!(s.cross_links && s.min_elevation_deg == 12.0 && s.constellation.planes == 6);
        let s = parse(MIN, &["network.preset=open_field".into()]).unwrap().network;
        assert_eq!(s.loss_exponent, 2.118);
        let e = parse(MIN, &["network.preset=moon".into()]).unwrap_err().to_string();
        assert!(e.contains("open_field"), "{e}");
    }
    #[test]
    fn following_is_checked() {
        let e = parse(MIN, &["drone_messages.follow=[{drone=1,leader=5}]".into()]).unwrap_err().to_string();
        assert!(e.contains("two different drones") && e.contains("position_hz"), "{e}");
    }
    #[test]
    fn formations() {
        let f = Formation::Line { spacing_m: 10.0, direction_deg: 90.0, start: [5.0, 0.0] };
        let p = f.position(2);
        assert!((p[0] - 5.0).abs() < 1e-9 && (p[1] - 20.0).abs() < 1e-9);
        let g = Formation::Grid { spacing_m: 10.0, columns: 2, start: [0.0, 0.0] };
        assert_eq!(g.position(3), [10.0, 10.0]);
    }
}
