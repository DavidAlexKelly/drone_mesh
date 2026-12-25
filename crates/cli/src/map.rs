//! Fetches open survey data and turns it into a map of one site.
use anyhow::{bail, ensure, Context, Result};
use clap::{Args, Subcommand};
use dm_config::Paths;
use dm_world::make::{make, Made};
use dm_world::{osgb, shapefile};
use std::path::{Path, PathBuf};
use std::process::Command;

/// Name, latitude and longitude of the middle.
const PLACES: [(&str, f64, f64); 2] = [("canary-wharf", 51.50496, -0.01955), ("parliament-hill", 51.5597, -0.1595)];

const GROUND: (&str, &str) =
    ("lidar-composite-digital-terrain-model-dtm-1m", "13787b9a-26a4-4775-8523-806d13af58fc__Lidar_Composite_Elevation_DTM_1m");
const SURFACE: (&str, &str) = (
    "lidar-composite-digital-surface-model-first-return-dsm-1m",
    "df4e3ec3-315e-48aa-aaaf-b5ae74d7b2bb__Lidar_Composite_Elevation_FZ_DSM_1m",
);
const CREDIT: &str = "Contains OS data (c) Crown copyright and database right.\n\
    Contains Environment Agency data: (c) Environment Agency copyright and/or database right 2022. All rights reserved.\n\
    Both used under the Open Government Licence v3.0.\n";

#[derive(Args)]
pub struct Site {
    /// Folder name for the map, inside maps/. `canary-wharf` and `parliament-hill` are known places
    name: String,
    /// Middle of the site, as LATITUDE,LONGITUDE
    #[arg(long, allow_hyphen_values = true)]
    at: Option<String>,
    /// Length of each side in metres
    #[arg(long, default_value_t = 1000)]
    size: u32,
}

#[derive(Subcommand)]
pub enum MapCmd {
    /// Download open data for a place in England and make its map
    Fetch {
        #[command(flatten)]
        site: Site,
    },
    /// Make a map from files you already have, on the British National Grid
    Build {
        #[command(flatten)]
        site: Site,
        /// Ground heights (DTM), as GeoTIFF. Can be repeated
        #[arg(long, required = true)]
        ground: Vec<PathBuf>,
        /// Surface heights including roofs and trees (first-return DSM), as GeoTIFF. Can be repeated
        #[arg(long, required = true)]
        surface: Vec<PathBuf>,
        /// Building outlines, as a shapefile
        #[arg(long)]
        buildings: PathBuf,
    },
}

pub fn run(action: MapCmd) -> Result<()> {
    match action {
        MapCmd::Fetch { site } => fetch(&site),
        MapCmd::Build { site, ground, surface, buildings } => build(&site, &ground, &surface, &buildings),
    }
}

fn centre(s: &Site) -> Result<(f64, f64)> {
    ensure!(s.name.chars().all(|c| c.is_ascii_alphanumeric() || "-_".contains(c)) && !s.name.is_empty(), "use letters, digits, - and _ for the map's name");
    ensure!((200..=5000).contains(&s.size), "--size must be 200 to 5000 metres");
    let (lat, lon) = match (&s.at, PLACES.iter().find(|p| p.0 == s.name)) {
        (Some(t), _) => {
            let p: Vec<f64> = t.split(',').map(|x| x.trim().parse()).collect::<Result<_, _>>().unwrap_or_default();
            ensure!(p.len() == 2, "--at should look like 51.5049,-0.0195");
            (p[0], p[1])
        }
        (None, Some(p)) => (p.1, p.2),
        (None, None) => bail!("say where `{}` is with --at LATITUDE,LONGITUDE", s.name),
    };
    let (e, n) = osgb::from_lat_lon(lat, lon);
    ensure!((0.0..700_000.0).contains(&e) && (0.0..1_300_000.0).contains(&n), "that point is not in Great Britain");
    Ok((e.round(), n.round()))
}

/// The two letters of the 100 km square, such as TQ for London.
fn square(e: f64, n: f64) -> String {
    let (e, n) = ((e / 1e5) as i32, (n / 1e5) as i32);
    let first = (19 - n) - (19 - n) % 5 + (e + 10) / 5;
    let second = (19 - n) * 5 % 25 + e % 5;
    // The letter I is not used.
    [first, second].iter().map(|i| (b'A' + (*i + (*i > 7) as i32) as u8) as char).collect()
}

fn build(s: &Site, ground: &[PathBuf], surface: &[PathBuf], buildings: &Path) -> Result<()> {
    let c = centre(s)?;
    let root = Paths::find()?.root;
    finish(s, c, ground, surface, buildings, &root)
}

fn finish(s: &Site, c: (f64, f64), ground: &[PathBuf], surface: &[PathBuf], buildings: &Path, root: &Path) -> Result<()> {
    let half = s.size as f64 / 2.0;
    let outlines = shapefile::polygons(buildings, (c.0 - half, c.1 - half), (c.0 + half, c.1 + half))?;
    let out = root.join("maps").join(&s.name);
    eprintln!("Making the map from {} building outlines...", outlines.len());
    let m: Made = make(ground, surface, &outlines, c, s.size as f64, &out)?;
    std::fs::write(out.join("CREDITS.txt"), CREDIT)?;
    let about = format!(
        "[site]\nlatitude = {:.7}\nlongitude = {:.7}\naltitude_m = {:.1}\n\n[world]\nterrain = \"../maps/{n}/terrain.asc\"\nbuildings = \"../maps/{n}/buildings.geojson\"\ntrees = \"../maps/{n}/trees.asc\"\n",
        m.latitude,
        m.longitude,
        m.altitude_m,
        n = s.name
    );
    std::fs::write(out.join("site.toml"), &about)?;
    println!("Saved {}", out.display());
    println!("  {} buildings in {} flat pieces, the tallest {:.0} m", m.buildings, m.parts, m.tallest_m);
    println!("  Trees cover {:.0}% of the site", m.tree_share * 100.0);
    println!("\nFor a scenario:\n\n{about}");
    Ok(())
}

fn download(url: &str, to: &Path, what: &str) -> Result<()> {
    if to.exists() {
        eprintln!("Using {what} downloaded earlier");
        return Ok(());
    }
    eprintln!("Downloading {what}...");
    let part = to.with_extension("part");
    let out = Command::new("curl")
        .args(["--silent", "--show-error", "--location", "--max-time", "1200", "--write-out", "%{http_code}", "--output"])
        .arg(&part)
        .arg(url)
        .output()
        .context("curl is needed to download map data")?;
    let code = String::from_utf8_lossy(&out.stdout).trim().to_string();
    let start: Vec<u8> = std::fs::read(&part).unwrap_or_default().into_iter().take(300).collect();
    let good = start.starts_with(b"II") || start.starts_with(b"MM") || start.starts_with(b"PK");
    if code != "200" || !good {
        let _ = std::fs::remove_file(&part);
        bail!("could not download {what} (code {code}). {} {}\n{url}", String::from_utf8_lossy(&out.stderr).trim(), String::from_utf8_lossy(&start).trim());
    }
    std::fs::rename(&part, to)?;
    Ok(())
}

fn fetch(s: &Site) -> Result<()> {
    let c = centre(s)?;
    let root = Paths::find()?.root;
    let host = std::env::var("DRONEMESH_MAPS").ok();
    // Files from a stand-in server must never be taken for real ones later.
    let store = root.join(if host.is_some() { "maps/downloads/stand-in" } else { "maps/downloads" });
    std::fs::create_dir_all(&store)?;
    let agency = host.clone().unwrap_or_else(|| "https://environment.data.gov.uk".into());
    let survey = host.unwrap_or_else(|| "https://api.os.uk".into());
    let half = s.size as f64 / 2.0;
    let (e0, n0, e1, n1) = (c.0 - half, c.1 - half, c.0 + half, c.1 + half);

    // Large areas are asked for in pieces of 1 km.
    let mut files = [vec![], vec![]];
    for ((service, id), (list, what)) in [GROUND, SURFACE].iter().zip(files.iter_mut().zip(["ground heights", "surface heights"])) {
        let mut n = n0;
        while n < n1 {
            let mut e = e0;
            while e < e1 {
                let (e2, n2) = ((e + 1000.0).min(e1), (n + 1000.0).min(n1));
                let kind = if what.starts_with('g') { "ground" } else { "surface" };
                let to = store.join(format!("{kind}-{e}-{n}-{}x{}.tif", e2 - e, n2 - n));
                let url = format!(
                    "{agency}/spatialdata/{service}/wcs?service=WCS&version=2.0.1&request=GetCoverage&CoverageId={id}&format=image/tiff&subset=E({e},{e2})&subset=N({n},{n2})"
                );
                download(&url, &to, what)?;
                list.push(to);
                e = e2;
            }
            n = (n + 1000.0).min(n1);
        }
    }
    let area = square(c.0, c.1);
    ensure!(square(e0, n0) == area && square(e1, n1) == area, "the site crosses two 100 km map squares; move it or make it smaller");
    let zip = store.join(format!("openmap-local-{area}.zip"));
    download(
        &format!("{survey}/downloads/v1/products/OpenMapLocal/downloads?area={area}&format=ESRI%C2%AE+Shapefile&redirect"),
        &zip,
        "building outlines for the whole area (over 100 MB)",
    )?;
    let shape = store.join(format!("buildings-{area}.shp"));
    if !shape.exists() {
        let list = Command::new("unzip").args(["-Z1"]).arg(&zip).output().context("unzip is needed to open the map data")?;
        let names = String::from_utf8_lossy(&list.stdout).to_string();
        let file = names
            .lines()
            .find(|n| {
                let f = n.rsplit('/').next().unwrap_or("").to_lowercase();
                f.ends_with("building.shp") && !f.contains("important")
            })
            .with_context(|| format!("no building outlines in {}. It holds:\n{names}", zip.display()))?;
        let data = Command::new("unzip").arg("-p").arg(&zip).arg(file).output()?;
        ensure!(data.status.success() && !data.stdout.is_empty(), "could not unpack {file}");
        std::fs::write(&shape, data.stdout)?;
    }
    finish(s, c, &files[0], &files[1], &shape, &root)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn grid_letters() {
        for (e, n, want) in [(537_500.0, 180_200.0, "TQ"), (400_000.0, 300_000.0, "SK"), (216_600.0, 771_200.0, "NN"), (90_000.0, 10_000.0, "SV"), (430_000.0, 565_000.0, "NZ")] {
            assert_eq!(square(e, n), want);
        }
    }
}
