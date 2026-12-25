//! Downloads orbit data, following CelesTrak's rules: https://celestrak.org/usage-policy.php
use anyhow::{bail, ensure, Context, Result};
use dm_config::Paths;
use std::process::Command;
use std::time::Duration;

/// CelesTrak updates every two hours and asks that nobody downloads more often.
const FRESH: Duration = Duration::from_secs(2 * 3600);

pub fn fetch(system: &str) -> Result<()> {
    let folder = match std::env::var_os("DRONEMESH_ORBITS") {
        Some(f) => f.into(),
        None => Paths::find()?.root.join("orbits"),
    };
    std::fs::create_dir_all(&folder)?;
    let file = folder.join(format!("{system}.csv"));
    let age = std::fs::metadata(&file).and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok());
    if let Some(a) = age.filter(|a| *a < FRESH) {
        println!("{} is only {} minutes old, so it was not downloaded again.", file.display(), a.as_secs() / 60);
        return Ok(());
    }
    let group = if system == "iridium" { "iridium-NEXT" } else { system };
    let base = std::env::var("DRONEMESH_CELESTRAK").unwrap_or_else(|_| "https://celestrak.org".into());
    let url = format!("{base}/NORAD/elements/gp.php?GROUP={group}&FORMAT=csv");
    let part = folder.join(format!("{system}.part"));
    println!("Downloading {url}");
    let out = Command::new("curl")
        .args(["--silent", "--show-error", "--compressed", "--max-time", "120", "--write-out", "%{http_code}", "--output"])
        .arg(&part)
        .arg(&url)
        .output()
        .context("curl is needed to download orbit data")?;
    let code = String::from_utf8_lossy(&out.stdout).trim().to_string();
    let text = std::fs::read_to_string(&part).unwrap_or_default();
    let _ = std::fs::remove_file(&part);
    if code != "200" {
        // CelesTrak blocks anyone who keeps asking after an error, so this never retries.
        let said = text.lines().next().unwrap_or("").chars().take(200).collect::<String>();
        bail!("CelesTrak answered {code}. {said} {}\nWait before trying again; repeated errors can get your address blocked.", String::from_utf8_lossy(&out.stderr).trim());
    }
    ensure!(text.lines().next().is_some_and(|l| l.contains("MEAN_MOTION")), "the download is not orbit data: {}", text.chars().take(200).collect::<String>());
    std::fs::write(&file, &text)?;
    println!("Saved {} satellites to {}", text.lines().count() - 1, file.display());
    println!("Use it with:  --set satellite.orbits=../orbits/{system}.csv --set satellite.start_utc=orbits");
    Ok(())
}
