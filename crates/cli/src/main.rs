mod map;
mod orbits;

use anyhow::{bail, ensure, Context, Result};
use clap::{Args, Parser, Subcommand};
use dm_config::{Backend, Paths, VehicleKind};
use dm_engine::{Options, Summary};
use std::collections::VecDeque;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitCode, Stdio};

/// Drone flight, mesh radio and satellite links, simulated together.
#[derive(Parser)]
#[command(name = "dronemesh", version)]
struct Cli {
    #[command(subcommand)]
    command: Cmd,
}

#[derive(Args, Clone)]
struct Source {
    /// Scenario file
    scenario: PathBuf,
    /// Change a setting, such as --set network.loss_exponent=2.8. Can be repeated.
    #[arg(long = "set", value_name = "NAME=VALUE")]
    set: Vec<String>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Run one scenario
    Run {
        #[command(flatten)]
        source: Source,
        /// Use this seed instead of the scenario's
        #[arg(long)]
        seed: Option<u64>,
        /// Folder for results [default: runs/<name>-<time>]
        #[arg(long)]
        out: Option<PathBuf>,
        /// First ArduPilot instance number. Give runs at the same time separate ranges.
        #[arg(long, default_value_t = 0)]
        instance_base: u16,
        #[arg(long, short)]
        quiet: bool,
        /// Watch in the browser while it runs
        #[arg(long)]
        view: bool,
    },
    /// Watch a finished run in the browser
    View {
        /// Folder holding the results [default: the latest run]
        run: Option<PathBuf>,
        /// Print the address without opening the browser
        #[arg(long)]
        no_open: bool,
    },
    /// Check a scenario without running it
    Check {
        #[command(flatten)]
        source: Source,
        /// Print every setting, including defaults
        #[arg(long)]
        show: bool,
    },
    /// Run a scenario many times with different settings and seeds
    Sweep {
        #[command(flatten)]
        source: Source,
        /// Settings to try, such as --vary network.simple.loss=0,0.1,0.3. Can be repeated.
        #[arg(long, value_name = "NAME=A,B,C")]
        vary: Vec<String>,
        /// Seeds to try, such as 1..5 or 1,7,9
        #[arg(long, default_value = "1..3")]
        seeds: String,
        /// Runs at the same time [default: based on this computer's cores]
        #[arg(long)]
        jobs: Option<usize>,
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// Make a map of a real place from open data
    Map {
        #[command(subcommand)]
        action: map::MapCmd,
    },
    /// Download current orbit data from CelesTrak
    Orbits {
        #[command(subcommand)]
        action: OrbitCmd,
    },
}

#[derive(Subcommand)]
enum OrbitCmd {
    /// Save the latest orbits in orbits/<system>.csv
    Fetch {
        #[arg(value_parser = ["starlink", "iridium"])]
        system: String,
    },
}

fn main() -> ExitCode {
    match real_main() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Error: {e:#}");
            ExitCode::FAILURE
        }
    }
}

fn stamp() -> String {
    chrono::Local::now().format("%Y%m%d-%H%M%S").to_string()
}

fn real_main() -> Result<()> {
    match Cli::parse().command {
        Cmd::Run { source, seed, out, instance_base, quiet, view } => {
            let mut set = source.set;
            set.extend(seed.map(|s| format!("seed={s}")));
            let l = dm_config::load(&source.scenario, &set)?;
            let paths = Paths::find()?;
            let out = out.unwrap_or_else(|| paths.root.join("runs").join(format!("{}-{}", l.scenario.name, stamp())));
            ensure!(!out.join("settings.toml").exists(), "{} already holds a run", out.display());
            std::fs::create_dir_all(&out)?;
            let out = out.canonicalize()?;
            if let Ok(v) = std::fs::read(paths.root.join("external/VERSIONS")) {
                std::fs::write(out.join("versions.txt"), v)?;
            }
            let board = view.then(|| std::sync::Arc::new(dm_view::Board::default()));
            if let Some(b) = &board {
                show(b, true)?;
            }
            let s = dm_engine::run(&l, &paths, &out, &Options { instance_base, quiet, board: board.clone() })?;
            if !quiet {
                print(&s, &out);
            }
            if let Some(b) = board {
                b.finish();
                wait();
            }
        }
        Cmd::View { run, no_open } => {
            let run = match run {
                Some(r) => r,
                None => latest(&Paths::find()?.root.join("runs"))?,
            };
            let board = std::sync::Arc::new(dm_view::Board::default());
            dm_view::load(&run, &board)?;
            eprintln!("Showing {}", run.display());
            show(&board, !no_open)?;
            wait();
        }
        Cmd::Check { source, show } => {
            let l = dm_config::load(&source.scenario, &source.set)?;
            if show {
                println!("{}", l.to_toml()?);
            }
            let s = &l.scenario;
            eprintln!("OK: {}, {} drone(s), {} network", s.name, s.vehicle_count(), if s.network.backend == Backend::Ns3 { "ns-3" } else { "simple" });
            if let Some(m) = dm_world::build(&l)? {
                for text in dm_engine::route_problems(&l, &m) {
                    eprintln!("Warning: {text}");
                }
            }
            let p = Paths::find()?;
            let needs = [
                (s.vehicles.iter().any(|v| v.kind == VehicleKind::ArduCopter), &p.arducopter, "ArduPilot"),
                (s.network.backend == Backend::Ns3, &p.ns3_adapter, "The ns-3 adapter"),
            ];
            for (needed, path, what) in needs {
                if needed && !path.is_file() {
                    eprintln!("Note: {what} is not built yet ({}). Run scripts/setup.sh.", path.display());
                }
            }
        }
        Cmd::Map { action } => map::run(action)?,
        Cmd::Orbits { action: OrbitCmd::Fetch { system } } => orbits::fetch(&system)?,
        Cmd::Sweep { source, vary, seeds, jobs, out } => sweep(source, vary, &seeds, jobs, out)?,
    }
    Ok(())
}

const VIEW_PORT: u16 = 8650;

fn show(board: &std::sync::Arc<dm_view::Board>, open: bool) -> Result<()> {
    let address = dm_view::serve(board.clone(), VIEW_PORT)?;
    eprintln!("Viewer: {address}");
    if open && std::env::var_os("DRONEMESH_NO_BROWSER").is_none() {
        let opener = if cfg!(target_os = "macos") { "open" } else { "xdg-open" };
        let _ = Command::new(opener).arg(&address).stdout(Stdio::null()).stderr(Stdio::null()).spawn();
    }
    Ok(())
}

/// Keeps the viewer going until the user stops the program.
fn wait() -> ! {
    eprintln!("The viewer stays open. Press Ctrl-C to close it.");
    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}

fn latest(runs: &Path) -> Result<PathBuf> {
    let mut all: Vec<(std::time::SystemTime, PathBuf)> = std::fs::read_dir(runs)
        .with_context(|| format!("there are no runs in {}", runs.display()))?
        .flatten()
        .filter_map(|e| Some((e.path().join("summary.json").metadata().ok()?.modified().ok()?, e.path())))
        .collect();
    all.sort();
    all.pop().map(|r| r.1).with_context(|| format!("there are no finished runs in {}", runs.display()))
}

fn print(s: &Summary, out: &Path) {
    let n = |v: Option<f64>, unit: &str| v.map_or("-".into(), |v| format!("{v:.1}{unit}"));
    let pct = |v: Option<f64>| n(v.map(|v| v * 100.0), "%");
    println!("\n{} (seed {}): {} after {:.1} s", s.scenario, s.seed, s.ended_because, s.simulated_s);
    if let Some(q) = &s.search {
        let sure = format!("90% sure within {:.0} m, sending {:+.0} dB from the truth", q.radius_m, q.power_error_db);
        println!("  Jammer                placed {:.0} m from where it is ({sure})", q.error_m);
        let which = q.lost.iter().map(|d| d.to_string()).collect::<Vec<_>>().join(", ");
        println!("  Drones lost           {} of {}{}", q.drones_lost, q.drones, if which.is_empty() { which } else { format!(" ({which})") });
        if q.never_flew > 0 {
            println!("  Never took off        {} of {}", q.never_flew, q.drones);
        }
        if q.gps_failures + q.gps_turned_back + q.lost_without_gps > 0 {
            println!("  GPS                   failed {} times, {} drones lost without it, turned back in time {} times", q.gps_failures, q.lost_without_gps, q.gps_turned_back);
        }
        println!("  Search                {} readings reached the ground of {} made, turned back {} times", q.reports_at_ground, q.reports_made, q.times_backed_out);
    } else {
        println!("  Routes completed      {} of {}", s.drones_completed, s.drones.len());
    }
    for (name, l) in &s.links {
        println!(
            "  {:<21} {} packets, {} delivered, median {}, 95% within {}, {} relayed",
            format!("{}{}", name[..1].to_uppercase(), &name[1..]),
            l.sent,
            pct(l.delivered_share_settled.or(l.delivered_share)),
            n(l.latency_ms_median, " ms"),
            n(l.latency_ms_p95, " ms"),
            pct(l.relayed_share)
        );
    }
    let mut why: Vec<(&String, &u64)> = s.links.values().flat_map(|l| &l.lost_because).collect();
    why.sort_by(|a, b| b.1.cmp(a.1));
    if !why.is_empty() {
        let list: Vec<String> = why.iter().take(4).map(|(k, v)| format!("{v} {}", k.replace('_', " "))).collect();
        println!("  Losses                {}", list.join(", "));
    }
    if let Some(p) = &s.position_sharing {
        println!("  Shared positions      {} broadcasts, typically {} old", p.broadcasts, n(p.age_s_mean, " s"));
    }
    for f in &s.following {
        println!("  Drone {} following     {} from its place on average, {} at worst", f.drone, n(f.error_m_mean, " m"), n(f.error_m_max, " m"));
    }
    for d in s.drones.iter().filter(|d| d.crashed) {
        println!("  Drone {} crashed       at {:.1} s", d.id, d.finished_at_s.unwrap_or_default());
    }
    let sep = &s.separation;
    if let Some(d) = sep.closest_m {
        println!("  Drones apart          closest {d:.1} m, {} near misses, {} collisions, gave way {} times", sep.near_misses, sep.collisions, sep.avoided);
    }
    println!("  Command round trip    mean {}, 95% within {}", n(s.round_trips.mean_ms, " ms"), n(s.round_trips.p95_ms, " ms"));
    println!("  Link switches         {} to satellite, {} to mesh", s.switches_to_satellite, s.switches_to_mesh);
    let w = &s.wall_time;
    println!(
        "  Speed                 {:.1}x real time (drones {:.0} s, network {:.0} s, other {:.0} s, preparation {:.0} s)",
        w.times_real_time, w.vehicles_s, w.network_s, w.satellite_s + w.world_s + w.other_s, w.preparation_s
    );
    println!("  Results               {}", out.display());
}

fn parse_seeds(text: &str) -> Result<Vec<u64>> {
    let bad = || format!("`{text}` should look like 1..5 or 1,7,9");
    if let Some((a, b)) = text.split_once("..") {
        let (a, b): (u64, u64) = (a.parse().with_context(bad)?, b.parse().with_context(bad)?);
        ensure!(a <= b && b - a < 10_000, bad());
        return Ok((a..=b).collect());
    }
    text.split(',').map(|s| s.trim().parse().with_context(bad)).collect()
}

/// Splits on commas that are not inside [ ] or quotes.
fn split_values(text: &str) -> Vec<String> {
    let (mut out, mut depth, mut quoted) = (vec![String::new()], 0, false);
    for c in text.chars() {
        match c {
            '"' => quoted = !quoted,
            '[' if !quoted => depth += 1,
            ']' if !quoted => depth -= 1,
            ',' if depth == 0 && !quoted => {
                out.push(String::new());
                continue;
            }
            _ => {}
        }
        out.last_mut().unwrap().push(c);
    }
    out
}

struct Job {
    number: usize,
    seed: u64,
    values: Vec<String>,
    dir: PathBuf,
}

/// Children are stopped if the sweep ends early.
struct Running(Child, Job, usize);
impl Drop for Running {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn sweep(source: Source, vary: Vec<String>, seeds: &str, jobs: Option<usize>, out: Option<PathBuf>) -> Result<()> {
    let seeds = parse_seeds(seeds)?;
    let mut names = vec![];
    let mut sets: Vec<Vec<String>> = vec![vec![]];
    for v in &vary {
        let (name, list) = v.split_once('=').with_context(|| format!("`{v}` should look like name=a,b,c"))?;
        names.push(name.to_string());
        sets = sets.iter().flat_map(|s| split_values(list).into_iter().map(move |x| [s.clone(), vec![x]].concat())).collect();
    }
    let with = |values: &[String]| -> Vec<String> {
        source.set.iter().cloned().chain(names.iter().zip(values).map(|(n, v)| format!("{n}={v}"))).collect()
    };
    // Find mistakes before starting anything.
    let (mut drones, mut real_autopilot) = (0, false);
    for v in &sets {
        let l = dm_config::load(&source.scenario, &with(v))?;
        drones = drones.max(l.scenario.vehicle_count());
        real_autopilot |= l.scenario.vehicles.iter().any(|v| v.kind == VehicleKind::ArduCopter);
    }
    let paths = Paths::find()?;
    let base = source.scenario.file_stem().unwrap_or_default().to_string_lossy().to_string();
    let out = out.unwrap_or_else(|| paths.root.join("runs").join(format!("sweep-{base}-{}", stamp())));
    ensure!(!out.join("sweep.csv").exists(), "{} already holds a sweep", out.display());
    std::fs::create_dir_all(&out)?;

    let cores = std::thread::available_parallelism().map_or(2, |n| n.get());
    // Each real autopilot is its own busy process.
    let per_run = if real_autopilot { (drones + 1).min(4) } else { 1 };
    let jobs = jobs.unwrap_or((cores / per_run).max(1)).max(1);
    let mut todo: VecDeque<Job> = sets
        .iter()
        .flat_map(|v| seeds.iter().map(move |s| (v.clone(), *s)))
        .enumerate()
        .map(|(i, (values, seed))| Job { number: i + 1, seed, values, dir: out.join(format!("run{:04}", i + 1)) })
        .collect();
    let total = todo.len();
    ensure!(jobs * drones * 10 < 50_000, "too many drones at once; lower --jobs");
    eprintln!("{total} runs, {jobs} at a time");

    let mut csv = std::fs::File::create(out.join("sweep.csv"))?;
    writeln!(
        csv,
        "run,seed,{}drones,completed,simulated_s,mesh_delivered,mesh_delivered_settled,mesh_median_ms,mesh_p95_ms,mesh_relayed,satellite_sent,satellite_delivered,round_trip_ms,to_satellite,to_mesh,loop_packets,longest_loop_s,position_age_s,closest_m,near_misses,collisions,avoided,jammer_error_m,jammer_radius_m,drones_lost,jammed_area_match,times_real_time",
        names.iter().map(|n| format!("{n},")).collect::<String>()
    )?;
    let exe = std::env::current_exe()?;
    let (mut running, mut failed, mut done): (Vec<Running>, usize, usize) = (vec![], 0, 0);
    while !todo.is_empty() || !running.is_empty() {
        while running.len() < jobs && !todo.is_empty() {
            let job = todo.pop_front().unwrap();
            let slot = (0..jobs).find(|s| running.iter().all(|r| r.2 != *s)).unwrap();
            let mut c = Command::new(&exe);
            c.arg("run").arg(&source.scenario).arg("--quiet");
            c.args(["--seed", &job.seed.to_string(), "--instance-base", &(slot * drones).to_string()]);
            c.arg("--out").arg(&job.dir);
            for s in with(&job.values) {
                c.args(["--set", &s]);
            }
            std::fs::create_dir_all(&job.dir)?;
            let log = std::fs::File::create(job.dir.join("error.txt"))?;
            let child = c.stdin(Stdio::null()).stdout(Stdio::null()).stderr(log).spawn()?;
            running.push(Running(child, job, slot));
        }
        let Some(i) = running.iter_mut().position(|r| matches!(r.0.try_wait(), Ok(Some(_)))) else {
            std::thread::sleep(std::time::Duration::from_millis(50));
            continue;
        };
        let mut r = running.swap_remove(i);
        let ok = r.0.wait()?.success();
        done += 1;
        let j = &r.1;
        if !ok {
            failed += 1;
            let why = std::fs::read_to_string(j.dir.join("error.txt")).unwrap_or_default();
            eprintln!("  run {} failed: {}", j.number, why.trim());
            continue;
        }
        let _ = std::fs::remove_file(j.dir.join("error.txt"));
        let s: serde_json::Value = serde_json::from_slice(&std::fs::read(j.dir.join("summary.json"))?)?;
        let cell = |path: &str| match s.pointer(path) {
            None | Some(serde_json::Value::Null) => String::new(),
            Some(v) => v.to_string(),
        };
        let n = s["drones"].as_array().map_or(0, Vec::len);
        let mut line = format!("{},{},", j.number, j.seed);
        for v in &j.values {
            line += &if v.contains(',') { format!("\"{}\",", v.replace('"', "\"\"")) } else { format!("{v},") };
        }
        line += &format!("{n}");
        for p in [
            "/drones_completed",
            "/simulated_s",
            "/links/mesh/delivered_share",
            "/links/mesh/delivered_share_settled",
            "/links/mesh/latency_ms_median",
            "/links/mesh/latency_ms_p95",
            "/links/mesh/relayed_share",
            "/links/satellite/sent",
            "/links/satellite/delivered_share",
            "/round_trips/mean_ms",
            "/switches_to_satellite",
            "/switches_to_mesh",
            "/loops/packets",
            "/loops/longest_s",
            "/position_sharing/age_s_mean",
            "/separation/closest_m",
            "/separation/near_misses",
            "/separation/collisions",
            "/separation/avoided",
            "/search/error_m",
            "/search/radius_m",
            "/search/drones_lost",
            "/search/jammed_area_match",
            "/wall_time/times_real_time",
        ] {
            line += &format!(",{}", cell(p));
        }
        writeln!(csv, "{line}")?;
        eprintln!("  {done}/{total} done");
    }
    println!("Results: {}", out.join("sweep.csv").display());
    if failed > 0 {
        bail!("{failed} of {total} runs failed");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn seeds_and_lists() {
        assert_eq!(parse_seeds("2..4").unwrap(), [2, 3, 4]);
        assert_eq!(parse_seeds("1,9").unwrap(), [1, 9]);
        assert!(parse_seeds("x").is_err());
        assert_eq!(split_values("[1,2],[3,4]"), ["[1,2]", "[3,4]"]);
    }
}
