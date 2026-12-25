use anyhow::{bail, Result};
use std::path::{Path, PathBuf};

/// Where the programs built by `scripts/setup.sh` live.
#[derive(Clone, Debug)]
pub struct Paths {
    pub root: PathBuf,
    pub arducopter: PathBuf,
    pub ardupilot_defaults: PathBuf,
    pub ns3_adapter: PathBuf,
}

impl Paths {
    /// Finds the project folder from the current folder, then the program's own location.
    /// Three environment variables can point elsewhere.
    pub fn find() -> Result<Paths> {
        let exe = std::env::current_exe().ok();
        let starts = [std::env::current_dir().ok(), exe.and_then(|e| e.parent().map(Path::to_path_buf))];
        let root = starts
            .iter()
            .flatten()
            .flat_map(|d| d.ancestors())
            .find(|d| d.join("ns3-adapter").is_dir() && d.join("crates").is_dir())
            .map(Path::to_path_buf);
        let Some(root) = root else {
            bail!("run this from inside the DroneMesh folder");
        };
        let var = |name: &str, default: &str| std::env::var_os(name).map(PathBuf::from).unwrap_or_else(|| root.join(default));
        Ok(Paths {
            arducopter: var("DRONEMESH_ARDUCOPTER", "external/ardupilot/build/sitl/bin/arducopter"),
            ardupilot_defaults: var(
                "DRONEMESH_ARDUPILOT_DEFAULTS",
                "external/ardupilot/Tools/autotest/default_params/copter.parm",
            ),
            ns3_adapter: var("DRONEMESH_NS3_ADAPTER", "external/bin/dronemesh-ns3"),
            root,
        })
    }
}
