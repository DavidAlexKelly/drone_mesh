//! Local radio networks: a quick built-in one, and ns-3.
mod ns3;
mod simple;
pub use ns3::Ns3;
pub use simple::Simple;

use anyhow::Result;
use dm_config::{Backend, NetworkCfg, Paths};
use dm_core::Network;

/// `drones` excludes the ground station.
pub fn build(c: &NetworkCfg, paths: &Paths, drones: usize, seed: u64) -> Result<Box<dyn Network>> {
    Ok(match c.backend {
        Backend::Simple => Box::new(Simple::new(c.simple.clone(), seed)),
        Backend::Ns3 => Box::new(Ns3::start(c, &paths.ns3_adapter, drones, seed)?),
    })
}
