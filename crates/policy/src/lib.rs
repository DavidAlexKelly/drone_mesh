//! Rules for choosing between the mesh and the satellite.
//!
//! To add one: write a type that implements `LinkPolicy`, add a name to `PolicyKind` in the
//! config crate, and return it from `build` below. Nothing in `core` changes.
use dm_config::{LinkPolicyCfg, PolicyKind};
use dm_core::{from_secs, LinkObservation, LinkPolicy, Route, Time};

pub fn build(c: &LinkPolicyCfg) -> Box<dyn LinkPolicy> {
    match c.kind {
        PolicyKind::MeshFirst => Box::new(MeshFirst {
            failover_after: from_secs(c.failover_after_s),
            return_after: from_secs(c.return_after_s),
            below: c.failover_below,
            fresh: from_secs(c.probe_every_s * 2.5),
        }),
        PolicyKind::MeshOnly => Box::new(Always(Route::Mesh)),
        PolicyKind::SatelliteOnly => Box::new(Always(Route::Satellite)),
        PolicyKind::Both => Box::new(Always(Route::Both)),
    }
}

/// Use the mesh until it goes quiet, then the satellite until the mesh has been steady.
struct MeshFirst {
    failover_after: Time,
    return_after: Time,
    below: f64,
    fresh: Time,
}

impl LinkPolicy for MeshFirst {
    fn name(&self) -> &str {
        "mesh_first"
    }
    fn choose(&mut self, s: &LinkObservation) -> Route {
        let quiet = s.now.saturating_sub(s.mesh_last_heard);
        match s.current {
            Route::Satellite => {
                // Asking for more than when leaving stops it switching back and forth.
                let strong = s.mesh_share >= (1.0 + self.below) / 2.0;
                let steady = strong && quiet <= self.fresh && s.now.saturating_sub(s.mesh_steady_since) >= self.return_after;
                if steady || (!s.satellite_available && quiet <= self.fresh) {
                    Route::Mesh
                } else {
                    Route::Satellite
                }
            }
            _ if (quiet >= self.failover_after || s.mesh_share < self.below) && s.satellite_available => Route::Satellite,
            _ => Route::Mesh,
        }
    }
}

struct Always(Route);
impl LinkPolicy for Always {
    fn name(&self) -> &str {
        self.0.as_str()
    }
    fn choose(&mut self, _: &LinkObservation) -> Route {
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn see(now: f64, current: Route, heard: f64, since: f64, sat: bool) -> LinkObservation {
        LinkObservation {
            now: from_secs(now),
            current,
            mesh_last_heard: from_secs(heard),
            mesh_steady_since: from_secs(since),
            satellite_available: sat,
            mesh_share: 1.0,
        }
    }
    #[test]
    fn mesh_first_leaves_a_link_that_is_barely_alive() {
        let mut p = build(&LinkPolicyCfg::default());
        let weak = LinkObservation { mesh_share: 0.3, ..see(12.0, Route::Mesh, 11.9, 0.0, true) };
        assert_eq!(p.choose(&weak), Route::Satellite);
        assert_eq!(p.choose(&LinkObservation { satellite_available: false, ..weak }), Route::Mesh);
    }
    #[test]
    fn mesh_first_waits_both_ways() {
        let mut p = build(&LinkPolicyCfg::default());
        use Route::*;
        assert_eq!(p.choose(&see(12.9, Mesh, 10.0, 0.0, true)), Mesh);
        assert_eq!(p.choose(&see(13.0, Mesh, 10.0, 0.0, true)), Satellite);
        assert_eq!(p.choose(&see(13.0, Mesh, 10.0, 0.0, false)), Mesh);
        assert_eq!(p.choose(&see(29.0, Satellite, 28.9, 20.0, true)), Satellite);
        assert_eq!(p.choose(&see(30.0, Satellite, 29.9, 20.0, true)), Mesh);
        // Long since steady, but quiet now.
        assert_eq!(p.choose(&see(40.0, Satellite, 32.0, 20.0, true)), Satellite);
    }
}
