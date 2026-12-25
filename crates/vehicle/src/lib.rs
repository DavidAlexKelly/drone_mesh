//! Vehicles: real ArduPilot copters, and a light stand-in that follows a path.
mod arducopter;
mod path;
mod physics;
pub use arducopter::{ArduCopter, Launch};
pub use path::{read_track, PathStart, PathVehicle, TrackPoint};
pub use physics::{Quad, Wind};
