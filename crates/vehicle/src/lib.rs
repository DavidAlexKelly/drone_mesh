//! Vehicles: real ArduPilot copters, and a light stand-in that follows a path.
mod arducopter;
mod path;
mod physics;
pub use arducopter::{ArduCopter, Launch};
pub use path::{PathStart, PathVehicle};
pub use physics::{Quad, Wind};
