//! XRoboToolkit teleoperation leader for Rollio.
//!
//! Runtime policy is measurement-driven: one unique SDK frame can produce at
//! most one raw pose publication. Timer ticks never extend a trajectory when
//! tracking data stops.

pub mod config;
pub mod frame;
pub mod query;
pub mod transform;

pub const DRIVER_NAME: &str = "xrobot";
pub const DEFAULT_DEVICE_ID: &str = "local";
pub const DEFAULT_RATE_HZ: f64 = 90.0;
