//! Layer 5: Unified ArduPilot & PX4 Core, Mission Assistants & Bench Suite (`gcs-autopilot`)
//!
//! - Auto-detects `MAV_AUTOPILOT_ARDUPILOTMEGA` vs `MAV_AUTOPILOT_PX4`.
//! - Strictly read-only toward the Flight Controller in `--competition-mode`.
//! - Passive `RC_CHANNELS` AUX-switch listener for hands-free bookmarking.
//! - `.toml` module profile delta-flasher, 6-axis accel solver, and `.bin`/`.ulg` parser.

pub mod calibration;
pub mod mavlink_reader;
pub mod param_meta;

pub use calibration::*;
pub use mavlink_reader::*;
pub use param_meta::*;
