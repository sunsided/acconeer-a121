//! Sensor and subsweep configuration, equal to `acc_config_t` in the C SDK.

mod enums;
mod error;
mod sensor;
mod subsweep;

pub use enums::{IdleState, Prf, Profile};
pub use error::ConfigError;
pub use sensor::{MAX_SUBSWEEPS, SensorConfig};
pub use subsweep::SubsweepConfig;
