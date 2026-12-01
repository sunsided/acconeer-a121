//! Session, sensor and subsweep configuration. A sensor config equals `acc_config_t` in the C SDK.

mod enums;
mod error;
mod sensor;
mod session;
mod subsweep;

pub use enums::{IdleState, Prf, Profile};
pub use error::{ConfigError, SessionError};
pub use sensor::{MAX_SUBSWEEPS, SensorConfig};
pub use session::{MAX_GROUPS, MAX_SENSORS_PER_GROUP, SensorEntry, SensorGroup, SessionConfig};
pub use subsweep::SubsweepConfig;
