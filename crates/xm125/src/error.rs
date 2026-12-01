//! Driver errors.

use core::convert::Infallible;
use core::fmt;

use xm125_registers::UnknownValue;
use xm125_registers::common::ApplicationId;
use xm125_registers::{breathing, cargo, distance, presence};

/// An error of the XM125 driver. `E` is the error type of the I²C bus.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error<E> {
    /// The bus transfer failed.
    I2c(E),
    /// A register held a value that this crate does not know.
    UnknownValue(u32),
    /// The module runs another application than the handle needs.
    WrongApplication(ApplicationId),
    /// The distance detector reported an error. Reset the module with
    /// [`DistanceDetector::reset_module`](crate::DistanceDetector::reset_module).
    Detector(distance::DetectorStatus),
    /// The presence detector reported an error. Reset the module with
    /// [`PresenceDetector::reset_module`](crate::PresenceDetector::reset_module).
    PresenceDetector(presence::DetectorStatus),
    /// The breathing application reported an error. Restart the module with
    /// [`BreathingApp::reconfigure`](crate::BreathingApp::reconfigure).
    Breathing(breathing::AppStatus),
    /// The cargo application reported an error. Restart the module with
    /// [`CargoApp::reconfigure`](crate::CargoApp::reconfigure).
    Cargo(cargo::ApplicationStatus),
    /// The detector stayed busy longer than the [`PollLimits`](crate::PollLimits).
    Timeout,
    /// The result register reports a failed measurement: `MEASURE_DISTANCE_ERROR` of the
    /// distance detector, `DETECTOR_ERROR` of the presence detector, or a cargo result that
    /// is not valid (the measurement is not activated in the configuration).
    MeasureFailed,
    /// The configuration cannot change after it was applied. Reset the module first.
    AlreadyConfigured,
    /// The configuration is not valid, for example the start is not before the end.
    InvalidConfig,
}

impl<E> From<UnknownValue> for Error<E> {
    fn from(value: UnknownValue) -> Self {
        Self::UnknownValue(value.0)
    }
}

impl<E> From<Infallible> for Error<E> {
    fn from(value: Infallible) -> Self {
        match value {}
    }
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::I2c(e) => write!(f, "I²C transfer failed: {e:?}"),
            Self::UnknownValue(v) => write!(f, "unknown register value {v:#010x}"),
            Self::WrongApplication(id) => write!(f, "module runs {id:?}"),
            Self::Detector(status) => {
                write!(f, "detector error, status {:#010x}", status.into_bits())
            }
            Self::PresenceDetector(status) => {
                write!(
                    f,
                    "presence detector error, status {:#010x}",
                    status.into_bits()
                )
            }
            Self::Breathing(status) => {
                write!(
                    f,
                    "breathing application error, status {:#010x}",
                    status.into_bits()
                )
            }
            Self::Cargo(status) => {
                write!(
                    f,
                    "cargo application error, status {:#010x}",
                    status.into_bits()
                )
            }
            Self::Timeout => f.write_str("detector stayed busy too long"),
            Self::MeasureFailed => f.write_str("measurement failed"),
            Self::AlreadyConfigured => {
                f.write_str("configuration already applied; reset the module")
            }
            Self::InvalidConfig => f.write_str("invalid configuration"),
        }
    }
}

impl<E: fmt::Debug> core::error::Error for Error<E> {}
