//! Errors of the RSS wrapper.

use core::fmt;

use a121::ConfigError;

/// An RSS library call that can fail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// `acc_rss_hal_register`: the library rejected the HAL.
    HalRegister,
    /// `acc_config_create`: out of memory.
    ConfigCreate,
    /// `acc_rss_get_buffer_size`: the library rejected the config.
    BufferSize,
    /// `acc_sensor_create`: out of memory, or the sensor ID is not valid.
    SensorCreate,
    /// `acc_sensor_calibrate`.
    Calibrate,
    /// `acc_sensor_prepare`.
    Prepare,
    /// `acc_processing_create`: out of memory, or the library rejected the config.
    ProcessingCreate,
    /// `acc_sensor_measure`.
    Measure,
    /// `acc_sensor_read`.
    Read,
    /// `acc_sensor_hibernate_on`.
    HibernateOn,
    /// `acc_sensor_hibernate_off`.
    HibernateOff,
    /// `acc_sensor_get_cal_info`.
    CalibrationInfo,
    /// `acc_rss_assembly_test_create`: out of memory.
    AssemblyTestCreate,
    /// `acc_rss_assembly_test_execute` did not complete in the step limit.
    AssemblyTestExecute,
}

/// An error of the RSS wrapper.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Error {
    /// An `Rss` instance exists already. Only one can exist at a time.
    AlreadyInitialized,
    /// The sensor config breaks a rule of [`a121::SensorConfig::validate`].
    Config(ConfigError),
    /// An RSS library call failed.
    Rss(Operation),
    /// The SPI device returned an error during an RSS library call.
    Spi,
    /// The enable pin or the interrupt pin returned an error.
    Pin,
    /// The sensor interrupt did not occur in the timeout.
    InterruptTimeout,
    /// The buffer is not aligned to [`BUFFER_ALIGN`](crate::BUFFER_ALIGN) bytes.
    BufferMisaligned,
    /// The buffer is smaller than the library needs.
    BufferTooSmall {
        /// Required size in bytes.
        required: u32,
        /// Size of the given buffer in bytes.
        available: u32,
    },
    /// The library returned a frame that is not inside the buffer or does not match the
    /// metadata.
    InvalidFrame,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AlreadyInitialized => f.write_str("an Rss instance exists already"),
            Self::Config(error) => write!(f, "invalid sensor config: {error}"),
            Self::Rss(operation) => write!(f, "RSS call failed: {operation:?}"),
            Self::Spi => f.write_str("SPI transfer failed"),
            Self::Pin => f.write_str("sensor pin failed"),
            Self::InterruptTimeout => f.write_str("sensor interrupt timeout"),
            Self::BufferMisaligned => f.write_str("buffer is not aligned to 8 bytes"),
            Self::BufferTooSmall {
                required,
                available,
            } => write!(
                f,
                "buffer too small: {available} bytes, {required} bytes required"
            ),
            Self::InvalidFrame => f.write_str("RSS returned an invalid frame"),
        }
    }
}

impl core::error::Error for Error {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Config(error) => Some(error),
            _ => None,
        }
    }
}

impl From<ConfigError> for Error {
    fn from(error: ConfigError) -> Self {
        Self::Config(error)
    }
}
