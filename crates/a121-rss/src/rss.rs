//! The RSS library instance: HAL registration and the calls that need no sensor.

use core::marker::PhantomData;

use a121::SensorConfig;
use embedded_hal::spi::SpiDevice;

use crate::hal::{self, LogFn, LogLevel};
use crate::{Calibration, Error, Operation, ffi};

/// The registered RSS library. At most one instance exists at a time.
///
/// Creating it registers the HAL: the library then sends SPI transfers to the given
/// device, allocates memory from the Rust global allocator, and logs through the given
/// [`LogFn`]. Dropping it removes the SPI device; create no library objects after that.
/// All sensors borrow the instance, so they cannot outlive it.
///
/// The library is single-threaded, so the type is neither `Send` nor `Sync`.
///
/// # Examples
///
/// ```ignore
/// let rss = Rss::new(spi_device, None)?;
/// let mut pins = SensorPins { enable, interrupt, delay };
/// let mut buffer = AlignedBuffer::<8192>::new();
///
/// let mut sensor = Sensor::create(&rss, 1, &mut pins)?;
/// let calibration = sensor.calibrate(buffer.as_mut_slice(), 1000)?;
/// let mut sensor = sensor.prepare(&SensorConfig::default(), &calibration, buffer.as_mut_slice())?;
///
/// loop {
///     sensor.measure()?;
///     sensor.wait_for_interrupt(1000)?;
///     let (info, frame) = sensor.read(buffer.as_mut_slice())?;
/// }
/// ```
#[derive(Debug)]
pub struct Rss {
    /// Makes the type `!Send` and `!Sync`.
    _not_send: PhantomData<*const ()>,
}

impl Rss {
    /// Registers the HAL with `spi` as the sensor SPI device.
    ///
    /// `spi` must accept transfers of up to 65535 bytes, in SPI mode 0, at up to the
    /// sensor's SPI clock limit. `log` receives the library log output, if it is `Some`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::AlreadyInitialized`] if an instance exists, and
    /// [`Operation::HalRegister`] if the library rejects the HAL.
    pub fn new<S>(spi: S, log: Option<LogFn>) -> Result<Self, Error>
    where
        S: SpiDevice<u8> + Send + 'static,
    {
        hal::install(spi, log)?;
        if !ffi::register_hal(hal::table()) {
            hal::uninstall();
            return Err(Error::Rss(Operation::HalRegister));
        }

        Ok(Self {
            _not_send: PhantomData,
        })
    }

    /// Sets the level of the library log output.
    pub fn set_log_level(&self, level: LogLevel) {
        ffi::set_log_level(level);
    }

    /// Returns the buffer size in bytes that the library needs for `config`.
    ///
    /// The buffer for calibration, prepare and read must be at least this size.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Config`] if `config` is not valid, or [`Error::Rss`] if the library
    /// fails.
    pub fn buffer_size(&self, config: &SensorConfig) -> Result<u32, Error> {
        ffi::Config::new(config)?.buffer_size()
    }

    /// Returns `true` if sensor `sensor_id` answers over SPI. Enable the sensor first.
    #[must_use]
    pub fn sensor_connected(&self, sensor_id: u32) -> bool {
        ffi::sensor_connected(sensor_id)
    }

    /// Returns `true` if the library accepts `calibration`, for example after a restore.
    #[must_use]
    pub fn validate_calibration(&self, calibration: &Calibration) -> bool {
        ffi::validate_calibration(calibration)
    }

    /// Returns the sensor temperature at `calibration`, in degrees Celsius.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::CalibrationInfo`] if the library rejects `calibration`.
    pub fn calibration_temperature(&self, calibration: &Calibration) -> Result<i16, Error> {
        ffi::calibration_temperature(calibration)
    }
}

impl Drop for Rss {
    fn drop(&mut self) {
        hal::uninstall();
    }
}

/// Returns the RSS library version, for example `a121-v1.14.0`.
#[must_use]
pub fn version() -> &'static str {
    ffi::version().to_str().unwrap_or("")
}

/// Returns the RSS library version as a number.
#[must_use]
pub fn version_hex() -> u32 {
    ffi::version_hex()
}
