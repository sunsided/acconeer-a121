//! The presence detector on one sensor.

use core::marker::PhantomData;

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

use super::{Config, DetectorMetadata, DetectorResult};
use crate::ffi::presence::{PresenceConfig, PresenceHandle};
use crate::sensor::check_size;
use crate::{Calibration, Error, Idle, Rss, Sensor};

/// Acconeer's presence detector, for one sensor.
///
/// The detector owns its config. [`Detector::prepare`] sets up the sensor in the
/// [`Idle`] state with the settings that the detector chose; after that,
/// [`Detector::measure`] reads frames. Do not prepare the sensor in other ways in between.
///
/// # Examples
///
/// ```ignore
/// let config = presence::Config {
///     start_m: Some(0.3),
///     end_m: Some(2.5),
///     frame_rate_hz: Some(10.0),
///     ..presence::Config::default()
/// };
/// let mut detector = presence::Detector::new(&rss, &config)?;
/// // The buffer must hold `detector.buffer_size()` bytes.
/// let mut sensor = Sensor::create(&rss, 1, &mut pins)?;
/// let sensor_cal = sensor.calibrate(buffer.as_mut_slice(), 2000)?;
/// detector.prepare(&mut sensor, &sensor_cal, buffer.as_mut_slice())?;
///
/// loop {
///     let result = detector.measure(&mut sensor, buffer.as_mut_slice(), 2000)?;
///     if result.info.calibration_needed {
///         let sensor_cal = sensor.calibrate(buffer.as_mut_slice(), 2000)?;
///         detector.prepare(&mut sensor, &sensor_cal, buffer.as_mut_slice())?;
///     }
/// }
/// ```
pub struct Detector<'a> {
    /// The library config. Prepare needs it.
    config: PresenceConfig,
    /// The library detector.
    handle: PresenceHandle,
    /// The layout that the detector chose.
    metadata: DetectorMetadata,
    /// Radar buffer size in bytes for all calls.
    buffer_size: u32,
    /// The library must stay registered while the detector exists.
    _rss: PhantomData<&'a Rss>,
}

impl<'a> Detector<'a> {
    /// Creates the detector for `config`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidParameter`] if `config` is not valid, or [`Error::Rss`] if
    /// the library rejects the config or is out of memory.
    pub fn new(_rss: &'a Rss, config: &Config) -> Result<Self, Error> {
        let mut config = PresenceConfig::new(config)?;
        let (handle, metadata) = PresenceHandle::create(&mut config)?;
        let buffer_size = handle.buffer_size()?;

        Ok(Self {
            config,
            handle,
            metadata,
            buffer_size,
            _rss: PhantomData,
        })
    }

    /// Returns the radar buffer size in bytes that all calls need, sensor calibration
    /// included.
    #[must_use]
    pub fn buffer_size(&self) -> u32 {
        self.buffer_size
    }

    /// Returns the measurement layout that the detector chose.
    #[must_use]
    pub fn metadata(&self) -> &DetectorMetadata {
        &self.metadata
    }

    /// Returns the distance in meters of distance point `index`, subsweeps included.
    #[must_use]
    pub fn distance_m(&self, index: u16) -> f32 {
        self.handle.distance_m(index)
    }

    /// Writes the detector config to the library log.
    pub fn log_config(&mut self) {
        self.config.log();
    }

    /// Resets the detector filters, for example after a pause in the measurements.
    pub fn reset_filters(&self) {
        self.handle.reset_filters();
    }

    /// Prepares the sensor for the measurements of the detector.
    ///
    /// Call it once before [`Detector::measure`], and again after each new sensor
    /// calibration.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`], [`Error::BufferMisaligned`], [`Error::Spi`] or
    /// [`Operation::PresencePrepare`](crate::Operation::PresencePrepare).
    pub fn prepare<E, I, D>(
        &mut self,
        sensor: &mut Sensor<'_, E, I, D, Idle>,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
    ) -> Result<(), Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        check_size(buffer, self.buffer_size)?;
        let (sensor, _) = sensor.parts();

        self.handle
            .prepare(&mut self.config, sensor, sensor_calibration, buffer)
    }

    /// Measures one frame and returns the detector result.
    ///
    /// The depthwise scores of the result lie in `buffer`. `timeout_ms` limits the
    /// interrupt wait.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`], [`Error::BufferMisaligned`], [`Error::Pin`],
    /// [`Error::InterruptTimeout`], [`Error::Spi`], [`Error::InvalidFrame`], or
    /// [`Error::Rss`] for the measure, read and process calls.
    pub fn measure<'b, E, I, D>(
        &mut self,
        sensor: &mut Sensor<'_, E, I, D, Idle>,
        buffer: &'b mut [u8],
        timeout_ms: u32,
    ) -> Result<DetectorResult<'b>, Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        check_size(buffer, self.buffer_size)?;
        let (sensor, pins) = sensor.parts();

        sensor.measure()?;
        pins.wait_for_interrupt(timeout_ms)?;
        sensor.read(buffer)?;

        self.handle.process(buffer)
    }
}
