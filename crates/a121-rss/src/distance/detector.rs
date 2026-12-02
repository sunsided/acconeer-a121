//! The distance detector on one sensor.

use core::marker::PhantomData;

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

use super::{Config, DetectorCalibration, DetectorResult};
use crate::ffi::distance::{DistanceConfig, DistanceHandle};
use crate::sensor::{check_size, run_steps};
use crate::{Calibration, Error, Idle, Operation, Rss, Sensor};

/// Largest number of frames that one [`Detector::measure`] call reads.
///
/// The detector needs [`Detector::frames_per_result`] frames for a result; the limit
/// stops a library that never reports a result.
const MAX_FRAMES_PER_MEASURE: u32 = 64;

/// Acconeer's distance detector, for one sensor.
///
/// The detector owns its config. It prepares the sensor itself before each frame, so it
/// takes the sensor in the [`Idle`] state.
///
/// # Examples
///
/// ```ignore
/// let config = distance::Config {
///     start_m: Some(0.25),
///     end_m: Some(3.0),
///     ..distance::Config::default()
/// };
/// let mut detector = distance::Detector::new(&rss, &config)?;
/// // The buffer must hold `detector.buffer_size()` bytes.
/// let mut sensor = Sensor::create(&rss, 1, &mut pins)?;
/// let sensor_cal = sensor.calibrate(buffer.as_mut_slice(), 2000)?;
/// let mut detector_cal = detector.calibrate(&mut sensor, &sensor_cal, buffer.as_mut_slice(), 2000)?;
///
/// loop {
///     let result = detector.measure(&mut sensor, &sensor_cal, &mut detector_cal, buffer.as_mut_slice(), 2000)?;
///     if result.calibration_needed {
///         let sensor_cal = sensor.calibrate(buffer.as_mut_slice(), 2000)?;
///         detector.update_calibration(&mut sensor, &sensor_cal, &mut detector_cal, buffer.as_mut_slice(), 2000)?;
///     }
/// }
/// ```
pub struct Detector<'a> {
    /// The library config. The detector uses it on each prepare.
    config: DistanceConfig,
    /// The library detector.
    handle: DistanceHandle,
    /// Radar buffer size in bytes for all calls.
    buffer_size: u32,
    /// Size in bytes of the static part of a detector calibration.
    static_size: u32,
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
        let config = DistanceConfig::new(config)?;
        let handle = DistanceHandle::create(&config)?;
        let (buffer_size, static_size) = handle.sizes()?;

        Ok(Self {
            config,
            handle,
            buffer_size,
            static_size,
            _rss: PhantomData,
        })
    }

    /// Returns the radar buffer size in bytes that all calls need, sensor calibration
    /// included.
    #[must_use]
    pub fn buffer_size(&self) -> u32 {
        self.buffer_size
    }

    /// Returns the size in bytes of the static part of a detector calibration.
    #[must_use]
    pub fn static_calibration_size(&self) -> u32 {
        self.static_size
    }

    /// Returns the number of frames that the detector measures for one result.
    #[must_use]
    pub fn frames_per_result(&self) -> u8 {
        self.handle.frames_per_result()
    }

    /// Writes the detector config and its sensor configs to the library log.
    pub fn log_config(&self) {
        self.handle.log_config(&self.config);
    }

    /// Runs the full detector calibration and returns its result.
    ///
    /// Calibrate the sensor first and pass its result. The scene in front of the sensor
    /// must be free of reflectors in the range, in particular for close range leakage
    /// cancellation and the recorded threshold. `timeout_ms` limits each interrupt wait.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`], [`Error::BufferMisaligned`], [`Error::Pin`],
    /// [`Error::InterruptTimeout`], [`Error::Spi`] or [`Operation::DistanceCalibrate`].
    pub fn calibrate<E, I, D>(
        &mut self,
        sensor: &mut Sensor<'_, E, I, D, Idle>,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
        timeout_ms: u32,
    ) -> Result<DetectorCalibration, Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        check_size(buffer, self.buffer_size)?;
        let static_len =
            usize::try_from(self.static_size).map_err(|_| Error::Rss(Operation::DistanceSizes))?;
        let mut calibration = DetectorCalibration::zeroed(static_len);
        let (sensor, pins) = sensor.parts();
        let handle = &mut self.handle;

        run_steps(pins, timeout_ms, Operation::DistanceCalibrate, || {
            handle.calibrate_step(sensor, sensor_calibration, buffer, &mut calibration)
        })?;

        Ok(calibration)
    }

    /// Updates the dynamic part of `calibration` after a new sensor calibration.
    ///
    /// Call it when a result reports `calibration_needed`: calibrate the sensor, then pass
    /// its new result here.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`] if the buffer or the static part of `calibration`
    /// is too small, [`Error::BufferMisaligned`], [`Error::Pin`],
    /// [`Error::InterruptTimeout`], [`Error::Spi`] or
    /// [`Operation::DistanceUpdateCalibration`].
    pub fn update_calibration<E, I, D>(
        &mut self,
        sensor: &mut Sensor<'_, E, I, D, Idle>,
        sensor_calibration: &Calibration,
        calibration: &mut DetectorCalibration,
        buffer: &mut [u8],
        timeout_ms: u32,
    ) -> Result<(), Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        check_size(buffer, self.buffer_size)?;
        self.check_static(calibration)?;
        let (sensor, pins) = sensor.parts();
        let handle = &mut self.handle;

        run_steps(
            pins,
            timeout_ms,
            Operation::DistanceUpdateCalibration,
            || handle.update_step(sensor, sensor_calibration, buffer, &mut calibration.dynamic),
        )
    }

    /// Measures frames until the detector has a result, and returns it.
    ///
    /// Each frame is: prepare the sensor, measure, wait for the interrupt, read, process.
    /// `timeout_ms` limits each interrupt wait.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`] if the buffer or the static part of `calibration`
    /// is too small, [`Error::BufferMisaligned`], [`Error::Pin`],
    /// [`Error::InterruptTimeout`], [`Error::Spi`], [`Operation::DistancePrepare`],
    /// [`Operation::Measure`], [`Operation::Read`] or [`Operation::DistanceProcess`].
    pub fn measure<E, I, D>(
        &mut self,
        sensor: &mut Sensor<'_, E, I, D, Idle>,
        sensor_calibration: &Calibration,
        calibration: &mut DetectorCalibration,
        buffer: &mut [u8],
        timeout_ms: u32,
    ) -> Result<DetectorResult, Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        check_size(buffer, self.buffer_size)?;
        self.check_static(calibration)?;
        let (sensor, pins) = sensor.parts();

        for _ in 0..MAX_FRAMES_PER_MEASURE {
            self.handle
                .prepare(&self.config, sensor, sensor_calibration, buffer)?;
            sensor.measure()?;
            pins.wait_for_interrupt(timeout_ms)?;
            sensor.read(buffer)?;
            if let Some(result) = self.handle.process(buffer, calibration)? {
                return Ok(result);
            }
        }

        Err(Error::Rss(Operation::DistanceProcess))
    }

    /// Checks that the static part of `calibration` has the size of this detector.
    ///
    /// The library reads the static part without a size, so a short one must not reach it.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`] if the static part is too small.
    fn check_static(&self, calibration: &DetectorCalibration) -> Result<(), Error> {
        let available = u32::try_from(calibration.static_len()).unwrap_or(u32::MAX);
        if available < self.static_size {
            return Err(Error::BufferTooSmall {
                required: self.static_size,
                available,
            });
        }

        Ok(())
    }
}
