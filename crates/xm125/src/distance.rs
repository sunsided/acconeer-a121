//! The I²C Distance Detector application.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use heapless::Vec;
use xm125_registers::common::MeasureCounter;
use xm125_registers::distance::{
    CloseRangeLeakageCancellation, Command, CommandRegister, DetectorStatus, DistanceResult, End,
    FixedAmplitudeThresholdValue, FixedStrengthThresholdValue, MAX_PEAKS, MaxProfile,
    MaxProfileRegister, MaxStepLength, NumFramesRecordedThreshold, PeakSorting,
    PeakSortingRegister, ReflectorShape, ReflectorShapeRegister, SignalQuality, Start,
    ThresholdMethod, ThresholdMethodRegister, ThresholdSensitivity,
};
use xm125_registers::prelude::*;

use crate::{Error, PollLimits, Xm125};

/// Configuration of the distance detector. The defaults are the module's power-up values.
///
/// Values that the RSS API takes as floats are milli-units here, as in the registers.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DistanceConfig {
    /// Start of the measured interval, in millimeters. Must be less than `end_mm`.
    pub start_mm: u32,
    /// End of the measured interval, in millimeters.
    pub end_mm: u32,
    /// Largest step length in base points. 0 derives it from the profile.
    pub max_step_length: u32,
    /// Enables the close range leakage cancellation.
    pub close_range_leakage_cancellation: bool,
    /// Signal quality in milli-dB. Higher is better SNR and more power.
    pub signal_quality_mdb: i32,
    /// Longest pulse profile the detector may use.
    pub max_profile: MaxProfile,
    /// How peaks are separated from noise.
    pub threshold_method: ThresholdMethod,
    /// Order of the reported peaks.
    pub peak_sorting: PeakSorting,
    /// Frames to record for [`ThresholdMethod::Recorded`].
    pub num_frames_recorded_threshold: u32,
    /// Threshold for [`ThresholdMethod::FixedAmplitude`], in milli-units.
    pub fixed_amplitude_threshold: u32,
    /// Threshold sensitivity, 0 to 1000.
    pub threshold_sensitivity: u32,
    /// Expected reflector shape.
    pub reflector_shape: ReflectorShape,
    /// Threshold for [`ThresholdMethod::FixedStrength`], in milli-dB.
    pub fixed_strength_threshold_mdb: i32,
}

impl Default for DistanceConfig {
    fn default() -> Self {
        Self {
            start_mm: 250,
            end_mm: 3000,
            max_step_length: 0,
            close_range_leakage_cancellation: true,
            signal_quality_mdb: 20_800,
            max_profile: MaxProfile::Profile5,
            threshold_method: ThresholdMethod::Cfar,
            peak_sorting: PeakSorting::Strongest,
            num_frames_recorded_threshold: 100,
            fixed_amplitude_threshold: 100_000,
            threshold_sensitivity: 500,
            reflector_shape: ReflectorShape::Generic,
            fixed_strength_threshold_mdb: 0,
        }
    }
}

/// One detected distance.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Peak {
    /// Distance in millimeters.
    pub distance_mm: u32,
    /// Reflective strength in milli-dB.
    pub strength_mdb: i32,
}

/// Result of one distance measurement.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    /// Detected peaks, in the configured order.
    pub peaks: Vec<Peak, MAX_PEAKS>,
    /// An object can be near the start of the interval, where the detector is blind.
    pub near_start_edge: bool,
    /// The sensor needs [`DistanceDetector::recalibrate`] before the next measurement.
    pub calibration_needed: bool,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

/// Handle of a module that runs the I²C Distance Detector application.
#[derive(Debug)]
pub struct DistanceDetector<I2C> {
    /// The module.
    device: Xm125<I2C>,
    /// Bounds for busy waits.
    limits: PollLimits,
}

impl<I2C: I2c> DistanceDetector<I2C> {
    /// Wraps a module whose application ID was checked.
    pub(crate) fn new(device: Xm125<I2C>) -> Self {
        Self {
            device,
            limits: PollLimits::default(),
        }
    }

    /// Sets the bounds for busy waits.
    pub fn set_poll_limits(&mut self, limits: PollLimits) {
        self.limits = limits;
    }

    /// Returns the module, for raw register access.
    pub fn device(&mut self) -> &mut Xm125<I2C> {
        &mut self.device
    }

    /// Reads the detector status.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn status(&mut self) -> Result<DetectorStatus, Error<I2C::Error>> {
        self.device.read_register::<DetectorStatus>()
    }

    /// Writes the configuration, applies it and calibrates sensor and detector.
    ///
    /// The configuration is locked afterwards; call [`DistanceDetector::reset_module`]
    /// to change it.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if the start is not before the end,
    /// [`Error::AlreadyConfigured`] if a configuration was applied before,
    /// [`Error::Detector`] if setup or calibration fails, [`Error::Timeout`] and bus errors.
    pub fn configure<D: DelayNs>(
        &mut self,
        config: &DistanceConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        if config.start_mm >= config.end_mm {
            return Err(Error::InvalidConfig);
        }

        let status = self.wait_not_busy(delay)?;
        if status.config_apply_ok() {
            return Err(Error::AlreadyConfigured);
        }

        self.write_config(config)?;
        self.run(Command::ApplyConfigAndCalibrate, delay)?;

        let status = self.status()?;
        if status.is_configured() {
            Ok(())
        } else {
            Err(Error::Detector(status))
        }
    }

    /// Measures the distance and reads all peaks in one burst.
    ///
    /// # Errors
    ///
    /// Returns [`Error::MeasureFailed`] if the module reports a failed measurement,
    /// [`Error::Detector`], [`Error::Timeout`] and bus errors.
    pub fn measure<D: DelayNs>(&mut self, delay: &mut D) -> Result<Measurement, Error<I2C::Error>> {
        self.run(Command::MeasureDistance, delay)?;

        // Result register, ten distances and ten strengths are consecutive.
        let mut raw = [0_u32; 1 + 2 * MAX_PEAKS];
        self.device.read_block(DistanceResult::ADDRESS, &mut raw)?;
        let result = DistanceResult::from_bits(raw[0]);
        if result.measure_distance_error() {
            return Err(Error::MeasureFailed);
        }

        let count = usize::from(result.num_distances()).min(MAX_PEAKS);
        let peaks = (0..count)
            .map(|i| Peak {
                distance_mm: raw[1 + i],
                strength_mdb: raw[1 + MAX_PEAKS + i].cast_signed(),
            })
            .collect();

        Ok(Measurement {
            peaks,
            near_start_edge: result.near_start_edge(),
            calibration_needed: result.calibration_needed(),
            temperature: result.temperature(),
        })
    }

    /// Calibrates again, after [`Measurement::calibration_needed`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::Detector`], [`Error::Timeout`] and bus errors.
    pub fn recalibrate<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.run(Command::Recalibrate, delay)
    }

    /// Reads the number of measurements since the module started.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn measure_counter(&mut self) -> Result<u32, Error<I2C::Error>> {
        Ok(self.device.read_register::<MeasureCounter>()?.0)
    }

    /// Restarts the module, which drops the configuration, and returns the plain module.
    ///
    /// The module needs a moment to restart; wait for `MCU_INT` or retry the next read.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn reset_module(mut self) -> Result<Xm125<I2C>, Error<I2C::Error>> {
        self.device
            .write_register(CommandRegister(Command::ResetModule))?;
        Ok(self.device)
    }

    /// Writes all configuration registers.
    fn write_config(&mut self, config: &DistanceConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.device;
        device.write_register(Start(config.start_mm))?;
        device.write_register(End(config.end_mm))?;
        device.write_register(MaxStepLength(config.max_step_length))?;
        device.write_register(CloseRangeLeakageCancellation(
            config.close_range_leakage_cancellation,
        ))?;
        device.write_register(SignalQuality(config.signal_quality_mdb))?;
        device.write_register(MaxProfileRegister(config.max_profile))?;
        device.write_register(ThresholdMethodRegister(config.threshold_method))?;
        device.write_register(PeakSortingRegister(config.peak_sorting))?;
        device.write_register(NumFramesRecordedThreshold(
            config.num_frames_recorded_threshold,
        ))?;
        device.write_register(FixedAmplitudeThresholdValue(
            config.fixed_amplitude_threshold,
        ))?;
        device.write_register(ThresholdSensitivity(config.threshold_sensitivity))?;
        device.write_register(ReflectorShapeRegister(config.reflector_shape))?;
        device.write_register(FixedStrengthThresholdValue(
            config.fixed_strength_threshold_mdb,
        ))
    }

    /// Waits until the module is idle, writes a command and waits until it ends.
    fn run<D: DelayNs>(
        &mut self,
        command: Command,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        self.wait_not_busy(delay)?;
        self.device.write_register(CommandRegister(command))?;
        self.wait_not_busy(delay)?;

        Ok(())
    }

    /// Polls the status until `busy` clears. Fails on error bits or after the poll limit.
    fn wait_not_busy<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<DetectorStatus, Error<I2C::Error>> {
        for _ in 0..self.limits.max_polls {
            let status = self.status()?;
            if status.has_error() {
                return Err(Error::Detector(status));
            }

            if !status.busy() {
                return Ok(status);
            }

            delay.delay_us(self.limits.interval_us);
        }

        Err(Error::Timeout)
    }
}
