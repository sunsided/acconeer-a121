//! The I²C Distance Detector application.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use heapless::Vec;
use xm125_registers::common::{ApplicationId, MeasureCounter};
use xm125_registers::distance::{
    CloseRangeLeakageCancellation, Command, CommandRegister, DetectorStatus, DistanceResult, End,
    FixedAmplitudeThresholdValue, FixedStrengthThresholdValue, MAX_PEAKS, MaxProfile,
    MaxProfileRegister, MaxStepLength, NumFramesRecordedThreshold, PeakSorting,
    PeakSortingRegister, ReflectorShape, ReflectorShapeRegister,
    SignalQuality as SignalQualityRegister, Start, ThresholdMethod, ThresholdMethodRegister,
    ThresholdSensitivity as ThresholdSensitivityRegister,
};
use xm125_registers::prelude::*;

use crate::units::milli_signed;
use crate::{Error, PollLimits, Sensitivity, SignalQuality, Xm125};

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
    /// Signal quality. Higher is better SNR and more power.
    pub signal_quality: SignalQuality,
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
    /// Threshold sensitivity, from fewest (0.0) to most (1.0) detections.
    pub threshold_sensitivity: Sensitivity,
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
            signal_quality: SignalQuality::DEFAULT,
            max_profile: MaxProfile::Profile5,
            threshold_method: ThresholdMethod::Cfar,
            peak_sorting: PeakSorting::Strongest,
            num_frames_recorded_threshold: 100,
            fixed_amplitude_threshold: 100_000,
            threshold_sensitivity: Sensitivity::DEFAULT,
            reflector_shape: ReflectorShape::Generic,
            fixed_strength_threshold_mdb: 0,
        }
    }
}

impl DistanceConfig {
    /// Creates the power-up configuration with another measured interval, in millimeters.
    ///
    /// ```
    /// use xm125::DistanceConfig;
    ///
    /// let config = DistanceConfig::new(200, 2000)
    ///     .with_threshold_sensitivity(0.8)
    ///     .with_signal_quality(30.0);
    /// assert_eq!(config.threshold_sensitivity.permille(), 800);
    /// assert_eq!(config.signal_quality.millidb(), 30_000);
    /// ```
    #[must_use]
    pub fn new(start_mm: u32, end_mm: u32) -> Self {
        Self::default().with_range_mm(start_mm, end_mm)
    }

    /// Sets the measured interval, in millimeters. The start must be less than the end.
    #[must_use]
    pub const fn with_range_mm(mut self, start_mm: u32, end_mm: u32) -> Self {
        self.start_mm = start_mm;
        self.end_mm = end_mm;
        self
    }

    /// Sets the threshold sensitivity. A plain `f32` is a fraction from 0.0 (fewest
    /// detections) to 1.0 (most detections), clamped; see [`Sensitivity`]. Default 0.5.
    ///
    /// Raise it for weak reflectors such as a hand beyond half a meter; lower it if peaks
    /// appear without a target.
    #[must_use]
    pub fn with_threshold_sensitivity(mut self, sensitivity: impl Into<Sensitivity>) -> Self {
        self.threshold_sensitivity = sensitivity.into();
        self
    }

    /// Sets the signal quality. A plain `f32` is in dB; see [`SignalQuality`]. Higher values
    /// average more samples per point (more HWAAS): better SNR, longer measurements, more
    /// power. Default 20.8 dB.
    #[must_use]
    pub fn with_signal_quality(mut self, quality: impl Into<SignalQuality>) -> Self {
        self.signal_quality = quality.into();
        self
    }

    /// Sets the longest pulse profile the detector may use. Longer profiles reach farther
    /// and resolve worse. Default [`MaxProfile::Profile5`].
    #[must_use]
    pub const fn with_max_profile(mut self, profile: MaxProfile) -> Self {
        self.max_profile = profile;
        self
    }

    /// Sets the order of the reported peaks. Default [`PeakSorting::Strongest`].
    #[must_use]
    pub const fn with_peak_sorting(mut self, sorting: PeakSorting) -> Self {
        self.peak_sorting = sorting;
        self
    }

    /// Sets the expected reflector shape. Default [`ReflectorShape::Generic`].
    #[must_use]
    pub const fn with_reflector_shape(mut self, shape: ReflectorShape) -> Self {
        self.reflector_shape = shape;
        self
    }

    /// Enables or disables the close range leakage cancellation. Default enabled.
    #[must_use]
    pub const fn with_close_range_leakage_cancellation(mut self, enabled: bool) -> Self {
        self.close_range_leakage_cancellation = enabled;
        self
    }

    /// Uses a constant false alarm rate threshold (the default method).
    #[must_use]
    pub const fn with_cfar_threshold(mut self) -> Self {
        self.threshold_method = ThresholdMethod::Cfar;
        self
    }

    /// Uses a threshold recorded over `frames` frames without targets in the interval.
    #[must_use]
    pub const fn with_recorded_threshold(mut self, frames: u32) -> Self {
        self.threshold_method = ThresholdMethod::Recorded;
        self.num_frames_recorded_threshold = frames;
        self
    }

    /// Uses a fixed amplitude threshold, in RSS amplitude units.
    #[must_use]
    pub fn with_fixed_amplitude_threshold(mut self, amplitude: f32) -> Self {
        self.threshold_method = ThresholdMethod::FixedAmplitude;
        self.fixed_amplitude_threshold = milli_unsigned(amplitude);
        self
    }

    /// Uses a fixed strength threshold, in dB.
    #[must_use]
    pub fn with_fixed_strength_threshold_db(mut self, strength_db: f32) -> Self {
        self.threshold_method = ThresholdMethod::FixedStrength;
        self.fixed_strength_threshold_mdb = milli_signed(strength_db);
        self
    }

    /// Checks the values that the module would reject or misread.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if the start is not before the end.
    pub fn validate<E>(&self) -> Result<(), Error<E>> {
        if self.start_mm >= self.end_mm {
            return Err(Error::InvalidConfig);
        }

        Ok(())
    }
}

/// Converts a non-negative value to milli-units, rounded. Negative values and NaN become 0;
/// values beyond the range saturate (float-to-integer `as` casts saturate).
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the cast saturates by definition, which is the documented behavior"
)]
fn milli_unsigned(value: f32) -> u32 {
    (value * 1000.0 + 0.5) as u32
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
    /// The configuration is locked afterwards. To change it, or when the module may still
    /// hold a configuration from an earlier run of the host, use
    /// [`DistanceDetector::reconfigure`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if [`DistanceConfig::validate`] fails,
    /// [`Error::AlreadyConfigured`] if a configuration was applied before,
    /// [`Error::Detector`] if setup or calibration fails, [`Error::Timeout`] and bus errors.
    pub fn configure<D: DelayNs>(
        &mut self,
        config: &DistanceConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;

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

    /// Applies `config` whatever state the module is in.
    ///
    /// A reset of the host does not reset the module, so it can still hold a locked
    /// configuration, a running command or an error from an earlier run. In these cases
    /// this restarts the module, waits until it answers again, and then configures it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DistanceDetector::configure`], [`Error::WrongApplication`]
    /// if another application answers after the restart, and [`Error::Timeout`] if the
    /// module does not answer within the [`PollLimits`].
    pub fn reconfigure<D: DelayNs>(
        &mut self,
        config: &DistanceConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;

        let status = self.status()?;
        if status.config_apply_ok() || status.has_error() || status.busy() {
            self.restart(delay)?;
        }

        self.configure(config, delay)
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

    /// Sends `RESET_MODULE` and polls until the restarted module answers with a fresh state.
    ///
    /// The module keeps answering as its old self for a moment after the command, so an
    /// answer alone does not prove the restart. Every reason to restart (an applied
    /// configuration, an error, a busy command) shows in the old status, so the restart is
    /// done once the status has none of them.
    ///
    /// The module rejects every command, `RESET_MODULE` included, while one runs, so a
    /// command left running by an earlier session must end first.
    fn restart<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.wait_idle(delay)?;
        self.device
            .write_register(CommandRegister(Command::ResetModule))?;

        for _ in 0..self.limits.max_polls {
            delay.delay_us(self.limits.interval_us);

            // The module does not acknowledge while it restarts.
            match self.restarted() {
                Ok(true) => return Ok(()),
                Ok(false) | Err(Error::I2c(_)) => {}
                Err(e) => return Err(e),
            }
        }

        Err(Error::Timeout)
    }

    /// Polls the status until no command runs. Unlike [`Self::wait_not_busy`], error bits
    /// do not stop the wait: a restart is the way out of them.
    fn wait_idle<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        for _ in 0..self.limits.max_polls {
            if !self.status()?.busy() {
                return Ok(());
            }

            delay.delay_us(self.limits.interval_us);
        }

        Err(Error::Timeout)
    }

    /// Returns `true` if the module runs the distance detector with a fresh status.
    fn restarted(&mut self) -> Result<bool, Error<I2C::Error>> {
        match self.device.application_id()? {
            ApplicationId::DistanceDetector => {}
            other => return Err(Error::WrongApplication(other)),
        }

        let status = self.status()?;
        Ok(!status.config_apply_ok() && !status.has_error() && !status.busy())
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
        device.write_register(SignalQualityRegister(config.signal_quality.millidb()))?;
        device.write_register(MaxProfileRegister(config.max_profile))?;
        device.write_register(ThresholdMethodRegister(config.threshold_method))?;
        device.write_register(PeakSortingRegister(config.peak_sorting))?;
        device.write_register(NumFramesRecordedThreshold(
            config.num_frames_recorded_threshold,
        ))?;
        device.write_register(FixedAmplitudeThresholdValue(
            config.fixed_amplitude_threshold,
        ))?;
        device.write_register(ThresholdSensitivityRegister(u32::from(
            config.threshold_sensitivity.permille(),
        )))?;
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
