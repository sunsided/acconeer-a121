//! The I²C Cargo Example Application.
//!
//! The application measures on command only. [`CargoApp::measure_utilization`] measures
//! the fill level of a container once, and [`CargoApp::measure_presence`] runs one presence
//! burst of about 5 s. Each kind of measurement needs to be activated in the
//! [`CargoConfig`].
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Fresh
//!     Fresh --> Configured: configure()
//!     Configured --> Configured: measure_utilization() / measure_presence()
//!     Configured --> Fresh: reconfigure() restarts the module
//! ```

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use xm125_registers::cargo::{
    ActivatePresence, ActivateUtilizationLevel, ActualPresenceUpdateRate, ApplicationStatus,
    Command, CommandRegister, ContainerSize, ContainerSizeRegister,
    PresenceInterDetectionThreshold, PresenceIntraDetectionThreshold, PresenceSignalQuality,
    PresenceSweepsPerFrame, PresenceUpdateRate, ResultHeader, UtilizationSignalQuality,
    UtilizationThresholdSensitivity,
};
use xm125_registers::prelude::*;

use crate::app::App;
use crate::units::milli_unsigned;
use crate::{Error, PollLimits, Sensitivity, SignalQuality, Xm125};

/// Extra wait for the presence burst, in microseconds. The burst lasts about 5 s; the
/// margin covers the setup of the burst.
const PRESENCE_BURST_US: u32 = 10_000_000;

/// Configuration of the cargo application.
///
/// The user guide gives no power-up values for the tuning registers. Each `Option` field
/// is written only if it is `Some`; `None` keeps the module's own value. The container
/// size and the two activation flags are always written.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CargoConfig {
    /// Size of the container, which sets the length of the fill level scale.
    pub container_size: ContainerSize,
    /// Enables [`CargoApp::measure_utilization`].
    pub utilization_enabled: bool,
    /// Enables [`CargoApp::measure_presence`].
    pub presence_enabled: bool,
    /// Signal quality of the fill level measurement. Must not be negative.
    pub utilization_signal_quality: Option<SignalQuality>,
    /// Threshold sensitivity of the fill level measurement.
    pub utilization_threshold_sensitivity: Option<Sensitivity>,
    /// Frame rate of the presence burst, in millihertz. Must not be 0.
    pub presence_update_rate_millihz: Option<u32>,
    /// Sweeps in each presence frame. Must not be 0.
    pub presence_sweeps_per_frame: Option<u32>,
    /// Signal quality of the presence burst. Must not be negative.
    pub presence_signal_quality: Option<SignalQuality>,
    /// Detection threshold for slow motion, in milli-units.
    pub presence_inter_detection_threshold: Option<u32>,
    /// Detection threshold for fast motion, in milli-units.
    pub presence_intra_detection_threshold: Option<u32>,
}

impl Default for CargoConfig {
    /// A 20 ft container with the fill level measurement only, and the module's own tuning.
    fn default() -> Self {
        Self::new(ContainerSize::Feet20)
    }
}

impl CargoConfig {
    /// Creates a configuration for `container_size` with the fill level measurement only,
    /// and the module's own tuning.
    ///
    /// ```
    /// use xm125::CargoConfig;
    /// use xm125::registers::cargo::ContainerSize;
    ///
    /// let config = CargoConfig::new(ContainerSize::Feet40)
    ///     .with_presence(true)
    ///     .with_presence_update_rate_hz(6.0)
    ///     .with_utilization_threshold_sensitivity(0.7);
    /// assert_eq!(config.presence_update_rate_millihz, Some(6_000));
    /// assert_eq!(config.validate::<()>(), Ok(()));
    /// ```
    #[must_use]
    pub const fn new(container_size: ContainerSize) -> Self {
        Self {
            container_size,
            utilization_enabled: true,
            presence_enabled: false,
            utilization_signal_quality: None,
            utilization_threshold_sensitivity: None,
            presence_update_rate_millihz: None,
            presence_sweeps_per_frame: None,
            presence_signal_quality: None,
            presence_inter_detection_threshold: None,
            presence_intra_detection_threshold: None,
        }
    }

    /// Enables or disables the fill level measurement. Default enabled.
    #[must_use]
    pub const fn with_utilization(mut self, enabled: bool) -> Self {
        self.utilization_enabled = enabled;
        self
    }

    /// Enables or disables the presence burst. Default disabled.
    #[must_use]
    pub const fn with_presence(mut self, enabled: bool) -> Self {
        self.presence_enabled = enabled;
        self
    }

    /// Sets the signal quality of the fill level measurement. A plain `f32` is in dB.
    #[must_use]
    pub fn with_utilization_signal_quality(mut self, quality: impl Into<SignalQuality>) -> Self {
        self.utilization_signal_quality = Some(quality.into());
        self
    }

    /// Sets the threshold sensitivity of the fill level measurement. A plain `f32` is a
    /// fraction from 0.0 to 1.0.
    #[must_use]
    pub fn with_utilization_threshold_sensitivity(
        mut self,
        sensitivity: impl Into<Sensitivity>,
    ) -> Self {
        self.utilization_threshold_sensitivity = Some(sensitivity.into());
        self
    }

    /// Sets the frame rate of the presence burst, in Hz, rounded to millihertz. Negative
    /// values and NaN become 0, which [`CargoConfig::validate`] rejects.
    #[must_use]
    pub fn with_presence_update_rate_hz(mut self, hz: f32) -> Self {
        self.presence_update_rate_millihz = Some(milli_unsigned(hz));
        self
    }

    /// Sets the sweeps in each presence frame.
    #[must_use]
    pub const fn with_presence_sweeps_per_frame(mut self, sweeps: u32) -> Self {
        self.presence_sweeps_per_frame = Some(sweeps);
        self
    }

    /// Sets the signal quality of the presence burst. A plain `f32` is in dB.
    #[must_use]
    pub fn with_presence_signal_quality(mut self, quality: impl Into<SignalQuality>) -> Self {
        self.presence_signal_quality = Some(quality.into());
        self
    }

    /// Sets the detection thresholds of the presence burst: slow motion (`inter`) and fast
    /// motion (`intra`). Lower values detect more.
    #[must_use]
    pub fn with_presence_thresholds(mut self, inter: f32, intra: f32) -> Self {
        self.presence_inter_detection_threshold = Some(milli_unsigned(inter));
        self.presence_intra_detection_threshold = Some(milli_unsigned(intra));
        self
    }

    /// Checks the values that the module would reject or misread.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if both measurements are disabled, a signal quality
    /// is negative, or the presence update rate or sweeps per frame is 0.
    pub fn validate<E>(&self) -> Result<(), Error<E>> {
        let non_negative =
            |quality: Option<SignalQuality>| quality.is_none_or(|quality| quality.millidb() >= 0);

        let valid = (self.utilization_enabled || self.presence_enabled)
            && non_negative(self.utilization_signal_quality)
            && non_negative(self.presence_signal_quality)
            && self.presence_update_rate_millihz != Some(0)
            && self.presence_sweeps_per_frame != Some(0);

        if valid {
            Ok(())
        } else {
            Err(Error::InvalidConfig)
        }
    }
}

/// Result of one fill level measurement.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Utilization {
    /// Distance from the sensor to the detected cargo, in millimeters.
    pub distance_mm: u32,
    /// Fill level, in millimeters: the distance from the cargo to the back of the
    /// container.
    pub level_mm: u32,
    /// Fill level, in percent of the container length.
    pub level_percent: u32,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

/// Result of one presence burst.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CargoPresence {
    /// The burst detected presence.
    pub detected: bool,
    /// Largest slow motion score of the burst, in milli-units.
    pub max_inter_score: u32,
    /// Largest fast motion score of the burst, in milli-units.
    pub max_intra_score: u32,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

/// Handle of a module that runs the I²C Cargo Example Application.
#[derive(Debug)]
pub struct CargoApp<I2C> {
    /// The module and the shared command flow.
    app: App<I2C, ApplicationStatus>,
}

impl<I2C: I2c> CargoApp<I2C> {
    /// Wraps a module whose application ID was checked.
    pub(crate) fn new(device: Xm125<I2C>) -> Self {
        Self {
            app: App::new(device),
        }
    }

    /// Sets the bounds for busy waits. [`CargoApp::measure_presence`] waits up to 10 s
    /// longer than these bounds allow, for the burst.
    pub fn set_poll_limits(&mut self, limits: PollLimits) {
        self.app.limits = limits;
    }

    /// Returns the bounds for busy waits, for the Kani proofs.
    #[cfg(kani)]
    pub(crate) fn poll_limits(&self) -> PollLimits {
        self.app.limits
    }

    /// Returns the module, for raw register access.
    pub fn device(&mut self) -> &mut Xm125<I2C> {
        &mut self.app.device
    }

    /// Reads the application status.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn status(&mut self) -> Result<ApplicationStatus, Error<I2C::Error>> {
        self.app.status()
    }

    /// Writes the configuration and applies it.
    ///
    /// The configuration is locked afterwards. To change it, or when the module may still
    /// hold a configuration from an earlier run of the host, use [`CargoApp::reconfigure`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if [`CargoConfig::validate`] fails,
    /// [`Error::AlreadyConfigured`] if a configuration was applied before, [`Error::Cargo`]
    /// if the module rejects the configuration, [`Error::Timeout`] and bus errors.
    pub fn configure<D: DelayNs>(
        &mut self,
        config: &CargoConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;
        self.app.ensure_unconfigured(delay)?;
        self.write_config(config)?;
        self.app
            .apply(CommandRegister(Command::ApplyConfiguration), delay)
    }

    /// Applies `config` whatever state the module is in.
    ///
    /// A reset of the host does not reset the module, so it can still hold a locked
    /// configuration or an error from an earlier run. In these cases this restarts the
    /// module, waits until it answers again, and then configures it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`CargoApp::configure`], [`Error::WrongApplication`] if another
    /// application answers after the restart, and [`Error::Timeout`] if the module does not
    /// answer within the [`PollLimits`].
    pub fn reconfigure<D: DelayNs>(
        &mut self,
        config: &CargoConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;
        self.app.make_configurable(delay)?;
        self.configure(config, delay)
    }

    /// Measures the fill level once and reads the result.
    ///
    /// # Errors
    ///
    /// Returns [`Error::MeasureFailed`] if the module reports no valid result (the
    /// measurement is not enabled in the configuration), [`Error::Cargo`] if the module
    /// reports an error, for example without a configuration, [`Error::Timeout`] and bus
    /// errors.
    pub fn measure_utilization<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<Utilization, Error<I2C::Error>> {
        self.app
            .run(CommandRegister(Command::MeasureUtilizationLevel), delay)?;

        let (header, [distance_mm, level_mm, level_percent, ..]) = self.read_results()?;
        if !header.utilization_level_valid() {
            return Err(Error::MeasureFailed);
        }

        Ok(Utilization {
            distance_mm,
            level_mm,
            level_percent,
            temperature: header.temperature(),
        })
    }

    /// Runs one presence burst of about 5 s and reads the result. This blocks until the
    /// burst ends.
    ///
    /// # Errors
    ///
    /// Returns [`Error::MeasureFailed`] if the module reports no valid result (presence is
    /// not enabled in the configuration), [`Error::Cargo`] if the module reports an error,
    /// [`Error::Timeout`] and bus errors.
    pub fn measure_presence<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<CargoPresence, Error<I2C::Error>> {
        let limits = self.app.limits;
        let burst_polls = PRESENCE_BURST_US / limits.interval_us.max(1);
        self.app.limits.max_polls = limits.max_polls.saturating_add(burst_polls);
        let ran = self
            .app
            .run(CommandRegister(Command::MeasurePresence), delay);
        self.app.limits = limits;
        ran?;

        let (header, [.., detected, max_inter_score, max_intra_score]) = self.read_results()?;
        if !header.presence_valid() {
            return Err(Error::MeasureFailed);
        }

        Ok(CargoPresence {
            detected: detected != 0,
            max_inter_score,
            max_intra_score,
            temperature: header.temperature(),
        })
    }

    /// Reads the frame rate that the last presence burst achieved, in millihertz.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn actual_presence_update_rate_millihz(&mut self) -> Result<u32, Error<I2C::Error>> {
        Ok(self
            .app
            .device
            .read_register::<ActualPresenceUpdateRate>()?
            .0)
    }

    /// Reads the number of measurements since the module started.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn measure_counter(&mut self) -> Result<u32, Error<I2C::Error>> {
        self.app.measure_counter()
    }

    /// Restarts the module, which drops the configuration, and returns the plain module.
    ///
    /// The module needs a moment to restart; wait for `MCU_INT` or retry the next read.
    /// The module ignores the reset while a command is still running, and this method does
    /// not wait for that; `reconfigure` waits for an idle module and checks the restart.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn reset_module(self) -> Result<Xm125<I2C>, Error<I2C::Error>> {
        self.app.reset_module()
    }

    /// Reads the result header and the six result registers after it in one burst.
    fn read_results(&mut self) -> Result<(ResultHeader, [u32; 6]), Error<I2C::Error>> {
        let mut raw = [0_u32; 7];
        self.app
            .device
            .read_block(ResultHeader::ADDRESS, &mut raw)?;
        // Not `let [header, values @ ..]`: Kani does not support sub-array bindings.
        let mut values = [0_u32; 6];
        values.copy_from_slice(&raw[1..]);

        Ok((ResultHeader::from_bits(raw[0]), values))
    }

    /// Writes all configuration registers.
    fn write_config(&mut self, config: &CargoConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(ContainerSizeRegister(config.container_size))?;
        device.write_register(ActivateUtilizationLevel(config.utilization_enabled))?;
        device.write_register(ActivatePresence(config.presence_enabled))?;

        self.write_utilization_tuning(config)?;
        self.write_presence_tuning(config)
    }

    /// Writes the tuning registers of the fill level measurement that the config sets.
    fn write_utilization_tuning(&mut self, config: &CargoConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        if let Some(quality) = config.utilization_signal_quality {
            device.write_register(UtilizationSignalQuality(millidb(quality)?))?;
        }

        if let Some(sensitivity) = config.utilization_threshold_sensitivity {
            device.write_register(UtilizationThresholdSensitivity(u32::from(
                sensitivity.permille(),
            )))?;
        }

        Ok(())
    }

    /// Writes the tuning registers of the presence burst that the config sets.
    fn write_presence_tuning(&mut self, config: &CargoConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        if let Some(rate) = config.presence_update_rate_millihz {
            device.write_register(PresenceUpdateRate(rate))?;
        }

        if let Some(sweeps) = config.presence_sweeps_per_frame {
            device.write_register(PresenceSweepsPerFrame(sweeps))?;
        }

        if let Some(quality) = config.presence_signal_quality {
            device.write_register(PresenceSignalQuality(millidb(quality)?))?;
        }

        if let Some(threshold) = config.presence_inter_detection_threshold {
            device.write_register(PresenceInterDetectionThreshold(threshold))?;
        }

        if let Some(threshold) = config.presence_intra_detection_threshold {
            device.write_register(PresenceIntraDetectionThreshold(threshold))?;
        }

        Ok(())
    }
}

/// Converts a signal quality to the unsigned milli-dB of the cargo registers.
fn millidb<E>(quality: SignalQuality) -> Result<u32, Error<E>> {
    u32::try_from(quality.millidb()).map_err(|_| Error::InvalidConfig)
}
