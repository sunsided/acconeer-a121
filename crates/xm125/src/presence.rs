//! The I²C Presence Detector application.
//!
//! The detector measures frames on its own after [`PresenceDetector::start`], at the
//! configured frame rate, until [`PresenceDetector::stop`]. The host reads the result of
//! the last frame with [`PresenceDetector::read_result`].
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Fresh
//!     Fresh --> Configured: configure()
//!     Configured --> Running: start()
//!     Running --> Running: read_result()
//!     Running --> Configured: stop()
//!     Configured --> Fresh: reconfigure() restarts the module
//!     Running --> Fresh: reconfigure() restarts the module
//! ```

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use xm125_registers::prelude::*;
use xm125_registers::presence::{
    AutoProfileEnabled, AutoStepLengthEnabled, AutomaticSubsweeps, Command, CommandRegister,
    DetectionOnGpio, DetectorStatus, End, FrameRate, Hwaas, InterDetectionEnabled,
    InterDetectionThreshold, InterFrameDeviationTimeConst, InterFrameFastCutoff,
    InterFramePresenceTimeout, InterFrameSlowCutoff, InterOutputTimeConst, IntraDetectionEnabled,
    IntraDetectionThreshold, IntraFrameTimeConst, IntraOutputTimeConst, ManualProfile,
    ManualProfileRegister, ManualStepLength, PresenceActualFrameRate,
    PresenceResult as ResultRegister, ResetFiltersOnPrepare,
    SignalQuality as SignalQualityRegister, Start, SweepsPerFrame,
};

use crate::app::App;
use crate::units::milli_unsigned;
use crate::{Error, PollLimits, SignalQuality, Xm125};

/// Largest inter-frame presence timeout the module accepts, in seconds.
const MAX_PRESENCE_TIMEOUT_S: u32 = 30;

/// Largest number of hardware accelerated average samples of the A121.
const MAX_HWAAS: u32 = 511;

/// Configuration of the presence detector. The defaults are the module's power-up values.
///
/// Values that the RSS API takes as floats are milli-units here, as in the registers. The
/// unit is part of each field name.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[expect(
    clippy::struct_excessive_bools,
    reason = "each bool mirrors one independent boolean register of the module"
)]
pub struct PresenceConfig {
    /// Start of the measured interval, in millimeters. Must be less than `end_mm`.
    pub start_mm: u32,
    /// End of the measured interval, in millimeters.
    pub end_mm: u32,
    /// Frame rate, in millihertz. Must not be 0.
    pub frame_rate_millihz: u32,
    /// Sweeps in each frame. Must not be 0.
    pub sweeps_per_frame: u32,
    /// Enables the detection of fast motion inside a frame.
    pub intra_detection_enabled: bool,
    /// Enables the detection of slow motion between frames.
    pub inter_detection_enabled: bool,
    /// Detection threshold for fast motion, in milli-units.
    pub intra_detection_threshold: u32,
    /// Detection threshold for slow motion, in milli-units.
    pub inter_detection_threshold: u32,
    /// Seconds that the inter-frame score must fall before it falls faster, 0 to 30. 0
    /// disables the timeout.
    pub inter_frame_presence_timeout_s: u32,
    /// Time constant of the filter on the deviation between the fast and slow inter-frame
    /// filters, in milliseconds.
    pub inter_frame_deviation_time_const_ms: u32,
    /// Cutoff of the fast inter-frame low pass filter, in millihertz.
    pub inter_frame_fast_cutoff_millihz: u32,
    /// Cutoff of the slow inter-frame low pass filter, in millihertz.
    pub inter_frame_slow_cutoff_millihz: u32,
    /// Time constant of the intra-frame filter along the distance, in milliseconds.
    pub intra_frame_time_const_ms: u32,
    /// Time constant of the intra-frame output filter, in milliseconds.
    pub intra_output_time_const_ms: u32,
    /// Time constant of the inter-frame output filter, in milliseconds.
    pub inter_output_time_const_ms: u32,
    /// Selects the profile from the start of the interval. When `false`, the detector uses
    /// `manual_profile`.
    pub auto_profile_enabled: bool,
    /// Selects the step length from the profile. When `false`, the detector uses
    /// `manual_step_length`.
    pub auto_step_length_enabled: bool,
    /// Profile for a disabled `auto_profile_enabled`.
    pub manual_profile: ManualProfile,
    /// Step length in base points for a disabled `auto_step_length_enabled`. Must not be 0.
    pub manual_step_length: u32,
    /// Clears the presence filters when the detector starts.
    pub reset_filters_on_prepare: bool,
    /// Hardware accelerated average samples per point, 1 to 511.
    pub hwaas: u32,
    /// Splits the interval into subsweeps with their own settings.
    pub automatic_subsweeps: bool,
    /// Signal quality for automatic subsweeps. Higher is better SNR and more power.
    pub signal_quality: SignalQuality,
    /// Drives `MISC_GPIO0` high while presence is detected, low otherwise.
    pub detection_on_gpio: bool,
}

impl Default for PresenceConfig {
    fn default() -> Self {
        Self {
            start_mm: 300,
            end_mm: 2500,
            frame_rate_millihz: 12_000,
            sweeps_per_frame: 16,
            intra_detection_enabled: true,
            inter_detection_enabled: true,
            intra_detection_threshold: 1300,
            inter_detection_threshold: 1000,
            inter_frame_presence_timeout_s: 3,
            inter_frame_deviation_time_const_ms: 500,
            inter_frame_fast_cutoff_millihz: 6000,
            inter_frame_slow_cutoff_millihz: 200,
            intra_frame_time_const_ms: 150,
            intra_output_time_const_ms: 300,
            inter_output_time_const_ms: 2000,
            auto_profile_enabled: true,
            auto_step_length_enabled: true,
            manual_profile: ManualProfile::Profile4,
            manual_step_length: 72,
            reset_filters_on_prepare: true,
            hwaas: 32,
            automatic_subsweeps: true,
            signal_quality: SignalQuality::PRESENCE_DEFAULT,
            detection_on_gpio: false,
        }
    }
}

impl PresenceConfig {
    /// Creates the power-up configuration with another measured interval, in millimeters.
    ///
    /// ```
    /// use xm125::PresenceConfig;
    ///
    /// let config = PresenceConfig::new(200, 1500)
    ///     .with_frame_rate_hz(5.0)
    ///     .with_intra_detection_threshold(1.6)
    ///     .with_detection_on_gpio(true);
    /// assert_eq!(config.frame_rate_millihz, 5_000);
    /// assert_eq!(config.intra_detection_threshold, 1_600);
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

    /// Sets the frame rate, in Hz, rounded to millihertz. Default 12 Hz. Negative values and
    /// NaN become 0, which [`PresenceConfig::validate`] rejects.
    #[must_use]
    pub fn with_frame_rate_hz(mut self, hz: f32) -> Self {
        self.frame_rate_millihz = milli_unsigned(hz);
        self
    }

    /// Sets the sweeps in each frame. Default 16. More sweeps detect fast motion better and
    /// use more power.
    #[must_use]
    pub const fn with_sweeps_per_frame(mut self, sweeps: u32) -> Self {
        self.sweeps_per_frame = sweeps;
        self
    }

    /// Sets the detection threshold for fast motion. Default 1.3. Lower values detect more.
    #[must_use]
    pub fn with_intra_detection_threshold(mut self, threshold: f32) -> Self {
        self.intra_detection_threshold = milli_unsigned(threshold);
        self
    }

    /// Sets the detection threshold for slow motion. Default 1.0. Lower values detect more.
    #[must_use]
    pub fn with_inter_detection_threshold(mut self, threshold: f32) -> Self {
        self.inter_detection_threshold = milli_unsigned(threshold);
        self
    }

    /// Enables or disables the detection of fast motion. Default enabled.
    #[must_use]
    pub const fn with_intra_detection(mut self, enabled: bool) -> Self {
        self.intra_detection_enabled = enabled;
        self
    }

    /// Enables or disables the detection of slow motion. Default enabled.
    #[must_use]
    pub const fn with_inter_detection(mut self, enabled: bool) -> Self {
        self.inter_detection_enabled = enabled;
        self
    }

    /// Sets the inter-frame presence timeout, in seconds (0 to 30, 0 disables it).
    /// Default 3 s.
    #[must_use]
    pub const fn with_inter_frame_presence_timeout_s(mut self, seconds: u32) -> Self {
        self.inter_frame_presence_timeout_s = seconds;
        self
    }

    /// Sets the signal quality. A plain `f32` is in dB; see [`SignalQuality`]. Default 15 dB.
    #[must_use]
    pub fn with_signal_quality(mut self, quality: impl Into<SignalQuality>) -> Self {
        self.signal_quality = quality.into();
        self
    }

    /// Uses `profile` and disables the automatic profile selection.
    #[must_use]
    pub const fn with_manual_profile(mut self, profile: ManualProfile) -> Self {
        self.auto_profile_enabled = false;
        self.manual_profile = profile;
        self
    }

    /// Uses `step_length` base points and disables the automatic step length selection.
    #[must_use]
    pub const fn with_manual_step_length(mut self, step_length: u32) -> Self {
        self.auto_step_length_enabled = false;
        self.manual_step_length = step_length;
        self
    }

    /// Sets the hardware accelerated average samples per point (1 to 511). Default 32.
    #[must_use]
    pub const fn with_hwaas(mut self, hwaas: u32) -> Self {
        self.hwaas = hwaas;
        self
    }

    /// Drives `MISC_GPIO0` high while presence is detected. Default disabled.
    #[must_use]
    pub const fn with_detection_on_gpio(mut self, enabled: bool) -> Self {
        self.detection_on_gpio = enabled;
        self
    }

    /// Checks the values that the module would reject or misread.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if the start is not before the end, the frame rate,
    /// the sweeps per frame or the manual step length is 0, the presence timeout is above
    /// 30 s, or HWAAS is outside 1 to 511.
    pub fn validate<E>(&self) -> Result<(), Error<E>> {
        let valid = self.start_mm < self.end_mm
            && self.frame_rate_millihz > 0
            && self.sweeps_per_frame > 0
            && self.manual_step_length > 0
            && self.inter_frame_presence_timeout_s <= MAX_PRESENCE_TIMEOUT_S
            && (1..=MAX_HWAAS).contains(&self.hwaas);

        if valid {
            Ok(())
        } else {
            Err(Error::InvalidConfig)
        }
    }
}

/// Result of the last presence detector frame.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PresenceResult {
    /// The last frame detected presence.
    pub detected: bool,
    /// A frame detected presence since the last read. The read clears it in the module.
    pub detected_sticky: bool,
    /// Distance to the presence, in millimeters. Only meaningful if `detected` is set.
    pub distance_mm: u32,
    /// Amount of fast motion, in milli-units. Compare with
    /// [`PresenceConfig::intra_detection_threshold`].
    ///
    /// On hardware the module updates the scores and the distance only while it detects
    /// presence: they read 0 before the first detection and keep their last values afterwards.
    pub intra_score: u32,
    /// Amount of slow motion, in milli-units. Compare with
    /// [`PresenceConfig::inter_detection_threshold`]. Updated like
    /// [`intra_score`](Self::intra_score).
    pub inter_score: u32,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

/// Handle of a module that runs the I²C Presence Detector application.
#[derive(Debug)]
pub struct PresenceDetector<I2C> {
    /// The module and the shared command flow.
    app: App<I2C, DetectorStatus>,
}

impl<I2C: I2c> PresenceDetector<I2C> {
    /// Wraps a module whose application ID was checked.
    pub(crate) fn new(device: Xm125<I2C>) -> Self {
        Self {
            app: App::new(device),
        }
    }

    /// Sets the bounds for busy waits.
    pub fn set_poll_limits(&mut self, limits: PollLimits) {
        self.app.limits = limits;
    }

    /// Returns the module, for raw register access.
    pub fn device(&mut self) -> &mut Xm125<I2C> {
        &mut self.app.device
    }

    /// Reads the detector status.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn status(&mut self) -> Result<DetectorStatus, Error<I2C::Error>> {
        self.app.status()
    }

    /// Writes the configuration and applies it. The detector does not run yet; see
    /// [`PresenceDetector::start`].
    ///
    /// The configuration is locked afterwards. To change it, or when the module may still
    /// hold a configuration from an earlier run of the host, use
    /// [`PresenceDetector::reconfigure`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if [`PresenceConfig::validate`] fails,
    /// [`Error::AlreadyConfigured`] if a configuration was applied before,
    /// [`Error::PresenceDetector`] if the module rejects the configuration,
    /// [`Error::Timeout`] and bus errors.
    pub fn configure<D: DelayNs>(
        &mut self,
        config: &PresenceConfig,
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
    /// configuration, a running detector or an error from an earlier run. In these cases
    /// this restarts the module, waits until it answers again, and then configures it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`PresenceDetector::configure`], [`Error::WrongApplication`]
    /// if another application answers after the restart, and [`Error::Timeout`] if the
    /// module does not answer within the [`PollLimits`].
    pub fn reconfigure<D: DelayNs>(
        &mut self,
        config: &PresenceConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;
        self.app.make_configurable(delay)?;
        self.configure(config, delay)
    }

    /// Starts the detector. It then measures frames at the configured frame rate.
    ///
    /// # Errors
    ///
    /// Returns [`Error::PresenceDetector`] if the module fails to start, for example
    /// without a configuration, [`Error::Timeout`] and bus errors.
    pub fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.app.run(CommandRegister(Command::StartDetector), delay)
    }

    /// Stops the detector. The configuration stays; [`PresenceDetector::start`] resumes.
    ///
    /// # Errors
    ///
    /// Returns [`Error::PresenceDetector`], [`Error::Timeout`] and bus errors.
    pub fn stop<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.app.run(CommandRegister(Command::StopDetector), delay)
    }

    /// Reads the result of the last frame in one burst. The read clears the sticky flag.
    ///
    /// # Errors
    ///
    /// Returns [`Error::MeasureFailed`] if the module reports a detector error (restart it
    /// with [`PresenceDetector::reconfigure`]), and bus errors.
    pub fn read_result(&mut self) -> Result<PresenceResult, Error<I2C::Error>> {
        // Result, distance, intra score and inter score are consecutive.
        let mut raw = [0_u32; 4];
        self.app
            .device
            .read_block(ResultRegister::ADDRESS, &mut raw)?;
        let [flags, distance_mm, intra_score, inter_score] = raw;

        let flags = ResultRegister::from_bits(flags);
        if flags.detector_error() {
            return Err(Error::MeasureFailed);
        }

        Ok(PresenceResult {
            detected: flags.presence_detected(),
            detected_sticky: flags.presence_detected_sticky(),
            distance_mm,
            intra_score,
            inter_score,
            temperature: flags.temperature(),
        })
    }

    /// Reads the frame rate that the running detector achieves, in millihertz.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn actual_frame_rate_millihz(&mut self) -> Result<u32, Error<I2C::Error>> {
        Ok(self
            .app
            .device
            .read_register::<PresenceActualFrameRate>()?
            .0)
    }

    /// Reads the number of frames since the module started.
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

    /// Writes all configuration registers.
    fn write_config(&mut self, config: &PresenceConfig) -> Result<(), Error<I2C::Error>> {
        self.write_detection(config)?;
        self.write_filters(config)?;
        self.write_sweep(config)
    }

    /// Writes the frame and detection registers.
    fn write_detection(&mut self, config: &PresenceConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(Start(config.start_mm))?;
        device.write_register(End(config.end_mm))?;
        device.write_register(FrameRate(config.frame_rate_millihz))?;
        device.write_register(SweepsPerFrame(config.sweeps_per_frame))?;
        device.write_register(IntraDetectionEnabled(config.intra_detection_enabled))?;
        device.write_register(InterDetectionEnabled(config.inter_detection_enabled))?;
        device.write_register(IntraDetectionThreshold(config.intra_detection_threshold))?;
        device.write_register(InterDetectionThreshold(config.inter_detection_threshold))?;
        device.write_register(DetectionOnGpio(config.detection_on_gpio))
    }

    /// Writes the filter registers.
    fn write_filters(&mut self, config: &PresenceConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(InterFramePresenceTimeout(
            config.inter_frame_presence_timeout_s,
        ))?;
        device.write_register(InterFrameDeviationTimeConst(
            config.inter_frame_deviation_time_const_ms,
        ))?;
        device.write_register(InterFrameFastCutoff(config.inter_frame_fast_cutoff_millihz))?;
        device.write_register(InterFrameSlowCutoff(config.inter_frame_slow_cutoff_millihz))?;
        device.write_register(IntraFrameTimeConst(config.intra_frame_time_const_ms))?;
        device.write_register(IntraOutputTimeConst(config.intra_output_time_const_ms))?;
        device.write_register(InterOutputTimeConst(config.inter_output_time_const_ms))?;
        device.write_register(ResetFiltersOnPrepare(config.reset_filters_on_prepare))
    }

    /// Writes the profile, step length and averaging registers.
    fn write_sweep(&mut self, config: &PresenceConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(AutoProfileEnabled(config.auto_profile_enabled))?;
        device.write_register(AutoStepLengthEnabled(config.auto_step_length_enabled))?;
        device.write_register(ManualProfileRegister(config.manual_profile))?;
        device.write_register(ManualStepLength(config.manual_step_length))?;
        device.write_register(Hwaas(config.hwaas))?;
        device.write_register(AutomaticSubsweeps(config.automatic_subsweeps))?;
        device.write_register(SignalQualityRegister(config.signal_quality.millidb()))
    }
}
