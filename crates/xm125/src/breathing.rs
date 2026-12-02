//! The I²C Breathing Reference Application.
//!
//! The application measures frames on its own after [`BreathingApp::start`], at the
//! configured frame rate, until [`BreathingApp::stop`]. It looks for a person, finds the
//! distance to them, and then estimates their breathing rate. The host reads the last
//! result with [`BreathingApp::read_result`].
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
use xm125_registers::breathing::{
    AppState, AppStateRegister, AppStatus, BreathingResult as ResultRegister, Command,
    CommandRegister, DistanceDeterminationDurationS, End, FrameRate, HighestBreathingRate, Hwaas,
    IntraDetectionThreshold, LowestBreathingRate, NumDistancesToAnalyze, Profile, ProfileRegister,
    Start, SweepsPerFrame, TimeSeriesLengthS, UsePresenceProcessor,
};
use xm125_registers::prelude::*;

use crate::app::App;
use crate::units::milli_unsigned;
use crate::{Error, PollLimits, Xm125};

/// Largest number of hardware accelerated average samples of the A121.
const MAX_HWAAS: u32 = 511;

/// Configuration of the breathing application. The defaults are the module's power-up
/// values.
///
/// The frame rate and the intra detection threshold are milli-units here, as in the
/// registers. Fields with a physical unit name it in a suffix (`_mm`, `_s`, `_bpm`,
/// `_millihz`). The threshold has no unit; its field holds milli-units without a suffix,
/// as the thresholds of [`PresenceConfig`](crate::PresenceConfig) do.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BreathingConfig {
    /// Start of the measured interval, in millimeters. Must be less than `end_mm`.
    pub start_mm: u32,
    /// End of the measured interval, in millimeters.
    pub end_mm: u32,
    /// Distance points around the person that the breathing analysis uses. Must not be 0.
    pub num_distances_to_analyze: u32,
    /// Time to find the distance to the person, in seconds.
    pub distance_determination_duration_s: u32,
    /// Finds the distance to the person with the presence processor.
    pub use_presence_processor: bool,
    /// Lowest expected breathing rate, in breaths per minute. Must be less than
    /// `highest_breathing_rate_bpm`.
    pub lowest_breathing_rate_bpm: u32,
    /// Highest expected breathing rate, in breaths per minute.
    pub highest_breathing_rate_bpm: u32,
    /// Length of the analysed time series, in seconds. Must not be 0.
    pub time_series_length_s: u32,
    /// Frame rate, in millihertz. Must not be 0.
    pub frame_rate_millihz: u32,
    /// Sweeps in each frame. Must not be 0.
    pub sweeps_per_frame: u32,
    /// Hardware accelerated average samples per point, 1 to 511.
    pub hwaas: u32,
    /// Profile of the measurement.
    pub profile: Profile,
    /// Detection threshold for fast motion, in milli-units. Above it, the person moves too
    /// much for a breathing estimate.
    pub intra_detection_threshold: u32,
}

impl Default for BreathingConfig {
    fn default() -> Self {
        Self {
            start_mm: 300,
            end_mm: 1500,
            num_distances_to_analyze: 3,
            distance_determination_duration_s: 5,
            use_presence_processor: true,
            lowest_breathing_rate_bpm: 6,
            highest_breathing_rate_bpm: 60,
            time_series_length_s: 20,
            frame_rate_millihz: 10_000,
            sweeps_per_frame: 16,
            hwaas: 32,
            profile: Profile::Profile3,
            intra_detection_threshold: 6000,
        }
    }
}

impl BreathingConfig {
    /// Creates the power-up configuration with another measured interval, in millimeters.
    ///
    /// ```
    /// use xm125::BreathingConfig;
    ///
    /// let config = BreathingConfig::new(400, 1200)
    ///     .with_breathing_rate_range_bpm(8, 30)
    ///     .with_frame_rate_hz(12.5);
    /// assert_eq!(config.frame_rate_millihz, 12_500);
    /// assert_eq!(config.validate::<()>(), Ok(()));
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

    /// Sets the expected breathing rates, in breaths per minute. Default 6 to 60.
    #[must_use]
    pub const fn with_breathing_rate_range_bpm(mut self, lowest: u32, highest: u32) -> Self {
        self.lowest_breathing_rate_bpm = lowest;
        self.highest_breathing_rate_bpm = highest;
        self
    }

    /// Sets the frame rate, in Hz, rounded to millihertz. Default 10 Hz. Negative values and
    /// NaN become 0, which [`BreathingConfig::validate`] rejects.
    #[must_use]
    pub fn with_frame_rate_hz(mut self, hz: f32) -> Self {
        self.frame_rate_millihz = milli_unsigned(hz);
        self
    }

    /// Sets the length of the analysed time series, in seconds. Default 20 s. Longer series
    /// give a steadier rate and a slower response.
    #[must_use]
    pub const fn with_time_series_length_s(mut self, seconds: u32) -> Self {
        self.time_series_length_s = seconds;
        self
    }

    /// Sets the time to find the distance to the person, in seconds. Default 5 s.
    #[must_use]
    pub const fn with_distance_determination_duration_s(mut self, seconds: u32) -> Self {
        self.distance_determination_duration_s = seconds;
        self
    }

    /// Sets the distance points that the breathing analysis uses. Default 3.
    #[must_use]
    pub const fn with_num_distances_to_analyze(mut self, count: u32) -> Self {
        self.num_distances_to_analyze = count;
        self
    }

    /// Enables or disables the presence processor for the distance search. Default
    /// enabled.
    #[must_use]
    pub const fn with_presence_processor(mut self, enabled: bool) -> Self {
        self.use_presence_processor = enabled;
        self
    }

    /// Sets the sweeps in each frame. Default 16.
    #[must_use]
    pub const fn with_sweeps_per_frame(mut self, sweeps: u32) -> Self {
        self.sweeps_per_frame = sweeps;
        self
    }

    /// Sets the hardware accelerated average samples per point (1 to 511). Default 32.
    #[must_use]
    pub const fn with_hwaas(mut self, hwaas: u32) -> Self {
        self.hwaas = hwaas;
        self
    }

    /// Sets the profile. Default [`Profile::Profile3`].
    #[must_use]
    pub const fn with_profile(mut self, profile: Profile) -> Self {
        self.profile = profile;
        self
    }

    /// Sets the detection threshold for fast motion. Default 6.0. Lower values stop the
    /// breathing estimate at less motion.
    #[must_use]
    pub fn with_intra_detection_threshold(mut self, threshold: f32) -> Self {
        self.intra_detection_threshold = milli_unsigned(threshold);
        self
    }

    /// Checks the values that the module would reject or misread.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if the start is not before the end, the lowest
    /// breathing rate is not below the highest, the number of distances, the time series
    /// length, the frame rate or the sweeps per frame is 0, or HWAAS is outside 1 to 511.
    pub fn validate<E>(&self) -> Result<(), Error<E>> {
        let valid = self.start_mm < self.end_mm
            && self.lowest_breathing_rate_bpm < self.highest_breathing_rate_bpm
            && self.num_distances_to_analyze > 0
            && self.time_series_length_s > 0
            && self.frame_rate_millihz > 0
            && self.sweeps_per_frame > 0
            && (1..=MAX_HWAAS).contains(&self.hwaas);

        if valid {
            Ok(())
        } else {
            Err(Error::InvalidConfig)
        }
    }
}

/// Result of the breathing application after its last frame.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BreathingResult {
    /// The last frame produced a new breathing rate.
    pub result_ready: bool,
    /// A frame produced a new breathing rate since the last read. The read clears it in the
    /// module.
    pub result_ready_sticky: bool,
    /// Breathing rate in whole breaths per minute. 0 while no rate is known.
    ///
    /// The user guide calls this register "a factor 1000 larger", but the module reports plain
    /// breaths per minute (checked on hardware on 2026-12-02 against a counted rate).
    pub rate_bpm: u32,
    /// The step that the application is in.
    pub state: AppState,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

impl BreathingResult {
    /// Returns the breathing rate in whole breaths per minute, or `None` while no rate is
    /// known.
    ///
    /// ```
    /// use xm125::BreathingResult;
    /// use xm125::registers::breathing::AppState;
    ///
    /// let result = BreathingResult {
    ///     result_ready: true,
    ///     result_ready_sticky: true,
    ///     rate_bpm: 14,
    ///     state: AppState::EstimateBreathingRate,
    ///     temperature: 25,
    /// };
    /// assert_eq!(result.rate(), Some(14));
    /// ```
    #[must_use]
    pub fn rate(&self) -> Option<u32> {
        (self.rate_bpm > 0).then_some(self.rate_bpm)
    }
}

/// Handle of a module that runs the I²C Breathing Reference Application.
#[derive(Debug)]
pub struct BreathingApp<I2C> {
    /// The module and the shared command flow.
    app: App<I2C, AppStatus>,
}

impl<I2C: I2c> BreathingApp<I2C> {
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

    /// Reads the application status.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn status(&mut self) -> Result<AppStatus, Error<I2C::Error>> {
        self.app.status()
    }

    /// Writes the configuration and applies it. The application does not run yet; see
    /// [`BreathingApp::start`].
    ///
    /// The configuration is locked afterwards. To change it, or when the module may still
    /// hold a configuration from an earlier run of the host, use
    /// [`BreathingApp::reconfigure`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidConfig`] if [`BreathingConfig::validate`] fails,
    /// [`Error::AlreadyConfigured`] if a configuration was applied before,
    /// [`Error::Breathing`] if the module rejects the configuration, [`Error::Timeout`] and
    /// bus errors.
    pub fn configure<D: DelayNs>(
        &mut self,
        config: &BreathingConfig,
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
    /// configuration, a running application or an error from an earlier run. In these
    /// cases this restarts the module, waits until it answers again, and then configures
    /// it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`BreathingApp::configure`], [`Error::WrongApplication`] if
    /// another application answers after the restart, and [`Error::Timeout`] if the module
    /// does not answer within the [`PollLimits`].
    pub fn reconfigure<D: DelayNs>(
        &mut self,
        config: &BreathingConfig,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        config.validate()?;
        self.app.make_configurable(delay)?;
        self.configure(config, delay)
    }

    /// Starts the application. It then measures frames at the configured frame rate.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Breathing`] if the module fails to start, for example without a
    /// configuration, [`Error::Timeout`] and bus errors.
    pub fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.app.run(CommandRegister(Command::StartApp), delay)
    }

    /// Stops the application. The configuration stays; [`BreathingApp::start`] resumes.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Breathing`], [`Error::Timeout`] and bus errors.
    pub fn stop<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.app.run(CommandRegister(Command::StopApp), delay)
    }

    /// Reads the result of the last frame. The read clears the sticky flag.
    ///
    /// The application reports its errors in the status only, so this reads the status
    /// first.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Breathing`] if the status has an error bit (restart the module with
    /// [`BreathingApp::reconfigure`]), [`Error::UnknownValue`] for an unknown application
    /// state, and bus errors.
    pub fn read_result(&mut self) -> Result<BreathingResult, Error<I2C::Error>> {
        let status = self.app.status()?;
        if status.has_error() {
            return Err(Error::Breathing(status));
        }

        // Result, breathing rate and state are consecutive.
        let mut raw = [0_u32; 3];
        self.app
            .device
            .read_block(ResultRegister::ADDRESS, &mut raw)?;
        let [flags, rate_bpm, state] = raw;

        let flags = ResultRegister::from_bits(flags);
        Ok(BreathingResult {
            result_ready: flags.result_ready(),
            result_ready_sticky: flags.result_ready_sticky(),
            rate_bpm,
            state: AppStateRegister::try_from_bits(state)?.0,
            temperature: flags.temperature(),
        })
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
    fn write_config(&mut self, config: &BreathingConfig) -> Result<(), Error<I2C::Error>> {
        self.write_analysis(config)?;
        self.write_sweep(config)
    }

    /// Writes the interval and the breathing analysis registers.
    fn write_analysis(&mut self, config: &BreathingConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(Start(config.start_mm))?;
        device.write_register(End(config.end_mm))?;
        device.write_register(NumDistancesToAnalyze(config.num_distances_to_analyze))?;
        device.write_register(DistanceDeterminationDurationS(
            config.distance_determination_duration_s,
        ))?;
        device.write_register(UsePresenceProcessor(config.use_presence_processor))?;
        device.write_register(LowestBreathingRate(config.lowest_breathing_rate_bpm))?;
        device.write_register(HighestBreathingRate(config.highest_breathing_rate_bpm))?;
        device.write_register(TimeSeriesLengthS(config.time_series_length_s))?;
        device.write_register(IntraDetectionThreshold(config.intra_detection_threshold))
    }

    /// Writes the frame rate, sweep and profile registers.
    fn write_sweep(&mut self, config: &BreathingConfig) -> Result<(), Error<I2C::Error>> {
        let device = &mut self.app.device;
        device.write_register(FrameRate(config.frame_rate_millihz))?;
        device.write_register(SweepsPerFrame(config.sweeps_per_frame))?;
        device.write_register(Hwaas(config.hwaas))?;
        device.write_register(ProfileRegister(config.profile))
    }
}
