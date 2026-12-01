//! Hand motion: hands under a faucet, with a low power presence wake up.
//!
//! Port of `acconeer.exptool.a121.algo.hand_motion` (Clear BSD, Copyright Acconeer AB).
//!
//! [`MotionApp`] runs the presence processor on the points next to a water jet: one
//! subsweep between the sensor and the jet, one after the jet. The jet itself is not
//! measured, so its motion does not count. A detection holds for a retention time.
//!
//! [`App`] (the mode handler of the Python tool) first runs the presence detector with a
//! low power config. On presence, it switches to the hand motion config, and back when no
//! hand moved for a timeout. The app does not talk to a sensor: a result says when the
//! caller must measure with the other config, and [`App::sensor_config`] gives it.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Presence: use presence detection
//!     [*] --> HandMotion: no presence detection
//!     Presence --> HandMotion: presence
//!     HandMotion --> HandMotion: detection resets the timer
//!     HandMotion --> Presence: timeout without detection
//! ```

use core::fmt;

use a121::{Frame, IdleState, Profile, SensorConfig, SubsweepConfig};

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, distances_m, envelope_fwhm_m, set_subsweeps, trunc_to_i64,
};
use crate::prelude::*;
use crate::presence::{DetectorConfig, Presence, PresenceConfig, PresenceDetectorError};

/// Profile of the hand motion subsweeps.
const PROFILE: Profile = Profile::Profile1;

/// Step length of the hand motion subsweeps, in base points.
const STEP_LENGTH: u16 = 6;

/// Receiver gain of the hand motion subsweeps.
const RECEIVER_GAIN: u8 = 4;

/// An error of the hand motion application.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HandMotionError {
    /// No subsweep fits: the water jet is too close to the sensor and to the range end.
    NoSubsweep,
    /// A count of frames is not finite or not 0 or more: a negative or huge time, or a
    /// frame rate that is not finite.
    Duration,
    /// The presence detector or processor rejects the config or a frame.
    Presence(PresenceDetectorError),
}

impl fmt::Display for HandMotionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSubsweep => f.write_str("no subsweep fits before or after the water jet"),
            Self::Duration => f.write_str("retention and timeout must be 0 or more seconds"),
            Self::Presence(error) => write!(f, "presence: {error}"),
        }
    }
}

impl core::error::Error for HandMotionError {}

impl From<PresenceDetectorError> for HandMotionError {
    fn from(error: PresenceDetectorError) -> Self {
        Self::Presence(error)
    }
}

/// Configuration of the hand motion measurement.
///
/// The defaults are the defaults of the Acconeer hand motion example app.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MotionConfig {
    /// Distance from the sensor to the center of the water jet, in meters.
    pub sensor_to_water_distance_m: f64,
    /// Width of the water jet, in meters. The app does not measure this region.
    pub water_jet_width_m: f64,
    /// End of the measurement range, in meters.
    pub measurement_range_end_m: f64,
    /// Time constant of the score output filters, in seconds. Lower is faster, higher is
    /// more robust.
    pub filter_time_const_s: f32,
    /// Presence score above which a hand moves.
    pub threshold: f32,
    /// Time that a detection holds after the hand stops, in seconds.
    pub detection_retention_duration_s: f64,
    /// HWAAS.
    pub hwaas: u16,
    /// Sweeps per frame. Must be more than 3.
    pub sweeps_per_frame: u16,
    /// Sweep rate, in hertz.
    pub sweep_rate: f32,
    /// Frame rate, in hertz.
    pub frame_rate: f32,
}

impl Default for MotionConfig {
    fn default() -> Self {
        Self {
            sensor_to_water_distance_m: 0.12,
            water_jet_width_m: 0.02,
            measurement_range_end_m: 0.2,
            filter_time_const_s: 0.3,
            threshold: 1.5,
            detection_retention_duration_s: 1.0,
            hwaas: 32,
            sweeps_per_frame: 64,
            sweep_rate: 1000.0,
            frame_rate: 10.0,
        }
    }
}

impl MotionConfig {
    /// Returns the sensor config: a subsweep before the water jet and one after it, each
    /// where it fits.
    ///
    /// # Errors
    ///
    /// Returns [`HandMotionError::NoSubsweep`] if neither subsweep fits.
    pub fn sensor_config(&self) -> Result<SensorConfig, HandMotionError> {
        let mut config = SensorConfig {
            frame_rate: Some(self.frame_rate),
            sweep_rate: Some(self.sweep_rate),
            sweeps_per_frame: self.sweeps_per_frame,
            inter_frame_idle_state: IdleState::Sleep,
            inter_sweep_idle_state: IdleState::Sleep,
            ..SensorConfig::default()
        };
        let subsweeps: Vec<SubsweepConfig> = [self.before_jet(), self.after_jet()]
            .into_iter()
            .flatten()
            .collect();

        if subsweeps.is_empty() {
            return Err(HandMotionError::NoSubsweep);
        }

        set_subsweeps(&mut config, &subsweeps);

        Ok(config)
    }

    /// Returns the parameters of the presence processor.
    #[must_use]
    pub fn presence_config(&self) -> PresenceConfig {
        PresenceConfig {
            intra_enable: true,
            inter_enable: true,
            intra_detection_threshold: self.threshold,
            inter_detection_threshold: self.threshold,
            inter_frame_presence_timeout_s: None,
            inter_frame_fast_cutoff_hz: 3.0,
            inter_frame_slow_cutoff_hz: 0.8,
            inter_frame_deviation_time_const_s: 0.5,
            inter_output_time_const_s: self.filter_time_const_s,
            intra_frame_time_const_s: 0.15,
            intra_output_time_const_s: self.filter_time_const_s,
        }
    }

    /// Returns half the jet width plus the envelope width, in meters: the gap between
    /// the jet center and a subsweep.
    fn gap_m(&self) -> f64 {
        self.water_jet_width_m / 2.0 + envelope_fwhm_m(PROFILE)
    }

    /// Returns the one-point subsweep between the sensor and the jet, if it fits.
    fn before_jet(&self) -> Option<SubsweepConfig> {
        let half_width = self.water_jet_width_m / 2.0;

        (envelope_fwhm_m(PROFILE) < self.sensor_to_water_distance_m - half_width).then(|| {
            self.subsweep(
                round_to_i64(
                    (self.sensor_to_water_distance_m - self.gap_m()) / APPROX_BASE_STEP_LENGTH_M,
                ),
                1,
            )
        })
    }

    /// Returns the subsweep from the jet to the range end, if it fits.
    fn after_jet(&self) -> Option<SubsweepConfig> {
        let start_m = self.sensor_to_water_distance_m + self.gap_m();

        (start_m < self.measurement_range_end_m).then(|| {
            let step_m = f64::from(STEP_LENGTH) * APPROX_BASE_STEP_LENGTH_M;
            let num_points = round_to_i64((self.measurement_range_end_m - start_m) / step_m).max(1);

            self.subsweep(
                round_to_i64(start_m / APPROX_BASE_STEP_LENGTH_M),
                num_points,
            )
        })
    }

    /// Returns a hand motion subsweep.
    fn subsweep(&self, start_point: i64, num_points: i64) -> SubsweepConfig {
        SubsweepConfig {
            start_point: i32::try_from(start_point).unwrap_or(i32::MAX),
            num_points: u16::try_from(num_points).unwrap_or(u16::MAX),
            step_length: STEP_LENGTH,
            profile: PROFILE,
            hwaas: self.hwaas,
            receiver_gain: RECEIVER_GAIN,
            ..SubsweepConfig::default()
        }
    }

    /// Returns the frames of the detection retention.
    fn retention_frames(&self) -> Result<u32, HandMotionError> {
        frames(self.detection_retention_duration_s, self.frame_rate)
    }
}

/// Returns `seconds * frame_rate` rounded half to even, as frames.
fn frames(seconds: f64, frame_rate: f32) -> Result<u32, HandMotionError> {
    let frames = (seconds * f64::from(frame_rate)).round_ties_even();

    if !(frames.is_finite() && (0.0..=f64::from(u32::MAX)).contains(&frames)) {
        return Err(HandMotionError::Duration);
    }

    u32::try_from(trunc_to_i64(frames)).map_err(|_| HandMotionError::Duration)
}

/// Rounds half to even, as Python `round`, and truncates to `i64`.
fn round_to_i64(value: f64) -> i64 {
    trunc_to_i64(value.round_ties_even())
}

/// The detection state of a hand motion frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum DetectionState {
    /// No hand moves.
    NoDetection,
    /// A hand moves.
    Detection,
    /// No hand moves, but the last detection holds.
    Retention,
}

/// Output of [`MotionApp`] for one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MotionResult {
    /// The detection state.
    pub detection_state: DetectionState,
    /// The larger of the inter and the intra presence score.
    pub max_presence_score: f32,
}

/// The hand motion measurement: the presence processor and the detection retention.
#[derive(Debug, Clone)]
pub struct MotionApp {
    /// The presence processor.
    presence: Presence,
    /// Frames that a detection holds.
    retention_frames: u32,
    /// Frames since the start.
    update_index: u64,
    /// Frame index of the last detection. `None` before the first one.
    last_detection: Option<u64>,
}

impl MotionApp {
    /// Creates the measurement for frames of [`MotionConfig::sensor_config`].
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`MotionConfig::sensor_config`],
    /// [`HandMotionError::Duration`] for an invalid retention time, and
    /// [`HandMotionError::Presence`] for an invalid frame rate.
    pub fn new(config: &MotionConfig, base_step_length_m: f64) -> Result<Self, HandMotionError> {
        let sensor_config = config.sensor_config()?;
        let distances = distances_m(&sensor_config, base_step_length_m)
            .into_iter()
            .map(to_f32)
            .collect();
        let presence = Presence::new(config.presence_config(), config.frame_rate, distances)
            .map_err(PresenceDetectorError::from)?;

        Ok(Self {
            presence,
            retention_frames: config.retention_frames()?,
            update_index: 0,
            last_detection: None,
        })
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`HandMotionError::Presence`] if the frame does not fit the sensor config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<MotionResult, HandMotionError> {
        let result = self
            .presence
            .process(frame)
            .map_err(PresenceDetectorError::from)?;

        if result.presence_detected {
            self.last_detection = Some(self.update_index);
        }

        let detection_state = match self.last_detection {
            _ if result.presence_detected => DetectionState::Detection,
            Some(last) if self.update_index - last < u64::from(self.retention_frames) => {
                DetectionState::Retention
            }
            _ => DetectionState::NoDetection,
        };

        self.update_index += 1;

        Ok(MotionResult {
            detection_state,
            max_presence_score: result.inter_presence_score.max(result.intra_presence_score),
        })
    }
}

/// Converts a distance to `f32`, the precision of the presence processor.
#[expect(
    clippy::cast_possible_truncation,
    reason = "distances are below 25 m; f32 keeps them to about 2 micrometers"
)]
fn to_f32(value: f64) -> f32 {
    value as f32
}

/// Configuration of the hand motion application with the presence wake up.
///
/// The default is the default of the Acconeer mode handler, with the default presence
/// detector. [`AppConfig::preset`] has the low power presence config of the Acconeer
/// application.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// The hand motion measurement.
    pub motion: MotionConfig,
    /// The presence detector that wakes up the hand motion measurement.
    pub presence: DetectorConfig,
    /// Time without a detection after which the app goes back to the presence detector,
    /// in seconds.
    pub hand_detection_timeout_s: f64,
    /// Starts with the presence detector and switches between the two. Without it, the
    /// app always measures hand motion.
    pub use_presence_detection: bool,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            motion: MotionConfig::default(),
            presence: DetectorConfig::default(),
            hand_detection_timeout_s: 5.0,
            use_presence_detection: true,
        }
    }
}

impl AppConfig {
    /// Returns the preset of the Acconeer application: a fast, low power presence detector
    /// at 0.7 m and 2 Hz.
    #[must_use]
    pub fn preset() -> Self {
        Self {
            presence: DetectorConfig {
                frame_rate: 2.0,
                start_m: 0.7,
                end_m: 0.7,
                sweeps_per_frame: 32,
                hwaas: 4,
                inter_frame_deviation_time_const_s: 0.01,
                inter_output_time_const_s: 0.01,
                intra_frame_time_const_s: 0.01,
                intra_output_time_const_s: 0.01,
                ..DetectorConfig::default()
            },
            ..Self::default()
        }
    }
}

/// The measurement of the application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum AppMode {
    /// The low power presence detector.
    Presence,
    /// The hand motion measurement.
    HandMotion,
}

/// Output of the application for one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppResult {
    /// The measurement of the frame.
    pub app_mode: AppMode,
    /// The presence detector found presence. `None` in the hand motion mode.
    pub presence_detected: Option<bool>,
    /// The hand motion result. `None` in the presence mode.
    pub motion: Option<MotionResult>,
    /// The measurement from the next frame on. `None` keeps the measurement. Get the
    /// sensor config from [`App::sensor_config`].
    pub switch_to: Option<AppMode>,
}

/// The running measurement.
#[derive(Debug, Clone)]
enum Running {
    /// The presence detector.
    Presence(Presence),
    /// The hand motion measurement.
    HandMotion(MotionApp),
}

/// The hand motion application (the mode handler of the Python tool).
///
/// Measure with [`App::sensor_config`] and feed every frame to [`App::process`]. When a
/// result has [`AppResult::switch_to`], measure the next frames with the new
/// [`App::sensor_config`].
#[derive(Debug, Clone)]
pub struct App {
    /// Configuration.
    config: AppConfig,
    /// Distance between base points, in meters.
    base_step_length_m: f64,
    /// Sensor config of the presence detector.
    presence_sensor_config: SensorConfig,
    /// Sensor config of the hand motion measurement.
    motion_sensor_config: SensorConfig,
    /// Frames without a detection before the switch to the presence detector.
    timeout_frames: u32,
    /// Frames without a detection in the hand motion mode.
    timer: u32,
    /// The running measurement. A switch starts a new one.
    running: Running,
}

impl App {
    /// Creates the application.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`MotionApp::new`] and [`DetectorConfig::presence`], and
    /// [`HandMotionError::Duration`] for an invalid timeout.
    pub fn new(config: &AppConfig, base_step_length_m: f64) -> Result<Self, HandMotionError> {
        let running = if config.use_presence_detection {
            Running::Presence(config.presence.presence(base_step_length_m)?)
        } else {
            Running::HandMotion(MotionApp::new(&config.motion, base_step_length_m)?)
        };

        Ok(Self {
            presence_sensor_config: config.presence.sensor_config()?,
            motion_sensor_config: config.motion.sensor_config()?,
            timeout_frames: frames(config.hand_detection_timeout_s, config.motion.frame_rate)?,
            config: *config,
            base_step_length_m,
            timer: 0,
            running,
        })
    }

    /// Returns the measurement of the next frame.
    #[must_use]
    pub fn mode(&self) -> AppMode {
        match self.running {
            Running::Presence(_) => AppMode::Presence,
            Running::HandMotion(_) => AppMode::HandMotion,
        }
    }

    /// Returns the sensor config to measure the next frame with.
    #[must_use]
    pub fn sensor_config(&self) -> &SensorConfig {
        match self.mode() {
            AppMode::Presence => &self.presence_sensor_config,
            AppMode::HandMotion => &self.motion_sensor_config,
        }
    }

    /// Processes one frame of [`App::sensor_config`].
    ///
    /// # Errors
    ///
    /// Returns [`HandMotionError::Presence`] if the frame does not fit the sensor config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<AppResult, HandMotionError> {
        let app_mode = self.mode();
        let (presence_detected, motion, switch_to) = match &mut self.running {
            Running::Presence(presence) => {
                let detected = presence
                    .process(frame)
                    .map_err(PresenceDetectorError::from)?
                    .presence_detected;

                (
                    Some(detected),
                    None,
                    detected.then_some(AppMode::HandMotion),
                )
            }
            Running::HandMotion(motion) => {
                let result = motion.process(frame)?;

                (
                    None,
                    Some(result),
                    self.count_timeout(result.detection_state),
                )
            }
        };

        if let Some(mode) = switch_to {
            self.switch(mode)?;
        }

        Ok(AppResult {
            app_mode,
            presence_detected,
            motion,
            switch_to,
        })
    }

    /// Counts the frames without a detection.
    ///
    /// Returns [`AppMode::Presence`] when the timeout is over.
    fn count_timeout(&mut self, state: DetectionState) -> Option<AppMode> {
        if !self.config.use_presence_detection {
            return None;
        }

        if state != DetectionState::NoDetection {
            self.timer = 0;
        } else if self.timeout_frames < self.timer {
            return Some(AppMode::Presence);
        } else {
            self.timer += 1;
        }

        None
    }

    /// Starts a new measurement.
    fn switch(&mut self, mode: AppMode) -> Result<(), HandMotionError> {
        self.running = match mode {
            AppMode::Presence => {
                Running::Presence(self.config.presence.presence(self.base_step_length_m)?)
            }
            AppMode::HandMotion => {
                self.timer = 0;
                Running::HandMotion(MotionApp::new(
                    &self.config.motion,
                    self.base_step_length_m,
                )?)
            }
        };

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_sensor_config_has_two_subsweeps() {
        let config = MotionConfig::default().sensor_config().unwrap();
        assert_eq!(config.validate(), Ok(()));
        let points: Vec<_> = config
            .subsweeps
            .iter()
            .map(|s| (s.start_point, s.num_points))
            .collect();
        assert_eq!(points, [(28, 1), (68, 2)]);
    }

    #[test]
    fn rejects_a_config_without_subsweeps() {
        let config = MotionConfig {
            sensor_to_water_distance_m: 0.03,
            measurement_range_end_m: 0.05,
            ..MotionConfig::default()
        };
        assert_eq!(config.sensor_config(), Err(HandMotionError::NoSubsweep));
    }

    #[test]
    fn presets_start() {
        for config in [AppConfig::default(), AppConfig::preset()] {
            let app = App::new(&config, 0.0025).unwrap();
            assert_eq!(app.mode(), AppMode::Presence);
        }
    }
}
