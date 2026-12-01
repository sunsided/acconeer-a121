//! Cargo: utilization level and presence in a shipping container.
//!
//! Port of `acconeer.exptool.a121.algo.cargo` (Clear BSD, Copyright Acconeer AB).
//!
//! The utilization level is the container length minus the distance to the closest cargo,
//! from the [distance detector](crate::distance). The presence detector finds people in
//! the container in bursts of 5 s at a low burst rate. With both, the app alternates
//! between the two detectors. The rate that is higher, the distance update rate or the
//! presence burst rate, steers the swaps.
//!
//! The app does not talk to a sensor. The caller calibrates a distance detector for
//! [`AppConfig::distance_config`] once and runs it in the distance mode. The app runs the
//! presence processor itself. A result says when the caller must switch the measurement.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Distance: utilization level
//!     [*] --> Presence: presence only
//!     Distance --> Presence: burst count, or steered by presence
//!     Presence --> Distance: burst done, or burst count
//!     Presence --> Presence: next burst (restart)
//! ```

use core::fmt;

use a121::{Frame, SensorConfig};

use crate::algo::{ReflectorShape, trunc_to_i64};
use crate::distance::{self, DetectorResult};
#[cfg(not(any(feature = "std", test)))]
use crate::prelude::*;
use crate::presence::{self, Presence, PresenceDetectorError};

/// Length of a presence burst, in seconds.
const PRESENCE_RUN_TIME_S: f64 = 5.0;

/// Smallest presence update rate, in hertz.
const MIN_PRESENCE_UPDATE_RATE: f32 = 1.0;

/// Order of the sweep difference of the presence noise estimate. The frames need more
/// sweeps.
const NOISE_ESTIMATION_DIFF_ORDER: u16 = 3;

/// An error of the cargo application.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CargoError {
    /// The burst rate is not above 0 and at most 0.2 Hz.
    BurstRate,
    /// The presence update rate is below 1 Hz, or the distance update rate is not
    /// positive.
    UpdateRate,
    /// The presence frames have 3 or fewer sweeps.
    SweepsPerFrame,
    /// Neither the presence nor the utilization level is active.
    NoDetector,
    /// The measurement does not belong to the current mode.
    Mode,
    /// The presence detector rejects the config or a frame.
    Presence(PresenceDetectorError),
}

impl fmt::Display for CargoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BurstRate => f.write_str("burst rate must be above 0 and at most 0.2 Hz"),
            Self::UpdateRate => {
                f.write_str("presence update rate must be 1 Hz or more, distance above 0")
            }
            Self::SweepsPerFrame => f.write_str("sweeps per frame must be more than 3"),
            Self::NoDetector => f.write_str("activate presence or utilization level"),
            Self::Mode => f.write_str("measurement does not belong to the current mode"),
            Self::Presence(error) => write!(f, "presence: {error}"),
        }
    }
}

impl core::error::Error for CargoError {}

impl From<PresenceDetectorError> for CargoError {
    fn from(error: PresenceDetectorError) -> Self {
        Self::Presence(error)
    }
}

/// Configuration of the presence bursts.
///
/// The defaults are the defaults of the Acconeer cargo example app.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PresenceConfig {
    /// Burst rate, in hertz. A burst is 5 s, so at most 0.2 Hz.
    pub burst_rate: f64,
    /// Update rate within a burst, in hertz. At least 1 Hz.
    pub update_rate: f32,
    /// Signal quality, in dB. Higher is a better signal, lower is less power.
    pub signal_quality: f64,
    /// Sweeps per frame. Must be more than 3.
    pub sweeps_per_frame: u16,
    /// Inter score above which presence is detected.
    pub inter_detection_threshold: f32,
    /// Intra score above which presence is detected.
    pub intra_detection_threshold: f32,
}

impl Default for PresenceConfig {
    fn default() -> Self {
        Self {
            burst_rate: 0.1,
            update_rate: 6.0,
            signal_quality: 20.0,
            sweeps_per_frame: 12,
            inter_detection_threshold: 4.0,
            intra_detection_threshold: 2.75,
        }
    }
}

/// Configuration of the utilization level measurement.
///
/// The defaults are the defaults of the Acconeer cargo example app.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct UtilizationLevelConfig {
    /// Update rate of the distance detector, in hertz.
    pub update_rate: f32,
    /// Signal quality, in dB. Higher is a better signal and more power.
    pub signal_quality: f64,
    /// Sensitivity of the threshold, 0 to 1. Higher is a lower threshold.
    pub threshold_sensitivity: f64,
}

impl Default for UtilizationLevelConfig {
    fn default() -> Self {
        Self {
            update_rate: 5.0,
            signal_quality: 10.0,
            threshold_sensitivity: 0.0,
        }
    }
}

/// The size of the container: its length and the ranges of the two detectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ContainerSize {
    /// A 10 ft container: 3 m.
    Container10Ft,
    /// A 20 ft container: 6 m.
    Container20Ft,
    /// A 40 ft container: 12 m.
    Container40Ft,
}

impl ContainerSize {
    /// Returns the length of the container, in meters.
    #[must_use]
    pub const fn length_m(self) -> f64 {
        match self {
            Self::Container10Ft => 3.0,
            Self::Container20Ft => 6.0,
            Self::Container40Ft => 12.0,
        }
    }

    /// Returns the range of the presence detector, in meters.
    #[must_use]
    pub const fn presence_range(self) -> (f64, f64) {
        match self {
            Self::Container10Ft => (0.8, 2.7),
            Self::Container20Ft => (0.8, 5.7),
            Self::Container40Ft => (0.8, 7.0),
        }
    }

    /// Returns the range of the distance detector, in meters.
    #[must_use]
    pub const fn distance_range(self) -> (f64, f64) {
        match self {
            Self::Container10Ft => (0.3, 3.5),
            Self::Container20Ft => (0.3, 6.5),
            Self::Container40Ft => (0.3, 12.5),
        }
    }
}

/// Configuration of the cargo application.
///
/// The Python tool has no default: the presets set which detectors are active.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Activates the presence detection.
    pub activate_presence: bool,
    /// The presence bursts.
    pub presence: PresenceConfig,
    /// Activates the utilization level.
    pub activate_utilization_level: bool,
    /// The utilization level measurement.
    pub utilization_level: UtilizationLevelConfig,
    /// The container size. It sets the ranges of both detectors.
    pub container_size: ContainerSize,
}

impl AppConfig {
    /// Returns the preset for a container: utilization level only, with the default
    /// configs.
    #[must_use]
    pub fn container(container_size: ContainerSize) -> Self {
        Self {
            activate_presence: false,
            presence: PresenceConfig::default(),
            activate_utilization_level: true,
            utilization_level: UtilizationLevelConfig::default(),
            container_size,
        }
    }

    /// Returns the preset for a 10 ft container.
    #[must_use]
    pub fn container_10_ft() -> Self {
        Self::container(ContainerSize::Container10Ft)
    }

    /// Returns the preset for a 20 ft container.
    #[must_use]
    pub fn container_20_ft() -> Self {
        Self::container(ContainerSize::Container20Ft)
    }

    /// Returns the preset for a 40 ft container: utilization level at 3 Hz.
    #[must_use]
    pub fn container_40_ft() -> Self {
        Self {
            utilization_level: UtilizationLevelConfig {
                update_rate: 3.0,
                ..UtilizationLevelConfig::default()
            },
            ..Self::container(ContainerSize::Container40Ft)
        }
    }

    /// Returns the preset for a sensor without a lens in a 20 ft container: more signal
    /// quality and higher presence thresholds.
    #[must_use]
    pub fn no_lens() -> Self {
        Self {
            utilization_level: UtilizationLevelConfig {
                update_rate: 5.0,
                signal_quality: 25.0,
                threshold_sensitivity: 0.5,
            },
            presence: PresenceConfig {
                burst_rate: 0.1,
                signal_quality: 30.0,
                inter_detection_threshold: 2.0,
                intra_detection_threshold: 2.0,
                ..PresenceConfig::default()
            },
            ..Self::container_20_ft()
        }
    }

    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`CargoError::BurstRate`], [`CargoError::UpdateRate`],
    /// [`CargoError::SweepsPerFrame`] or [`CargoError::NoDetector`].
    pub fn validate(&self) -> Result<(), CargoError> {
        let presence = &self.presence;

        if !(presence.burst_rate > 0.0 && presence.burst_rate <= 1.0 / PRESENCE_RUN_TIME_S) {
            return Err(CargoError::BurstRate);
        }

        let distance_rate = self.utilization_level.update_rate;
        let rates_ok = presence.update_rate >= MIN_PRESENCE_UPDATE_RATE
            && presence.update_rate.is_finite()
            && distance_rate > 0.0
            && distance_rate.is_finite();

        if !rates_ok {
            return Err(CargoError::UpdateRate);
        }

        if presence.sweeps_per_frame <= NOISE_ESTIMATION_DIFF_ORDER {
            return Err(CargoError::SweepsPerFrame);
        }

        if !self.activate_presence && !self.activate_utilization_level {
            return Err(CargoError::NoDetector);
        }

        Ok(())
    }

    /// Returns the presence detector config: automatic subsweeps over the presence range
    /// of the container.
    #[must_use]
    pub fn presence_config(&self) -> presence::DetectorConfig {
        let p = &self.presence;
        let (start_m, end_m) = self.container_size.presence_range();

        presence::DetectorConfig {
            frame_rate: p.update_rate,
            start_m,
            end_m,
            sweeps_per_frame: p.sweeps_per_frame,
            automatic_subsweeps: true,
            signal_quality: p.signal_quality,
            intra_detection_threshold: p.intra_detection_threshold,
            intra_frame_time_const_s: 0.15,
            intra_output_time_const_s: 0.3,
            inter_detection_threshold: p.inter_detection_threshold,
            inter_frame_slow_cutoff_hz: 0.2,
            inter_frame_fast_cutoff_hz: p.update_rate,
            inter_frame_deviation_time_const_s: 0.5,
            inter_output_time_const_s: 2.0,
            inter_frame_presence_timeout_s: None,
            ..presence::DetectorConfig::default()
        }
    }

    /// Returns the distance detector config: the distance range of the container with a
    /// planar reflector.
    #[must_use]
    pub fn distance_config(&self) -> distance::DetectorConfig {
        let u = &self.utilization_level;
        let (start_m, end_m) = self.container_size.distance_range();

        distance::DetectorConfig {
            update_rate: Some(u.update_rate),
            start_m,
            end_m,
            signal_quality: u.signal_quality,
            threshold_sensitivity: u.threshold_sensitivity,
            reflector_shape: ReflectorShape::Planar,
            ..distance::DetectorConfig::default()
        }
    }
}

/// The detector that the app measures with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Mode {
    /// The presence detector.
    Presence,
    /// The distance detector.
    Distance,
}

/// One measurement of the current mode.
#[derive(Debug, Clone, Copy)]
pub enum Measurement<'a, 'b> {
    /// A frame of [`App::presence_sensor_config`].
    Presence(&'b Frame<'a>),
    /// The result of the distance detector of [`AppConfig::distance_config`].
    Distance(&'b DetectorResult),
}

/// Output of the application for one measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppResult {
    /// The mode of the measurement.
    pub mode: Mode,
    /// Presence was detected. `None` in the distance mode, and for presence frames after
    /// the burst until the end of the cycle. With both detectors, the frame that ends the
    /// cycle and restarts the burst reports its result, as in the Python tool. With
    /// presence only, that frame is `None` unless the burst fills the cycle.
    pub presence_detected: Option<bool>,
    /// Slow motion score. `None` like [`AppResult::presence_detected`].
    pub inter_presence_score: Option<f32>,
    /// Fast motion score. `None` like [`AppResult::presence_detected`].
    pub intra_presence_score: Option<f32>,
    /// Distance to the closest cargo, in meters. `None` without a distance.
    pub distance_m: Option<f64>,
    /// Utilization level, in meters: container length minus distance.
    pub level_m: Option<f64>,
    /// Utilization level, in percent of the container length.
    pub level_percent: Option<f64>,
    /// The mode from the next measurement on. `None` keeps the mode.
    pub switch_to: Option<Mode>,
}

/// The swap schedule of the two detectors.
#[derive(Debug, Clone, Copy)]
struct Schedule {
    /// The rate that steers the swaps: the higher of the distance update rate and the
    /// presence burst rate.
    steering: Mode,
    /// Bursts (or distance frames) after which the detectors swap.
    burst_nbr_switch: f64,
    /// Bursts (or distance frames) since the last swap.
    burst_count: u32,
}

/// The cargo application.
///
/// Measure in [`App::mode`] and feed every measurement to [`App::process`]. When a result
/// has [`AppResult::switch_to`], measure in the new mode.
#[derive(Debug, Clone)]
pub struct App {
    /// Configuration.
    config: AppConfig,
    /// Distance between base points, in meters.
    base_step_length_m: f64,
    /// Sensor config of the presence detector. `None` without presence.
    presence_sensor_config: Option<SensorConfig>,
    /// The mode of the next measurement.
    mode: Mode,
    /// The presence processor. A new burst starts a new one.
    presence: Option<Presence>,
    /// Frames of a presence burst.
    burst_frames: u32,
    /// Frames of a presence cycle: the update rate over the burst rate.
    cycle_frames: f64,
    /// Presence frames since the start of the burst.
    presence_count: u32,
    /// The swap schedule with both detectors. `None` with one detector.
    schedule: Option<Schedule>,
}

impl App {
    /// Creates the application.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`] and of the presence detector config.
    pub fn new(config: &AppConfig, base_step_length_m: f64) -> Result<Self, CargoError> {
        config.validate()?;

        let p = &config.presence;
        let update_rate = f64::from(p.update_rate);
        let burst_frames = trunc_to_i64((PRESENCE_RUN_TIME_S * update_rate).round_ties_even());
        let schedule = (config.activate_presence && config.activate_utilization_level)
            .then(|| schedule(config));
        let mode = if config.activate_utilization_level {
            Mode::Distance
        } else {
            Mode::Presence
        };
        let burst_frames = u32::try_from(burst_frames).map_err(|_| CargoError::UpdateRate)?;
        let presence_sensor_config = if config.activate_presence {
            Some(config.presence_config().sensor_config()?)
        } else {
            None
        };
        let presence = if mode == Mode::Presence {
            Some(config.presence_config().presence(base_step_length_m)?)
        } else {
            None
        };

        Ok(Self {
            config: *config,
            base_step_length_m,
            presence_sensor_config,
            mode,
            presence,
            burst_frames,
            cycle_frames: update_rate / p.burst_rate,
            presence_count: if schedule.is_some() { burst_frames } else { 0 },
            schedule,
        })
    }

    /// Returns the mode of the next measurement.
    #[must_use]
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Returns the sensor config of the presence mode. `None` without presence.
    #[must_use]
    pub fn presence_sensor_config(&self) -> Option<&SensorConfig> {
        self.presence_sensor_config.as_ref()
    }

    /// Processes one measurement of [`App::mode`].
    ///
    /// # Errors
    ///
    /// Returns [`CargoError::Mode`] for a measurement of the other mode, and
    /// [`CargoError::Presence`] for a frame that does not fit the presence config.
    pub fn process(&mut self, measurement: Measurement<'_, '_>) -> Result<AppResult, CargoError> {
        let mode = self.mode;
        let mut result = self.measure(measurement)?;
        let skip = self.advance_schedule()?;

        if skip {
            result.presence_detected = None;
            result.inter_presence_score = None;
            result.intra_presence_score = None;
        }

        result.switch_to = (self.mode != mode).then_some(self.mode);

        Ok(result)
    }

    /// Processes the measurement, without the schedule.
    fn measure(&mut self, measurement: Measurement<'_, '_>) -> Result<AppResult, CargoError> {
        let mut result = AppResult {
            mode: self.mode,
            presence_detected: None,
            inter_presence_score: None,
            intra_presence_score: None,
            distance_m: None,
            level_m: None,
            level_percent: None,
            switch_to: None,
        };

        match (measurement, self.mode, self.presence.as_mut()) {
            (Measurement::Presence(frame), Mode::Presence, Some(presence)) => {
                let r = presence
                    .process(frame)
                    .map_err(PresenceDetectorError::from)?;
                self.presence_count = self.presence_count.saturating_add(1);
                result.presence_detected = Some(r.presence_detected);
                result.inter_presence_score = Some(r.inter_presence_score);
                result.intra_presence_score = Some(r.intra_presence_score);
            }
            (Measurement::Distance(r), Mode::Distance, _) => {
                let length = self.config.container_size.length_m();
                result.distance_m = r.distances.first().copied();
                result.level_m = result.distance_m.map(|d| length - d);
                result.level_percent = result.level_m.map(|level| level / length * 100.0);
            }
            _ => return Err(CargoError::Mode),
        }

        Ok(result)
    }

    /// Runs the burst schedule after a measurement, and swaps or restarts the detectors.
    ///
    /// Returns `true` if the presence result of the measurement is after its burst and
    /// does not count.
    fn advance_schedule(&mut self) -> Result<bool, CargoError> {
        match self.schedule {
            Some(_) if self.presence_count < self.burst_frames => Ok(false),
            Some(_) => self.determine_swapping(),
            None if self.config.activate_presence => self.advance_presence_only(),
            None => Ok(false),
        }
    }

    /// Runs the cycle of the presence-only mode: bursts, then a pause to the end of the
    /// cycle, then a new burst.
    fn advance_presence_only(&mut self) -> Result<bool, CargoError> {
        let count = f64::from(self.presence_count);

        if self.presence_count > self.burst_frames && count < self.cycle_frames {
            return Ok(true);
        }

        if !is_cycle_end(count, self.cycle_frames) {
            return Ok(false);
        }

        let skip = self.presence_count != self.burst_frames;
        self.presence_count = 0;
        self.restart_presence()?;

        Ok(skip)
    }

    /// Swaps the detectors when the steering schedule says so.
    ///
    /// Returns `true` if the presence result does not count.
    fn determine_swapping(&mut self) -> Result<bool, CargoError> {
        let Some(mut schedule) = self.schedule else {
            return Ok(false);
        };
        let mut skip = false;

        match (schedule.steering, self.mode) {
            (Mode::Distance, Mode::Presence) => self.swap(&mut schedule)?,
            (Mode::Distance, Mode::Distance) => {
                schedule.burst_count += 1;

                if f64::from(schedule.burst_count) > schedule.burst_nbr_switch {
                    self.swap(&mut schedule)?;
                    self.presence_count = 0;
                }
            }
            (Mode::Presence, Mode::Distance) => {
                self.swap(&mut schedule)?;
                self.presence_count = 0;
            }
            (Mode::Presence, Mode::Presence) => {
                if is_cycle_end(f64::from(self.presence_count), self.cycle_frames) {
                    schedule.burst_count += 1;

                    if f64::from(schedule.burst_count) > schedule.burst_nbr_switch {
                        self.swap(&mut schedule)?;
                    } else {
                        self.presence_count = 0;
                        self.restart_presence()?;
                    }
                }

                skip = self.presence_count > self.burst_frames;
            }
        }

        self.schedule = Some(schedule);

        Ok(skip)
    }

    /// Swaps to the other detector.
    fn swap(&mut self, schedule: &mut Schedule) -> Result<(), CargoError> {
        match self.mode {
            Mode::Distance => {
                self.mode = Mode::Presence;
                self.restart_presence()?;
            }
            Mode::Presence => {
                self.mode = Mode::Distance;
                self.presence = None;
            }
        }

        schedule.burst_count = 0;

        Ok(())
    }

    /// Starts a new presence processor.
    fn restart_presence(&mut self) -> Result<(), CargoError> {
        self.presence = Some(
            self.config
                .presence_config()
                .presence(self.base_step_length_m)?,
        );

        Ok(())
    }
}

/// Returns the swap schedule with both detectors.
///
/// With the distance steering, the distance frames between two bursts fill the burst
/// period, rounded half to even. With the presence steering, the bursts between two
/// distance frames are not rounded, as in the Python tool.
fn schedule(config: &AppConfig) -> Schedule {
    let update_rate = f64::from(config.utilization_level.update_rate);
    let burst_rate = config.presence.burst_rate;

    if update_rate > burst_rate {
        Schedule {
            steering: Mode::Distance,
            burst_nbr_switch: (update_rate / burst_rate - update_rate * PRESENCE_RUN_TIME_S)
                .round_ties_even(),
            burst_count: 0,
        }
    } else {
        Schedule {
            steering: Mode::Presence,
            burst_nbr_switch: burst_rate / update_rate - burst_rate * PRESENCE_RUN_TIME_S,
            burst_count: 0,
        }
    }
}

/// Returns `true` if the presence count is the end of the cycle.
///
/// The Python tool compares the integer count with the cycle length exactly. A cycle
/// length that is not a whole number never ends.
#[expect(
    clippy::float_cmp,
    reason = "the Python tool compares an integer count with the float cycle length exactly"
)]
fn is_cycle_end(count: f64, cycle_frames: f64) -> bool {
    count == cycle_frames
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::{Vec, vec};

    #[test]
    fn presets_are_valid() {
        for config in [
            AppConfig::container_10_ft(),
            AppConfig::container_20_ft(),
            AppConfig::container_40_ft(),
            AppConfig::no_lens(),
        ] {
            assert_eq!(config.validate(), Ok(()));
            let app = App::new(&config, 0.0025).unwrap();
            assert_eq!(app.mode(), Mode::Distance);
        }
    }

    #[test]
    fn rejects_a_fast_burst_rate() {
        let config = AppConfig {
            activate_presence: true,
            presence: PresenceConfig {
                burst_rate: 0.5,
                ..PresenceConfig::default()
            },
            ..AppConfig::container_10_ft()
        };
        assert_eq!(config.validate(), Err(CargoError::BurstRate));
    }

    #[test]
    fn distance_gives_the_level() {
        let mut app = App::new(&AppConfig::container_10_ft(), 0.0025).unwrap();
        let result = DetectorResult {
            distances: vec![1.0, 2.0],
            strengths: vec![0.0, 0.0],
            near_edge_status: false,
            calibration_needed: false,
            temperature: 25,
            processor_results: Vec::new(),
        };
        let r = app.process(Measurement::Distance(&result)).unwrap();
        assert_eq!(r.level_m, Some(2.0));
        assert!((r.level_percent.unwrap() - 200.0 / 3.0).abs() < 1e-12);
        assert_eq!(r.switch_to, None);
    }
}
