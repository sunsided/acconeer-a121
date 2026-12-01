//! Obstacle detection: distance and radial speed of objects in front of a moving robot.
//!
//! Port of `acconeer.exptool.a121.algo.obstacle` (Clear BSD, Copyright Acconeer AB).
//!
//! The detector measures a range with several sweeps per frame. Per subsweep, it filters
//! each sweep along the distance, takes an FFT over the sweeps (a range-Doppler map) and
//! compares the map with a threshold from the calibration: the noise deviation on all
//! speeds, plus the static background on speed 0. It takes the peaks above the threshold
//! one by one and removes each from the map. The targets of all subsweeps are merged and
//! sorted. A Kalman filter per target smooths distance and speed over the frames.
//!
//! With close proximity detection, a first subsweep very close to the sensor feeds the
//! [touchless button](crate::touchless_button) processor. It reports a sudden object at the
//! sensor.
//!
//! The detector does not talk to a sensor. The calibration order of the Python tool:
//!
//! 1. Offset: measure [`DetectorConfig::offset_session_config`] once.
//! 2. Threshold: measure [`DetectorConfig::threshold_session_config`]
//!    [`DetectorConfig::num_frames_in_recorded_threshold`] times with no moving object in
//!    the range.
//! 3. Call [`SensorContext::calibrate`] per sensor with these frames.
//!
//! Then measure [`DetectorConfig::session_config`] and give each frame to
//! [`Detector::process`].
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Close[first subsweep: touchless button]
//!     Frame --> Subsweeps[other subsweeps]
//!     Subsweeps --> Depth[depth filter]
//!     Depth --> Fft[FFT over sweeps]
//!     Fft --> Peaks[peaks above threshold]
//!     Peaks --> Merge[merge subsweeps, sort]
//!     Merge --> Kalman[Kalman filters]
//!     Kalman --> Targets
//! ```
//!
//! # Deviations from the Python tool
//!
//! - The detector state checks (`DetailedStatus`) are errors of [`Detector::new`].
//! - The sweep rate of the sensor config is `f32`, so the speeds differ from the Python
//!   tool by about 1e-7 relative.
//! - The peak search stops after one peak per map cell. The Python loop does not end if
//!   the threshold is negative.
//! - The results have no tick time.

mod calibration;
mod detector;
mod kalman;
mod processor;

use core::fmt;

use a121::{
    IdleState, MAX_SUBSWEEPS, Prf, Profile, SPARSE_IQ_PPC, SensorConfig, SensorEntry, SensorGroup,
    SessionConfig, SubsweepConfig,
};

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, PERCEIVED_WAVELENGTH_M, PeakSortingMethod,
    distance_filter_edge_margin, trunc_to_i64,
};
use crate::prelude::*;

pub use calibration::{CalibrationFrame, DetectorContext, SensorContext, SubsweepContext};
pub use detector::{Detector, DetectorResult};
pub use processor::{Processor, ProcessorConfig, ProcessorResult, SubsweepMaps, Target};

/// An error of the obstacle detector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObstacleError {
    /// The range ends before it starts, or its points do not fit a subsweep.
    Range,
    /// The step length is not a divisor or a multiple of 24.
    StepLength,
    /// The frames have fewer than 2 sweeps.
    SweepsPerFrame,
    /// The largest robot speed is not positive and finite.
    MaxRobotSpeed,
    /// The update rate is not positive and finite.
    UpdateRate,
    /// The custom subsweeps are empty or more than 4, or the close proximity detection
    /// has no subsweep for the obstacles.
    Subsweeps,
    /// The sensor IDs are empty, repeat an ID, or do not fit a session.
    Sensors,
    /// A subsweep has a step too long for the depth filter, or too few points to filter.
    Filter,
    /// The calibration has no threshold frames, or it does not fit the config.
    Calibration,
    /// A frame has another number of sweeps or points than the config.
    FrameLayout,
}

impl fmt::Display for ObstacleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Range => "range must be ascending and fit a subsweep",
            Self::StepLength => "step length must be a divisor or a multiple of 24",
            Self::SweepsPerFrame => "frames need 2 sweeps or more",
            Self::MaxRobotSpeed => "largest robot speed must be positive and finite",
            Self::UpdateRate => "update rate must be positive and finite",
            Self::Subsweeps => "subsweeps must be 1 to 4, plus 1 for close proximity detection",
            Self::Sensors => "sensor IDs must be unique and fit a session",
            Self::Filter => "subsweep step is too long or has too few points for the depth filter",
            Self::Calibration => "calibration needs threshold frames and must fit the config",
            Self::FrameLayout => "frame has another number of sweeps or points",
        })
    }
}

impl core::error::Error for ObstacleError {}

/// Configuration of the obstacle detector.
///
/// The defaults are the defaults of the Acconeer obstacle detector.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorConfig {
    /// Start of the range, in meters.
    pub start_m: f64,
    /// End of the range, in meters. Not before the start.
    pub end_m: f64,
    /// Step length, in base points of about 2.5 mm. A divisor or a multiple of 24.
    pub step_length: u16,
    /// Hardware averaging. More gives a better SNR, a higher power use and a lower sweep
    /// rate.
    pub hwaas: u16,
    /// Profile. Acconeer recommends profile 1 closer than 0.2 m and profile 3 beyond.
    pub profile: Profile,
    /// Largest robot speed, in meters per second. Sets the sweep rate so that this speed
    /// is the largest unambiguous speed.
    pub max_robot_speed: f64,
    /// Sweeps per frame: the length of the speed FFT. 2 or more.
    pub sweeps_per_frame: u16,
    /// Number of frames of the threshold calibration.
    pub num_frames_in_recorded_threshold: usize,
    /// Number of noise deviations in the threshold.
    pub num_std_threshold: f64,
    /// Number of background means in the threshold of speed 0.
    pub num_mean_threshold: f64,
    /// Update rate, in hertz.
    pub update_rate: f64,
    /// Subsweeps that replace the subsweeps from the range. With close proximity detection,
    /// the first one is the close proximity subsweep.
    pub subsweep_configurations: Option<Vec<SubsweepConfig>>,
    /// Order of the targets.
    pub peak_sorting_method: PeakSortingMethod,
    /// Adds a subsweep very close to the sensor that detects an object that suddenly
    /// appears there. Without custom subsweeps, the detector adds the subsweep.
    pub enable_close_proximity_detection: bool,
    /// Time that a Kalman filter continues without a measurement, in seconds.
    pub dead_reckoning_duration_s: f64,
    /// Sensitivity of the Kalman filters, 0 to 1. A higher value gives a faster and a
    /// lower value a more robust filter.
    pub kalman_sensitivity: f64,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            start_m: 0.15,
            end_m: 0.6,
            step_length: 2,
            hwaas: 12,
            profile: Profile::Profile3,
            max_robot_speed: 0.5,
            sweeps_per_frame: 16,
            num_frames_in_recorded_threshold: 50,
            num_std_threshold: 5.0,
            num_mean_threshold: 2.0,
            update_rate: 50.0,
            subsweep_configurations: None,
            peak_sorting_method: PeakSortingMethod::Closest,
            enable_close_proximity_detection: false,
            dead_reckoning_duration_s: 0.5,
            kalman_sensitivity: 0.5,
        }
    }
}

impl DetectorConfig {
    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::Range`], [`ObstacleError::StepLength`],
    /// [`ObstacleError::SweepsPerFrame`], [`ObstacleError::MaxRobotSpeed`],
    /// [`ObstacleError::UpdateRate`] or [`ObstacleError::Subsweeps`].
    pub fn validate(&self) -> Result<(), ObstacleError> {
        if self.end_m < self.start_m {
            return Err(ObstacleError::Range);
        }

        let step = self.step_length;

        if step == 0 || !(SPARSE_IQ_PPC.is_multiple_of(step) || step.is_multiple_of(SPARSE_IQ_PPC))
        {
            return Err(ObstacleError::StepLength);
        }

        if self.sweeps_per_frame < 2 {
            return Err(ObstacleError::SweepsPerFrame);
        }

        if !is_positive(self.max_robot_speed) {
            return Err(ObstacleError::MaxRobotSpeed);
        }

        if !is_positive(self.update_rate) {
            return Err(ObstacleError::UpdateRate);
        }

        self.validate_subsweeps()
    }

    /// Checks the number of custom subsweeps.
    fn validate_subsweeps(&self) -> Result<(), ObstacleError> {
        let Some(subsweeps) = &self.subsweep_configurations else {
            return Ok(());
        };
        let min = if self.enable_close_proximity_detection {
            2
        } else {
            1
        };

        if subsweeps.len() < min || subsweeps.len() > MAX_SUBSWEEPS {
            return Err(ObstacleError::Subsweeps);
        }

        Ok(())
    }

    /// Returns the sensor config of the detector: the close proximity subsweep first, if
    /// enabled, then the range subsweep or the custom subsweeps.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::validate`], and [`ObstacleError::Range`] if
    /// the range does not fit a subsweep.
    pub fn sensor_config(&self) -> Result<SensorConfig, ObstacleError> {
        self.validate()?;

        let mut subsweeps: Vec<SubsweepConfig> = match &self.subsweep_configurations {
            Some(custom) => custom.clone(),
            None if self.enable_close_proximity_detection => {
                vec![close_proximity_subsweep(), self.range_subsweep()?]
            }
            None => vec![self.range_subsweep()?],
        };

        for subsweep in &mut subsweeps {
            subsweep.phase_enhancement = true;
        }

        let mut config = SensorConfig {
            sweeps_per_frame: self.sweeps_per_frame,
            sweep_rate: Some(to_f32(
                self.max_robot_speed / (PERCEIVED_WAVELENGTH_M / 2.0),
            )),
            inter_sweep_idle_state: IdleState::Ready,
            inter_frame_idle_state: IdleState::Ready,
            ..SensorConfig::default()
        };
        set_subsweeps(&mut config, &subsweeps)?;

        Ok(config)
    }

    /// Returns the sensor config of the obstacle processor: [`DetectorConfig::sensor_config`]
    /// without the close proximity subsweep.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`].
    pub fn obstacle_sensor_config(&self) -> Result<SensorConfig, ObstacleError> {
        let mut config = self.sensor_config()?;

        if self.enable_close_proximity_detection {
            config.subsweeps.remove(0);
        }

        Ok(config)
    }

    /// Returns the sensor config of the close proximity processor: the first subsweep of
    /// [`DetectorConfig::sensor_config`]. `None` without close proximity detection.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`].
    pub fn close_proximity_sensor_config(&self) -> Result<Option<SensorConfig>, ObstacleError> {
        if !self.enable_close_proximity_detection {
            return Ok(None);
        }

        let mut config = self.sensor_config()?;
        config.subsweeps.truncate(1);

        Ok(Some(config))
    }

    /// Returns the session config of the detector: one group per sensor, in the order of
    /// `sensor_ids`, with the update rate.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`], and
    /// [`ObstacleError::Sensors`] if the IDs are empty, repeat or are more than 4.
    pub fn session_config(&self, sensor_ids: &[u8]) -> Result<SessionConfig, ObstacleError> {
        check_sensor_ids(sensor_ids)?;

        let config = self.sensor_config()?;
        let mut session = SessionConfig {
            update_rate: Some(to_f32(self.update_rate)),
            ..SessionConfig::default()
        };

        for &sensor_id in sensor_ids {
            let group = sensor_group(&[sensor_id], &config)?;
            session
                .groups
                .push(group)
                .map_err(|_| ObstacleError::Sensors)?;
        }

        Ok(session)
    }

    /// Returns the session config of the offset calibration: the loopback of all sensors
    /// in one group, one frame.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::Sensors`] if the IDs are empty, repeat or are more than 5.
    pub fn offset_session_config(&self, sensor_ids: &[u8]) -> Result<SessionConfig, ObstacleError> {
        check_sensor_ids(sensor_ids)?;

        let mut config = SensorConfig {
            sweeps_per_frame: 1,
            ..SensorConfig::default()
        };
        let loopback = SubsweepConfig {
            start_point: OFFSET_START_POINT,
            num_points: OFFSET_POINTS,
            step_length: 1,
            profile: Profile::Profile1,
            hwaas: OFFSET_HWAAS,
            enable_loopback: true,
            phase_enhancement: true,
            ..SubsweepConfig::default()
        };
        set_subsweeps(&mut config, &[loopback])?;

        single_group_session(sensor_ids, &config)
    }

    /// Returns the session config of the threshold calibration: the obstacle subsweeps of
    /// all sensors in one group.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`], and
    /// [`ObstacleError::Sensors`] if the IDs are empty, repeat or are more than 5.
    pub fn threshold_session_config(
        &self,
        sensor_ids: &[u8],
    ) -> Result<SessionConfig, ObstacleError> {
        check_sensor_ids(sensor_ids)?;

        single_group_session(sensor_ids, &self.obstacle_sensor_config()?)
    }

    /// Returns the subsweep of the range, widened by the margins of the depth filter.
    fn range_subsweep(&self) -> Result<SubsweepConfig, ObstacleError> {
        let margin = i64::try_from(distance_filter_edge_margin(self.profile, self.step_length))
            .map_err(|_| ObstacleError::Range)?;
        let step = i64::from(self.step_length);
        let step_m = APPROX_BASE_STEP_LENGTH_M * f64::from(self.step_length);
        // The margin is a number of points. The start is in base points, so it moves by
        // margin * step. The point count grows by 2 * margin points, as in exptool
        // (obstacle/_detector.py, lines 604-614).
        let start = trunc_to_i64(self.start_m / APPROX_BASE_STEP_LENGTH_M) - margin * step;
        let points = trunc_to_i64((self.end_m - self.start_m) / step_m) + 2 * margin;

        Ok(SubsweepConfig {
            start_point: i32::try_from(start).map_err(|_| ObstacleError::Range)?,
            num_points: u16::try_from(points).map_err(|_| ObstacleError::Range)?,
            step_length: self.step_length,
            profile: self.profile,
            hwaas: self.hwaas,
            prf: Prf::Prf15_6MHz,
            ..SubsweepConfig::default()
        })
    }

    /// Returns the parameters of the obstacle processor.
    fn processor_config(&self) -> ProcessorConfig {
        ProcessorConfig {
            num_std_threshold: self.num_std_threshold,
            num_mean_threshold: self.num_mean_threshold,
            peak_sorting_method: self.peak_sorting_method,
            max_robot_speed: self.max_robot_speed,
            dead_reckoning_duration_s: self.dead_reckoning_duration_s,
            sensitivity: self.kalman_sensitivity,
        }
    }
}

/// First point of the offset calibration subsweep.
const OFFSET_START_POINT: i32 = -30;

/// Points of the offset calibration subsweep.
const OFFSET_POINTS: u16 = 50;

/// HWAAS of the offset calibration subsweep.
const OFFSET_HWAAS: u16 = 64;

/// Returns the close proximity subsweep: 2 points from 0.02 m with profile 1.
fn close_proximity_subsweep() -> SubsweepConfig {
    SubsweepConfig {
        start_point: 8,
        num_points: 2,
        step_length: 6,
        profile: Profile::Profile1,
        hwaas: 40,
        prf: Prf::Prf15_6MHz,
        ..SubsweepConfig::default()
    }
}

/// Returns `true` for a positive and finite value.
fn is_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

/// Replaces the subsweeps of a sensor config.
fn set_subsweeps(
    config: &mut SensorConfig,
    subsweeps: &[SubsweepConfig],
) -> Result<(), ObstacleError> {
    config.subsweeps.clear();

    for subsweep in subsweeps {
        config
            .subsweeps
            .push(*subsweep)
            .map_err(|_| ObstacleError::Subsweeps)?;
    }

    Ok(())
}

/// Checks that the sensor IDs are not empty and unique.
fn check_sensor_ids(sensor_ids: &[u8]) -> Result<(), ObstacleError> {
    let unique = sensor_ids
        .iter()
        .enumerate()
        .all(|(i, id)| !sensor_ids[..i].contains(id));

    if sensor_ids.is_empty() || !unique {
        return Err(ObstacleError::Sensors);
    }

    Ok(())
}

/// Returns a group of the sensors with the same config.
fn sensor_group(sensor_ids: &[u8], config: &SensorConfig) -> Result<SensorGroup, ObstacleError> {
    let mut group = SensorGroup::new();

    for &sensor_id in sensor_ids {
        group
            .push(SensorEntry {
                sensor_id,
                config: config.clone(),
            })
            .map_err(|_| ObstacleError::Sensors)?;
    }

    Ok(group)
}

/// Returns a session with all sensors in one group, without an update rate.
fn single_group_session(
    sensor_ids: &[u8],
    config: &SensorConfig,
) -> Result<SessionConfig, ObstacleError> {
    let mut session = SessionConfig::default();
    session
        .groups
        .push(sensor_group(sensor_ids, config)?)
        .map_err(|_| ObstacleError::Sensors)?;

    Ok(session)
}

/// Converts a rate to `f32`, the precision of the configs.
#[expect(
    clippy::cast_possible_truncation,
    reason = "rates are small positive numbers that f32 holds to 7 digits"
)]
fn to_f32(value: f64) -> f32 {
    value as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_is_valid() {
        let config = DetectorConfig::default();
        assert_eq!(config.validate(), Ok(()));
        assert_eq!(config.sensor_config().unwrap().validate(), Ok(()));
    }

    #[test]
    fn session_has_one_group_per_sensor() {
        let config = DetectorConfig::default();
        let session = config.session_config(&[1, 2]).unwrap();
        assert_eq!(session.groups.len(), 2);
        assert_eq!(session.validate(), Ok(()));

        let threshold = config.threshold_session_config(&[1, 2]).unwrap();
        assert_eq!(threshold.groups.len(), 1);
        assert_eq!(threshold.groups[0].len(), 2);

        assert_eq!(
            config.session_config(&[1, 1]).err(),
            Some(ObstacleError::Sensors)
        );
        assert_eq!(
            config.session_config(&[]).err(),
            Some(ObstacleError::Sensors)
        );
        assert_eq!(
            config.session_config(&[1, 2, 3, 4, 5]).err(),
            Some(ObstacleError::Sensors)
        );
    }

    #[test]
    fn close_proximity_splits_the_subsweeps() {
        let config = DetectorConfig {
            enable_close_proximity_detection: true,
            ..DetectorConfig::default()
        };
        assert_eq!(config.sensor_config().unwrap().subsweeps.len(), 2);
        assert_eq!(config.obstacle_sensor_config().unwrap().subsweeps.len(), 1);
        let close = config.close_proximity_sensor_config().unwrap().unwrap();
        assert_eq!(close.subsweeps[0].num_points, 2);
    }

    #[test]
    fn invalid_configs_fail() {
        let bad = [
            (
                DetectorConfig {
                    end_m: 0.1,
                    ..DetectorConfig::default()
                },
                ObstacleError::Range,
            ),
            (
                DetectorConfig {
                    step_length: 5,
                    ..DetectorConfig::default()
                },
                ObstacleError::StepLength,
            ),
            (
                DetectorConfig {
                    sweeps_per_frame: 1,
                    ..DetectorConfig::default()
                },
                ObstacleError::SweepsPerFrame,
            ),
            (
                DetectorConfig {
                    max_robot_speed: 0.0,
                    ..DetectorConfig::default()
                },
                ObstacleError::MaxRobotSpeed,
            ),
            (
                DetectorConfig {
                    subsweep_configurations: Some(vec![SubsweepConfig::default()]),
                    enable_close_proximity_detection: true,
                    ..DetectorConfig::default()
                },
                ObstacleError::Subsweeps,
            ),
        ];

        for (config, error) in bad {
            assert_eq!(config.validate(), Err(error), "{config:?}");
        }
    }
}
