//! Configuration of the presence detector: range, profile, step length and subsweeps,
//! and its translation to a sensor config and a [`PresenceConfig`].
//!
//! Port of `acconeer.exptool.a121.algo.presence._detector` and `_configs` (Clear BSD,
//! Copyright Acconeer AB).
//!
//! The detector measures one sensor. With automatic subsweeps, the range is split into
//! subsweeps with their own profile and HWAAS. Otherwise, one subsweep covers the range
//! with the highest profile free of direct leakage.
//!
//! The Python detector measures the frame rate of the sensor and uses it if it differs
//! more than 10 % from the config. This port has no sensor: it always uses the configured
//! frame rate.

use core::fmt;

use a121::{ConfigError, IdleState, Profile, SPARSE_IQ_PPC, SensorConfig, SubsweepConfig};

use super::{Presence, PresenceConfig, PresenceError, subsweeps};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, distances_m, max_measurable_distance_m,
    max_profile_without_direct_leakage, max_step_length, select_prf, trunc_to_i64,
};
use crate::prelude::*;

/// Order of the sweep difference of the noise estimate. The frames need more sweeps.
const NOISE_ESTIMATION_DIFF_ORDER: u16 = 3;

/// An error of the presence detector config.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PresenceDetectorError {
    /// The sweeps per frame are 3 or fewer.
    SweepsPerFrame,
    /// The start is after the end, an end is not finite, or the range ends farther than
    /// the lowest PRF measures.
    Range,
    /// The step length is not a divisor or a multiple of 24.
    StepLength,
    /// No PRF reaches the end of a subsweep.
    NoPrf,
    /// The frame rate is not positive and finite.
    FrameRate,
    /// The number of zones is 0, or fewer than the zones for the wake up.
    Zones,
    /// The sensor config breaks a rule of the sensor.
    Sensor(ConfigError),
    /// The presence processor rejects the config or a frame.
    Presence(PresenceError),
}

impl fmt::Display for PresenceDetectorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SweepsPerFrame => f.write_str("sweeps per frame must be more than 3"),
            Self::Range => f.write_str("range must be finite, ascending and end before 24 m"),
            Self::StepLength => f.write_str("step length must be a divisor or multiple of 24"),
            Self::NoPrf => f.write_str("no PRF reaches the end of a subsweep"),
            Self::FrameRate => f.write_str("frame rate must be positive and finite"),
            Self::Zones => f.write_str("zones must be 1 or more and cover the wake up zones"),
            Self::Sensor(error) => write!(f, "invalid sensor config: {error}"),
            Self::Presence(error) => write!(f, "presence processor: {error}"),
        }
    }
}

impl core::error::Error for PresenceDetectorError {}

impl From<ConfigError> for PresenceDetectorError {
    fn from(error: ConfigError) -> Self {
        Self::Sensor(error)
    }
}

impl From<PresenceError> for PresenceDetectorError {
    fn from(error: PresenceError) -> Self {
        Self::Presence(error)
    }
}

/// Configuration of the presence detector.
///
/// The defaults are the defaults of the Acconeer presence detector.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorConfig {
    /// Start of the range, in meters.
    pub start_m: f64,
    /// End of the range, in meters. Not before `start_m`, and at most 24 m.
    pub end_m: f64,
    /// Profile. `None` selects the highest profile free of direct leakage at `start_m`.
    /// Automatic subsweeps ignore it.
    pub profile: Option<Profile>,
    /// Step length, in base points. `None` selects the longest step for the profile.
    /// Must be a divisor or a multiple of 24. Automatic subsweeps ignore it.
    pub step_length: Option<u16>,
    /// Frame rate, in hertz.
    pub frame_rate: f32,
    /// Sweeps per frame. Must be more than 3.
    pub sweeps_per_frame: u16,
    /// Splits the range into subsweeps with their own profile and HWAAS.
    pub automatic_subsweeps: bool,
    /// Signal quality of the automatic subsweeps, in dB. A higher value gives more HWAAS:
    /// better SNR and more power.
    pub signal_quality: f64,
    /// HWAAS without automatic subsweeps.
    pub hwaas: u16,
    /// Idle state between frames.
    pub inter_frame_idle_state: IdleState,
    /// Enables the detection of fast motion within a frame.
    pub intra_enable: bool,
    /// Intra score above which presence is detected.
    pub intra_detection_threshold: f32,
    /// Time constant of the intra-frame deviation filter, in seconds.
    pub intra_frame_time_const_s: f32,
    /// Time constant of the intra score output filter, in seconds.
    pub intra_output_time_const_s: f32,
    /// Enables the detection of slow motion between frames.
    pub inter_enable: bool,
    /// Inter score above which presence is detected.
    pub inter_detection_threshold: f32,
    /// Cutoff of the fast inter-frame low-pass filter, in hertz. Above half the frame
    /// rate, the filter is off.
    pub inter_frame_fast_cutoff_hz: f32,
    /// Cutoff of the slow inter-frame low-pass filter, in hertz.
    pub inter_frame_slow_cutoff_hz: f32,
    /// Time constant of the inter-frame deviation filter, in seconds.
    pub inter_frame_deviation_time_const_s: f32,
    /// Time constant of the inter score output filter, in seconds.
    pub inter_output_time_const_s: f32,
    /// Seconds of falling inter score after which the score decays faster. `None` or 0
    /// disables the timeout.
    pub inter_frame_presence_timeout_s: Option<u32>,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            start_m: 0.3,
            end_m: 2.5,
            profile: None,
            step_length: None,
            frame_rate: 12.0,
            sweeps_per_frame: 16,
            automatic_subsweeps: false,
            signal_quality: 15.0,
            hwaas: 32,
            inter_frame_idle_state: IdleState::DeepSleep,
            intra_enable: true,
            intra_detection_threshold: 1.3,
            intra_frame_time_const_s: 0.15,
            intra_output_time_const_s: 0.3,
            inter_enable: true,
            inter_detection_threshold: 1.0,
            inter_frame_fast_cutoff_hz: 6.0,
            inter_frame_slow_cutoff_hz: 0.2,
            inter_frame_deviation_time_const_s: 0.5,
            inter_output_time_const_s: 2.0,
            inter_frame_presence_timeout_s: Some(3),
        }
    }
}

/// Point layout of the single subsweep without automatic subsweeps.
#[derive(Debug, Clone, Copy)]
struct ManualLayout {
    /// Profile.
    profile: Profile,
    /// Step length, in base points.
    step_length: u16,
    /// First point, in base points.
    start_point: i32,
    /// Number of points.
    num_points: u16,
    /// Last point, in base points.
    end_point: i64,
}

impl DetectorConfig {
    /// Returns the preset for short ranges: 0.06 m to 1 m at 10 Hz.
    #[must_use]
    pub fn short_range() -> Self {
        Self {
            start_m: 0.06,
            end_m: 1.0,
            frame_rate: 10.0,
            automatic_subsweeps: true,
            signal_quality: 30.0,
            hwaas: 16,
            intra_detection_threshold: 1.4,
            inter_frame_fast_cutoff_hz: 5.0,
            ..Self::default()
        }
    }

    /// Returns the preset for medium ranges: 0.3 m to 2.5 m at 12 Hz.
    #[must_use]
    pub fn medium_range() -> Self {
        Self {
            automatic_subsweeps: true,
            signal_quality: 20.0,
            ..Self::default()
        }
    }

    /// Returns the preset for long ranges: 5 m to 7.5 m at 12 Hz.
    #[must_use]
    pub fn long_range() -> Self {
        Self {
            start_m: 5.0,
            end_m: 7.5,
            automatic_subsweeps: true,
            signal_quality: 10.0,
            hwaas: 128,
            intra_detection_threshold: 1.2,
            inter_detection_threshold: 0.8,
            ..Self::default()
        }
    }

    /// Returns the preset for low power: 0.38 m to 0.67 m with profile 5 at 0.7 Hz.
    #[must_use]
    pub fn low_power() -> Self {
        Self {
            start_m: 0.38,
            end_m: 0.67,
            profile: Some(Profile::Profile5),
            frame_rate: 0.7,
            signal_quality: 20.0,
            sweeps_per_frame: 8,
            hwaas: 8,
            intra_detection_threshold: 1.7,
            intra_frame_time_const_s: 0.3,
            inter_detection_threshold: 1.2,
            inter_frame_fast_cutoff_hz: 5.0,
            inter_output_time_const_s: 0.5,
            inter_frame_presence_timeout_s: Some(2),
            ..Self::default()
        }
    }

    /// Checks the config and the sensor config that it gives.
    ///
    /// # Errors
    ///
    /// Returns [`PresenceDetectorError::SweepsPerFrame`],
    /// [`PresenceDetectorError::Range`], [`PresenceDetectorError::StepLength`],
    /// [`PresenceDetectorError::FrameRate`], the errors of
    /// [`DetectorConfig::sensor_config`], and [`PresenceDetectorError::Sensor`] if the
    /// sensor config breaks a rule of the sensor.
    pub fn validate(&self) -> Result<(), PresenceDetectorError> {
        if self.sweeps_per_frame <= NOISE_ESTIMATION_DIFF_ORDER {
            return Err(PresenceDetectorError::SweepsPerFrame);
        }

        if !(self.frame_rate.is_finite() && self.frame_rate > 0.0) {
            return Err(PresenceDetectorError::FrameRate);
        }

        self.sensor_config()?.validate()?;

        Ok(())
    }

    /// Checks the range and the step length, the checks before the sensor config.
    fn validate_range(&self) -> Result<(), PresenceDetectorError> {
        let max_m = max_measurable_distance_m(a121::Prf::Prf5_2MHz);
        let range_ok = self.start_m.is_finite()
            && self.end_m.is_finite()
            && self.start_m <= self.end_m
            && self.end_m <= max_m.trunc();

        if !range_ok {
            return Err(PresenceDetectorError::Range);
        }

        let step_ok = self.step_length.is_none_or(|step| {
            step > 0 && (SPARSE_IQ_PPC.is_multiple_of(step) || step.is_multiple_of(SPARSE_IQ_PPC))
        });

        if !step_ok {
            return Err(PresenceDetectorError::StepLength);
        }

        Ok(())
    }

    /// Returns the sensor config of the detector.
    ///
    /// # Errors
    ///
    /// Returns [`PresenceDetectorError::Range`] or [`PresenceDetectorError::StepLength`]
    /// for an invalid range or step length, and [`PresenceDetectorError::NoPrf`] if no PRF
    /// reaches the end of a subsweep.
    pub fn sensor_config(&self) -> Result<SensorConfig, PresenceDetectorError> {
        self.validate_range()?;

        let subsweeps = if self.automatic_subsweeps {
            subsweeps::subsweep_configs(self.start_m, self.end_m, self.signal_quality)?
        } else {
            vec![self.manual_subsweep()?]
        };
        let mut config = SensorConfig {
            sweeps_per_frame: self.sweeps_per_frame,
            frame_rate: Some(self.frame_rate),
            inter_frame_idle_state: self.inter_frame_idle_state,
            ..SensorConfig::default()
        };
        config.subsweeps.clear();

        for subsweep in subsweeps {
            config
                .subsweeps
                .push(subsweep)
                .map_err(|_| PresenceDetectorError::Range)?;
        }

        Ok(config)
    }

    /// Returns the single subsweep without automatic subsweeps.
    fn manual_subsweep(&self) -> Result<SubsweepConfig, PresenceDetectorError> {
        let layout = self.manual_layout()?;

        #[expect(
            clippy::cast_precision_loss,
            reason = "the end point is below 10^4 for a range of at most 24 m"
        )]
        let end_m = layout.end_point as f64 * APPROX_BASE_STEP_LENGTH_M;

        if end_m >= max_measurable_distance_m(a121::Prf::Prf5_2MHz) {
            return Err(PresenceDetectorError::Range);
        }

        Ok(SubsweepConfig {
            profile: layout.profile,
            start_point: layout.start_point,
            num_points: layout.num_points,
            step_length: layout.step_length,
            prf: select_prf(end_m, layout.profile).ok_or(PresenceDetectorError::NoPrf)?,
            hwaas: self.hwaas,
            ..SubsweepConfig::default()
        })
    }

    /// Returns the profile, step length and points of the single subsweep.
    fn manual_layout(&self) -> Result<ManualLayout, PresenceDetectorError> {
        let profile = self
            .profile
            .unwrap_or_else(|| max_profile_without_direct_leakage(self.start_m));
        let step_length = self.step_length.unwrap_or_else(|| max_step_length(profile));
        let step_m = f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M;
        let start_point = trunc_to_i64((self.start_m / APPROX_BASE_STEP_LENGTH_M).floor());
        let num_points = trunc_to_i64(((self.end_m - self.start_m) / step_m).ceil() + 1.0);

        Ok(ManualLayout {
            profile,
            step_length,
            start_point: i32::try_from(start_point).map_err(|_| PresenceDetectorError::Range)?,
            num_points: u16::try_from(num_points).map_err(|_| PresenceDetectorError::Range)?,
            end_point: start_point + (num_points - 1) * i64::from(step_length),
        })
    }

    /// Returns the parameters of the presence processor.
    #[must_use]
    pub fn presence_config(&self) -> PresenceConfig {
        PresenceConfig {
            intra_enable: self.intra_enable,
            inter_enable: self.inter_enable,
            intra_detection_threshold: self.intra_detection_threshold,
            inter_detection_threshold: self.inter_detection_threshold,
            inter_frame_presence_timeout_s: self.inter_frame_presence_timeout_s,
            inter_frame_fast_cutoff_hz: self.inter_frame_fast_cutoff_hz,
            inter_frame_slow_cutoff_hz: self.inter_frame_slow_cutoff_hz,
            inter_frame_deviation_time_const_s: self.inter_frame_deviation_time_const_s,
            inter_output_time_const_s: self.inter_output_time_const_s,
            intra_frame_time_const_s: self.intra_frame_time_const_s,
            intra_output_time_const_s: self.intra_output_time_const_s,
        }
    }

    /// Returns a presence processor for the frames of [`DetectorConfig::sensor_config`].
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it. The processor uses all points of all subsweeps.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::validate`].
    pub fn presence(&self, base_step_length_m: f64) -> Result<Presence, PresenceDetectorError> {
        self.validate()?;

        let sensor_config = self.sensor_config()?;
        let distances = distances_m(&sensor_config, base_step_length_m)
            .into_iter()
            .map(to_f32)
            .collect();

        Ok(Presence::new(
            self.presence_config(),
            self.frame_rate,
            distances,
        )?)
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

/// The measured range of a sensor config of the presence detector.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorMetadata {
    /// First measured distance, in meters, from the approximate base step length.
    pub start_m: f64,
    /// Last measured distance, in meters, from the approximate base step length.
    pub end_m: f64,
    /// Distance between the points, in meters. `None` with more than one subsweep.
    pub step_length_m: Option<f64>,
    /// Number of points of all subsweeps.
    pub num_points: usize,
    /// Profile. `None` with more than one subsweep.
    pub profile: Option<Profile>,
}

impl DetectorMetadata {
    /// Returns the measured range of `sensor_config`.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    #[must_use]
    pub fn new(sensor_config: &SensorConfig, base_step_length_m: f64) -> Self {
        let subsweeps = &sensor_config.subsweeps;
        let single = subsweeps.len() == 1;
        let first = subsweeps.first();
        let end_point = subsweeps.last().map_or(0, |s| {
            i64::from(s.start_point) + (i64::from(s.num_points) - 1) * i64::from(s.step_length)
        });

        #[expect(
            clippy::cast_precision_loss,
            reason = "point numbers of a sensor config stay far below 2^53, which is exact in f64"
        )]
        let end_m = end_point as f64 * APPROX_BASE_STEP_LENGTH_M;

        Self {
            start_m: first.map_or(0.0, |s| {
                f64::from(s.start_point) * APPROX_BASE_STEP_LENGTH_M
            }),
            end_m,
            step_length_m: first
                .filter(|_| single)
                .map(|s| base_step_length_m * f64::from(s.step_length)),
            num_points: subsweeps.iter().map(|s| usize::from(s.num_points)).sum(),
            profile: first.filter(|_| single).map(|s| s.profile),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_valid() {
        for config in [
            DetectorConfig::default(),
            DetectorConfig::short_range(),
            DetectorConfig::medium_range(),
            DetectorConfig::long_range(),
            DetectorConfig::low_power(),
        ] {
            assert_eq!(config.validate(), Ok(()), "{config:?}");
        }
    }

    #[test]
    fn rejects_bad_step_length_and_range() {
        let config = DetectorConfig {
            step_length: Some(5),
            ..DetectorConfig::default()
        };
        assert_eq!(config.validate(), Err(PresenceDetectorError::StepLength));

        let config = DetectorConfig {
            start_m: 2.0,
            end_m: 1.0,
            ..DetectorConfig::default()
        };
        assert_eq!(config.validate(), Err(PresenceDetectorError::Range));
    }
}
