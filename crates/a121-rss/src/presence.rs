//! Acconeer's presence detector library: config, metadata and results.
//!
//! The detector reports motion in a range: fast motion inside a frame (intra) and slow
//! motion between frames (inter). It chooses the sensor settings from [`Config`].
//!
//! The types in this module do not call the library, so they exist without the SDK too.
//! `Detector` (SDK builds only) runs the detector on a `Sensor`.
//!
//! # Sequence
//!
//! ```mermaid
//! flowchart LR
//!     new[Detector::new] --> sensor_cal[Sensor::calibrate]
//!     sensor_cal --> prepare[Detector::prepare]
//!     prepare --> measure[Detector::measure]
//!     measure --> measure
//!     measure -->|calibration_needed| sensor_cal
//! ```

use a121::{IdleState, Profile, ResultInfo};

use crate::Error;
use crate::detector_config::{check_finite, check_order, check_range};

#[cfg(a121_rss_sdk)]
mod detector;

#[cfg(a121_rss_sdk)]
pub use detector::Detector;

/// Fewest sweeps per frame that the presence detector accepts.
const MIN_SWEEPS_PER_FRAME: u16 = 6;

/// Longest inter-frame presence timeout in seconds.
const MAX_PRESENCE_TIMEOUT_S: u16 = 30;

/// Lowest HWAAS of the A121.
const MIN_HWAAS: u16 = 1;

/// Highest HWAAS of the A121.
const MAX_HWAAS: u16 = 511;

/// Parameters of the presence detector.
///
/// A `None` field keeps the value that the library sets when it creates the config. Use
/// [`Config::default`] for all library values, then set the fields you need.
///
/// With `automatic_subsweeps`, the detector sets the step length, the profile and the
/// HWAAS itself from the range and the signal quality.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Config {
    /// Start of the range in meters. Must be less than `end_m` if both are set.
    pub start_m: Option<f32>,
    /// End of the range in meters.
    pub end_m: Option<f32>,
    /// Step length in base points of about 2.5 mm. Must be 1 or more. Only without
    /// automatic step length and without automatic subsweeps.
    pub step_length: Option<u16>,
    /// Chooses the longest step length that still covers the range.
    pub auto_step_length: Option<bool>,
    /// Profile. Only without automatic profile and without automatic subsweeps.
    pub profile: Option<Profile>,
    /// Chooses the highest profile that the direct leakage allows at the range start.
    pub auto_profile: Option<bool>,
    /// Idle state of the sensor between frames.
    pub inter_frame_idle_state: Option<IdleState>,
    /// Hardware accelerated average samples, from 1 to 511.
    pub hwaas: Option<u16>,
    /// Sweeps in each frame. Must be 6 or more.
    pub sweeps_per_frame: Option<u16>,
    /// Frame rate in hertz. Must be more than 0.
    pub frame_rate_hz: Option<f32>,
    /// The application, not the sensor, keeps the frame rate. It must stay within 10 % of
    /// `frame_rate_hz`.
    pub frame_rate_app_driven: Option<bool>,
    /// The sensor ID, 1 on the XM125.
    pub sensor_id: Option<u32>,
    /// Resets the detector filters on each `Detector::prepare`.
    pub reset_filters_on_prepare: Option<bool>,
    /// Seconds of falling inter score before the score falls faster, from 0 to 30. 0 sets
    /// no timeout.
    pub inter_frame_presence_timeout_s: Option<u16>,
    /// Enables the detection of fast motion inside a frame.
    pub intra_detection: Option<bool>,
    /// Detection threshold of the intra score.
    pub intra_detection_threshold: Option<f32>,
    /// Enables the detection of slow motion between frames.
    pub inter_detection: Option<bool>,
    /// Detection threshold of the inter score.
    pub inter_detection_threshold: Option<f32>,
    /// Time constant in seconds of the low-pass filter on the inter-frame deviation.
    pub inter_frame_deviation_time_const_s: Option<f32>,
    /// Cutoff in hertz of the fast low-pass filter on the sweep mean. Above half the frame
    /// rate, the filter is off.
    pub inter_frame_fast_cutoff_hz: Option<f32>,
    /// Cutoff in hertz of the slow low-pass filter on the sweep mean.
    pub inter_frame_slow_cutoff_hz: Option<f32>,
    /// Time constant in seconds of the depth filter of the intra part.
    pub intra_frame_time_const_s: Option<f32>,
    /// Time constant in seconds of the intra output.
    pub intra_output_time_const_s: Option<f32>,
    /// Time constant in seconds of the inter output.
    pub inter_output_time_const_s: Option<f32>,
    /// Splits the range into subsweeps with settings that the detector chooses.
    pub automatic_subsweeps: Option<bool>,
    /// Signal quality in dB. Only with automatic subsweeps.
    pub signal_quality_db: Option<f32>,
}

/// One setter call of the library config, made from a [`Config`] field.
#[cfg(any(a121_rss_sdk, test))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Setting {
    /// [`Config::start_m`].
    Start(f32),
    /// [`Config::end_m`].
    End(f32),
    /// [`Config::step_length`].
    StepLength(u16),
    /// [`Config::auto_step_length`].
    AutoStepLength(bool),
    /// [`Config::profile`].
    Profile(Profile),
    /// [`Config::auto_profile`].
    AutoProfile(bool),
    /// [`Config::inter_frame_idle_state`].
    InterFrameIdleState(IdleState),
    /// [`Config::hwaas`].
    Hwaas(u16),
    /// [`Config::sweeps_per_frame`].
    SweepsPerFrame(u16),
    /// [`Config::frame_rate_hz`].
    FrameRate(f32),
    /// [`Config::frame_rate_app_driven`].
    FrameRateAppDriven(bool),
    /// [`Config::sensor_id`].
    SensorId(u32),
    /// [`Config::reset_filters_on_prepare`].
    ResetFiltersOnPrepare(bool),
    /// [`Config::inter_frame_presence_timeout_s`].
    InterFramePresenceTimeout(u16),
    /// [`Config::intra_detection`].
    IntraDetection(bool),
    /// [`Config::intra_detection_threshold`].
    IntraDetectionThreshold(f32),
    /// [`Config::inter_detection`].
    InterDetection(bool),
    /// [`Config::inter_detection_threshold`].
    InterDetectionThreshold(f32),
    /// [`Config::inter_frame_deviation_time_const_s`].
    InterFrameDeviationTimeConst(f32),
    /// [`Config::inter_frame_fast_cutoff_hz`].
    InterFrameFastCutoff(f32),
    /// [`Config::inter_frame_slow_cutoff_hz`].
    InterFrameSlowCutoff(f32),
    /// [`Config::intra_frame_time_const_s`].
    IntraFrameTimeConst(f32),
    /// [`Config::intra_output_time_const_s`].
    IntraOutputTimeConst(f32),
    /// [`Config::inter_output_time_const_s`].
    InterOutputTimeConst(f32),
    /// [`Config::automatic_subsweeps`].
    AutomaticSubsweeps(bool),
    /// [`Config::signal_quality_db`].
    SignalQuality(f32),
}

impl Config {
    /// Checks the parameters that have a documented range.
    ///
    /// The library checks the config again when the detector is created.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidParameter`] with the parameter name if a float is not
    /// finite, the range end is not after its start, the step length is 0, the HWAAS is
    /// outside 1 to 511, there are fewer than 6 sweeps per frame, the frame rate is not
    /// positive, or the presence timeout is more than 30 s.
    pub fn validate(&self) -> Result<(), Error> {
        check_finite(&self.floats())?;
        check_order(self.start_m, self.end_m)?;
        check_range("step_length", self.step_length, 1, u16::MAX)?;
        check_range("hwaas", self.hwaas, MIN_HWAAS, MAX_HWAAS)?;
        check_range(
            "sweeps_per_frame",
            self.sweeps_per_frame,
            MIN_SWEEPS_PER_FRAME,
            u16::MAX,
        )?;
        check_range(
            "inter_frame_presence_timeout_s",
            self.inter_frame_presence_timeout_s,
            0,
            MAX_PRESENCE_TIMEOUT_S,
        )?;
        if self.frame_rate_hz.is_some_and(|rate| rate <= 0.0) {
            return Err(Error::InvalidParameter("frame_rate_hz"));
        }

        Ok(())
    }

    /// Returns the float parameters with their names, for the finite check.
    fn floats(&self) -> [(&'static str, Option<f32>); 12] {
        [
            ("start_m", self.start_m),
            ("end_m", self.end_m),
            ("frame_rate_hz", self.frame_rate_hz),
            ("intra_detection_threshold", self.intra_detection_threshold),
            ("inter_detection_threshold", self.inter_detection_threshold),
            (
                "inter_frame_deviation_time_const_s",
                self.inter_frame_deviation_time_const_s,
            ),
            (
                "inter_frame_fast_cutoff_hz",
                self.inter_frame_fast_cutoff_hz,
            ),
            (
                "inter_frame_slow_cutoff_hz",
                self.inter_frame_slow_cutoff_hz,
            ),
            ("intra_frame_time_const_s", self.intra_frame_time_const_s),
            ("intra_output_time_const_s", self.intra_output_time_const_s),
            ("inter_output_time_const_s", self.inter_output_time_const_s),
            ("signal_quality_db", self.signal_quality_db),
        ]
    }

    #[cfg(any(a121_rss_sdk, test))]
    /// Validates the config and calls `set` once for each field that is `Some`.
    ///
    /// # Errors
    ///
    /// Returns the error of [`Config::validate`]. Then `set` is not called.
    pub(crate) fn apply(&self, set: impl FnMut(Setting)) -> Result<(), Error> {
        self.validate()?;
        self.settings().into_iter().flatten().for_each(set);

        Ok(())
    }

    /// Returns one optional setting per field, in the order of the library setters.
    #[cfg(any(a121_rss_sdk, test))]
    fn settings(&self) -> [Option<Setting>; 26] {
        [
            self.start_m.map(Setting::Start),
            self.end_m.map(Setting::End),
            self.step_length.map(Setting::StepLength),
            self.auto_step_length.map(Setting::AutoStepLength),
            self.profile.map(Setting::Profile),
            self.auto_profile.map(Setting::AutoProfile),
            self.inter_frame_idle_state
                .map(Setting::InterFrameIdleState),
            self.hwaas.map(Setting::Hwaas),
            self.sweeps_per_frame.map(Setting::SweepsPerFrame),
            self.frame_rate_hz.map(Setting::FrameRate),
            self.frame_rate_app_driven.map(Setting::FrameRateAppDriven),
            self.sensor_id.map(Setting::SensorId),
            self.reset_filters_on_prepare
                .map(Setting::ResetFiltersOnPrepare),
            self.inter_frame_presence_timeout_s
                .map(Setting::InterFramePresenceTimeout),
            self.intra_detection.map(Setting::IntraDetection),
            self.intra_detection_threshold
                .map(Setting::IntraDetectionThreshold),
            self.inter_detection.map(Setting::InterDetection),
            self.inter_detection_threshold
                .map(Setting::InterDetectionThreshold),
            self.inter_frame_deviation_time_const_s
                .map(Setting::InterFrameDeviationTimeConst),
            self.inter_frame_fast_cutoff_hz
                .map(Setting::InterFrameFastCutoff),
            self.inter_frame_slow_cutoff_hz
                .map(Setting::InterFrameSlowCutoff),
            self.intra_frame_time_const_s
                .map(Setting::IntraFrameTimeConst),
            self.intra_output_time_const_s
                .map(Setting::IntraOutputTimeConst),
            self.inter_output_time_const_s
                .map(Setting::InterOutputTimeConst),
            self.automatic_subsweeps.map(Setting::AutomaticSubsweeps),
            self.signal_quality_db.map(Setting::SignalQuality),
        ]
    }
}

/// The measurement layout that the detector chose for its config.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectorMetadata {
    /// Actual start of the range in meters.
    pub start_m: f32,
    /// Actual end of the range in meters.
    pub end_m: f32,
    /// Actual step length in meters. Not valid with automatic subsweeps.
    pub step_length_m: f32,
    /// Number of distance points: the length of the depthwise scores.
    pub num_points: u16,
    /// The profile in use. Not valid with automatic subsweeps. `None` if the library
    /// reports a value that is not a profile.
    pub profile: Option<Profile>,
}

/// The result of one `Detector::measure` call.
///
/// The depthwise scores lie in the radar buffer. They are valid until the next use of the
/// buffer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectorResult<'b> {
    /// Motion is present.
    pub detected: bool,
    /// Amount of fast motion inside the frame.
    pub intra_score: f32,
    /// Amount of slow motion between frames.
    pub inter_score: f32,
    /// Distance to the moving object in meters.
    pub distance_m: f32,
    /// Fast motion per distance point, [`DetectorMetadata::num_points`] values.
    pub depthwise_intra_scores: &'b [f32],
    /// Slow motion per distance point, [`DetectorMetadata::num_points`] values.
    pub depthwise_inter_scores: &'b [f32],
    /// Saturation, frame delay, calibration need and temperature of the frame.
    /// [`ResultInfo::tick`] is always 0. When `calibration_needed` is set, calibrate the
    /// sensor and call `Detector::prepare` again.
    pub info: ResultInfo,
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    /// Returns the settings that `config` makes, or its error.
    fn settings(config: &Config) -> Result<Vec<Setting>, Error> {
        let mut calls = Vec::new();
        config.apply(|setting| calls.push(setting))?;

        Ok(calls)
    }

    #[test]
    fn default_config_makes_no_calls() {
        assert_eq!(settings(&Config::default()), Ok(Vec::new()));
    }

    #[test]
    fn writes_set_fields_in_order() {
        let config = Config {
            start_m: Some(0.1),
            end_m: Some(1.5),
            automatic_subsweeps: Some(true),
            signal_quality_db: Some(25.0),
            inter_frame_idle_state: Some(IdleState::DeepSleep),
            sweeps_per_frame: Some(12),
            frame_rate_hz: Some(5.0),
            sensor_id: Some(1),
            intra_detection_threshold: Some(1.2),
            inter_output_time_const_s: Some(2.0),
            ..Config::default()
        };

        assert_eq!(
            settings(&config),
            Ok(std::vec![
                Setting::Start(0.1),
                Setting::End(1.5),
                Setting::InterFrameIdleState(IdleState::DeepSleep),
                Setting::SweepsPerFrame(12),
                Setting::FrameRate(5.0),
                Setting::SensorId(1),
                Setting::IntraDetectionThreshold(1.2),
                Setting::InterOutputTimeConst(2.0),
                Setting::AutomaticSubsweeps(true),
                Setting::SignalQuality(25.0),
            ])
        );
    }

    #[test]
    fn every_field_maps_to_one_setting() {
        let config = Config {
            start_m: Some(0.1),
            end_m: Some(0.2),
            step_length: Some(1),
            auto_step_length: Some(false),
            profile: Some(Profile::Profile2),
            auto_profile: Some(false),
            inter_frame_idle_state: Some(IdleState::Sleep),
            hwaas: Some(32),
            sweeps_per_frame: Some(6),
            frame_rate_hz: Some(1.0),
            frame_rate_app_driven: Some(true),
            sensor_id: Some(1),
            reset_filters_on_prepare: Some(true),
            inter_frame_presence_timeout_s: Some(30),
            intra_detection: Some(true),
            intra_detection_threshold: Some(1.0),
            inter_detection: Some(true),
            inter_detection_threshold: Some(1.0),
            inter_frame_deviation_time_const_s: Some(0.5),
            inter_frame_fast_cutoff_hz: Some(6.0),
            inter_frame_slow_cutoff_hz: Some(0.2),
            intra_frame_time_const_s: Some(0.15),
            intra_output_time_const_s: Some(0.3),
            inter_output_time_const_s: Some(2.0),
            automatic_subsweeps: Some(false),
            signal_quality_db: Some(15.0),
        };

        assert_eq!(settings(&config).map(|calls| calls.len()), Ok(26));
    }

    #[test]
    fn rejects_invalid_parameters() {
        let cases = [
            (
                Config {
                    start_m: Some(1.0),
                    end_m: Some(1.0),
                    ..Config::default()
                },
                "end_m",
            ),
            (
                Config {
                    step_length: Some(0),
                    ..Config::default()
                },
                "step_length",
            ),
            (
                Config {
                    hwaas: Some(512),
                    ..Config::default()
                },
                "hwaas",
            ),
            (
                Config {
                    sweeps_per_frame: Some(5),
                    ..Config::default()
                },
                "sweeps_per_frame",
            ),
            (
                Config {
                    frame_rate_hz: Some(0.0),
                    ..Config::default()
                },
                "frame_rate_hz",
            ),
            (
                Config {
                    inter_frame_presence_timeout_s: Some(31),
                    ..Config::default()
                },
                "inter_frame_presence_timeout_s",
            ),
            (
                Config {
                    inter_frame_slow_cutoff_hz: Some(f32::INFINITY),
                    ..Config::default()
                },
                "inter_frame_slow_cutoff_hz",
            ),
        ];

        for (config, name) in cases {
            assert_eq!(settings(&config), Err(Error::InvalidParameter(name)));
        }
    }
}
