//! Acconeer's distance detector library: config, calibration storage and results.
//!
//! The detector finds the distances to reflectors in a range. It chooses the sensor
//! settings itself from the range and the other parameters of [`Config`].
//!
//! The types in this module do not call the library, so they exist without the SDK too.
//! `Detector` (SDK builds only) runs the detector on a `Sensor`.
//!
//! # Sequence
//!
//! ```mermaid
//! flowchart LR
//!     new[Detector::new] --> sensor_cal[Sensor::calibrate]
//!     sensor_cal --> cal[Detector::calibrate]
//!     cal --> measure[Detector::measure]
//!     measure -->|calibration_needed| recalibrate[Sensor::calibrate]
//!     recalibrate --> update[Detector::update_calibration]
//!     update --> measure
//!     measure --> measure
//! ```

use alloc::vec::Vec;

use a121::Profile;
use heapless::Vec as BoundedVec;

use crate::Error;
use crate::detector_config::{check_finite, check_order, check_range};

#[cfg(a121_rss_sdk)]
mod detector;

#[cfg(a121_rss_sdk)]
pub use detector::Detector;

/// Largest number of distances in one [`DetectorResult`].
pub const MAX_DISTANCES: usize = 10;

/// Size of the dynamic part of a detector calibration, in bytes.
pub const DYNAMIC_CALIBRATION_SIZE: usize = 8;

/// Lowest signal quality in dB that the library accepts.
const MIN_SIGNAL_QUALITY_DB: f32 = -10.0;

/// Highest signal quality in dB that the library accepts.
const MAX_SIGNAL_QUALITY_DB: f32 = 35.0;

/// How the detector decides that a peak is a reflector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThresholdMethod {
    /// A fixed amplitude, see [`Config::fixed_amplitude_threshold`].
    FixedAmplitude,
    /// A fixed strength in dB, see [`Config::fixed_strength_threshold_db`].
    FixedStrength,
    /// A threshold that the detector calibration records from the empty scene.
    Recorded,
    /// A CFAR threshold from the data around each point.
    Cfar,
}

/// Order of the distances in a [`DetectorResult`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeakSorting {
    /// The closest reflector first.
    Closest,
    /// The strongest reflector first.
    Strongest,
}

/// Expected shape of the reflectors. It affects the strength and the sensor settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReflectorShape {
    /// Any shape.
    Generic,
    /// A flat surface, such as a wall or a liquid level.
    Planar,
}

/// Parameters of the distance detector.
///
/// A `None` field keeps the value that the library sets when it creates the config. Use
/// [`Config::default`] for all library values, then set the fields you need.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Config {
    /// Start of the range in meters. Must be less than `end_m` if both are set.
    pub start_m: Option<f32>,
    /// End of the range in meters.
    pub end_m: Option<f32>,
    /// Upper limit of the step length, in base points of about 2.5 mm. 0 sets no limit.
    pub max_step_length: Option<u16>,
    /// Highest profile that the detector uses.
    pub max_profile: Option<Profile>,
    /// Measures closer than about 10 cm by subtracting the direct leakage.
    ///
    /// The detector calibration then needs free space in front of the sensor.
    pub close_range_leakage_cancellation: Option<bool>,
    /// Signal quality in dB, from -10 to 35. A higher value gives more SNR and uses more
    /// power.
    pub signal_quality_db: Option<f32>,
    /// How the detector decides that a peak is a reflector.
    pub threshold_method: Option<ThresholdMethod>,
    /// Order of the distances in the result.
    pub peak_sorting: Option<PeakSorting>,
    /// Number of frames that the calibration records for [`ThresholdMethod::Recorded`].
    pub num_frames_recorded_threshold: Option<u16>,
    /// Threshold amplitude of [`ThresholdMethod::FixedAmplitude`].
    pub fixed_amplitude_threshold: Option<f32>,
    /// Threshold strength in dB of [`ThresholdMethod::FixedStrength`].
    pub fixed_strength_threshold_db: Option<f32>,
    /// Sensitivity from 0 to 1 of [`ThresholdMethod::Recorded`] and
    /// [`ThresholdMethod::Cfar`]. A higher value finds more reflectors and more false ones.
    pub threshold_sensitivity: Option<f32>,
    /// Expected shape of the reflectors.
    pub reflector_shape: Option<ReflectorShape>,
}

/// One setter call of the library config, made from a [`Config`] field.
#[cfg(any(a121_rss_sdk, test))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Setting {
    /// [`Config::start_m`].
    Start(f32),
    /// [`Config::end_m`].
    End(f32),
    /// [`Config::max_step_length`].
    MaxStepLength(u16),
    /// [`Config::close_range_leakage_cancellation`].
    CloseRangeLeakageCancellation(bool),
    /// [`Config::signal_quality_db`].
    SignalQuality(f32),
    /// [`Config::max_profile`].
    MaxProfile(Profile),
    /// [`Config::threshold_method`].
    ThresholdMethod(ThresholdMethod),
    /// [`Config::peak_sorting`].
    PeakSorting(PeakSorting),
    /// [`Config::num_frames_recorded_threshold`].
    NumFramesRecordedThreshold(u16),
    /// [`Config::fixed_amplitude_threshold`].
    FixedAmplitudeThreshold(f32),
    /// [`Config::fixed_strength_threshold_db`].
    FixedStrengthThreshold(f32),
    /// [`Config::threshold_sensitivity`].
    ThresholdSensitivity(f32),
    /// [`Config::reflector_shape`].
    ReflectorShape(ReflectorShape),
}

impl Config {
    /// Checks the parameters that the library documents a range for.
    ///
    /// The library checks the config again when the detector is created.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidParameter`] with the parameter name if a float is not
    /// finite, the range end is not after its start, the signal quality is outside -10 to
    /// 35 dB, or the threshold sensitivity is outside 0 to 1.
    pub fn validate(&self) -> Result<(), Error> {
        let floats = [
            ("start_m", self.start_m),
            ("end_m", self.end_m),
            ("signal_quality_db", self.signal_quality_db),
            ("fixed_amplitude_threshold", self.fixed_amplitude_threshold),
            (
                "fixed_strength_threshold_db",
                self.fixed_strength_threshold_db,
            ),
            ("threshold_sensitivity", self.threshold_sensitivity),
        ];
        check_finite(&floats)?;
        check_order(self.start_m, self.end_m)?;
        check_range(
            "signal_quality_db",
            self.signal_quality_db,
            MIN_SIGNAL_QUALITY_DB,
            MAX_SIGNAL_QUALITY_DB,
        )?;
        check_range(
            "threshold_sensitivity",
            self.threshold_sensitivity,
            0.0,
            1.0,
        )
    }

    #[cfg(any(a121_rss_sdk, test))]
    /// Validates the config and calls `set` once for each field that is `Some`.
    ///
    /// # Errors
    ///
    /// Returns the error of [`Config::validate`]. Then `set` is not called.
    pub(crate) fn apply(&self, mut set: impl FnMut(Setting)) -> Result<(), Error> {
        self.validate()?;

        let settings = [
            self.start_m.map(Setting::Start),
            self.end_m.map(Setting::End),
            self.max_step_length.map(Setting::MaxStepLength),
            self.close_range_leakage_cancellation
                .map(Setting::CloseRangeLeakageCancellation),
            self.signal_quality_db.map(Setting::SignalQuality),
            self.max_profile.map(Setting::MaxProfile),
            self.threshold_method.map(Setting::ThresholdMethod),
            self.peak_sorting.map(Setting::PeakSorting),
            self.num_frames_recorded_threshold
                .map(Setting::NumFramesRecordedThreshold),
            self.fixed_amplitude_threshold
                .map(Setting::FixedAmplitudeThreshold),
            self.fixed_strength_threshold_db
                .map(Setting::FixedStrengthThreshold),
            self.threshold_sensitivity
                .map(Setting::ThresholdSensitivity),
            self.reflector_shape.map(Setting::ReflectorShape),
        ];
        settings.into_iter().flatten().for_each(&mut set);

        Ok(())
    }
}

/// The dynamic part of a detector calibration, equal to `acc_detector_cal_result_dynamic_t`.
///
/// `Detector::update_calibration` renews it after a sensor
/// calibration. The content is opaque.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[repr(C)]
pub struct DynamicCalibration {
    /// The opaque data words, in the layout of `acc_detector_cal_result_dynamic_t`.
    pub(crate) data: [u32; DYNAMIC_CALIBRATION_SIZE / 4],
}

impl DynamicCalibration {
    /// Returns the result as bytes, in little-endian word order.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; DYNAMIC_CALIBRATION_SIZE] {
        let mut bytes = [0; DYNAMIC_CALIBRATION_SIZE];
        for (chunk, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(self.data) {
            *chunk = word.to_le_bytes();
        }

        bytes
    }

    /// Loads a result from bytes that [`DynamicCalibration::to_bytes`] returned.
    #[must_use]
    pub fn from_bytes(bytes: &[u8; DYNAMIC_CALIBRATION_SIZE]) -> Self {
        let mut data = [0; DYNAMIC_CALIBRATION_SIZE / 4];
        for (word, chunk) in data.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*chunk);
        }

        Self { data }
    }
}

/// The result of a detector calibration: a static part and a [`DynamicCalibration`].
///
/// The static part has the size that the detector reports for its config. Store both
/// parts with [`DetectorCalibration::static_bytes`] and
/// [`DynamicCalibration::to_bytes`], and load them with
/// [`DetectorCalibration::from_bytes`], to skip the detector calibration after a restart.
/// The sensor [`Calibration`](crate::Calibration) must be stored too.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DetectorCalibration {
    /// The static part, in 8-byte words so that the library gets aligned memory.
    words: Vec<u64>,
    /// Length of the static part in bytes. At most `8 * words.len()`.
    len: usize,
    /// The dynamic part.
    pub dynamic: DynamicCalibration,
}

impl DetectorCalibration {
    /// Returns an empty result with a static part of `len` zero bytes.
    #[must_use]
    pub(crate) fn zeroed(len: usize) -> Self {
        Self {
            words: alloc::vec![0; len.div_ceil(8)],
            len,
            dynamic: DynamicCalibration::default(),
        }
    }

    /// Loads a result from the stored static bytes and the dynamic part.
    ///
    /// The detector checks the length of the static part before use.
    #[must_use]
    pub fn from_bytes(static_bytes: &[u8], dynamic: DynamicCalibration) -> Self {
        let mut calibration = Self::zeroed(static_bytes.len());
        for (word, chunk) in calibration.words.iter_mut().zip(static_bytes.chunks(8)) {
            let mut bytes = [0; 8];
            for (byte, &value) in bytes.iter_mut().zip(chunk) {
                *byte = value;
            }
            *word = u64::from_le_bytes(bytes);
        }
        calibration.dynamic = dynamic;

        calibration
    }

    /// Returns the static part as bytes, in little-endian word order.
    #[must_use]
    pub fn static_bytes(&self) -> Vec<u8> {
        let mut bytes: Vec<u8> = self
            .words
            .iter()
            .flat_map(|word| word.to_le_bytes())
            .collect();
        bytes.truncate(self.len);

        bytes
    }

    /// Returns the length of the static part in bytes.
    #[must_use]
    pub fn static_len(&self) -> usize {
        self.len
    }

    /// Returns the static part as words for the library, and its length in bytes.
    #[cfg(a121_rss_sdk)]
    pub(crate) fn static_words_mut(&mut self) -> (&mut [u64], usize) {
        (&mut self.words, self.len)
    }
}

/// One detected reflector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reflector {
    /// Distance from the sensor in meters.
    pub distance_m: f32,
    /// Strength of the reflection in dB.
    pub strength_db: f32,
}

/// The result of one `Detector::measure` call.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectorResult {
    /// The detected reflectors, in the order of [`Config::peak_sorting`]. Empty if the
    /// detector found nothing.
    pub reflectors: BoundedVec<Reflector, MAX_DISTANCES>,
    /// An object is close to the start of the range, but outside it.
    pub near_start_edge: bool,
    /// The temperature changed too much since the calibration. Calibrate the sensor, then
    /// call `Detector::update_calibration`.
    pub calibration_needed: bool,
    /// Sensor temperature in degrees Celsius. Use it only for relative changes.
    pub temperature: i16,
}

/// Returns the first `count` reflectors of the library result arrays.
///
/// A count larger than the arrays is clamped to their length.
#[cfg_attr(
    not(any(a121_rss_sdk, test)),
    expect(dead_code, reason = "only the SDK build reads detector results")
)]
pub(crate) fn reflectors(
    distances: &[f32],
    strengths: &[f32],
    count: u8,
) -> BoundedVec<Reflector, MAX_DISTANCES> {
    distances
        .iter()
        .zip(strengths)
        .take(usize::from(count))
        .take(MAX_DISTANCES)
        .map(|(&distance_m, &strength_db)| Reflector {
            distance_m,
            strength_db,
        })
        .collect()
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
    fn writes_all_fields_in_order() {
        let config = Config {
            start_m: Some(0.3),
            end_m: Some(2.5),
            max_step_length: Some(2),
            max_profile: Some(Profile::Profile3),
            close_range_leakage_cancellation: Some(false),
            signal_quality_db: Some(20.0),
            threshold_method: Some(ThresholdMethod::Cfar),
            peak_sorting: Some(PeakSorting::Strongest),
            num_frames_recorded_threshold: Some(50),
            fixed_amplitude_threshold: Some(100.0),
            fixed_strength_threshold_db: Some(0.0),
            threshold_sensitivity: Some(0.5),
            reflector_shape: Some(ReflectorShape::Planar),
        };

        assert_eq!(
            settings(&config),
            Ok(std::vec![
                Setting::Start(0.3),
                Setting::End(2.5),
                Setting::MaxStepLength(2),
                Setting::CloseRangeLeakageCancellation(false),
                Setting::SignalQuality(20.0),
                Setting::MaxProfile(Profile::Profile3),
                Setting::ThresholdMethod(ThresholdMethod::Cfar),
                Setting::PeakSorting(PeakSorting::Strongest),
                Setting::NumFramesRecordedThreshold(50),
                Setting::FixedAmplitudeThreshold(100.0),
                Setting::FixedStrengthThreshold(0.0),
                Setting::ThresholdSensitivity(0.5),
                Setting::ReflectorShape(ReflectorShape::Planar),
            ])
        );
    }

    #[test]
    fn rejects_invalid_parameters() {
        let cases = [
            (
                Config {
                    start_m: Some(2.0),
                    end_m: Some(1.0),
                    ..Config::default()
                },
                "end_m",
            ),
            (
                Config {
                    signal_quality_db: Some(36.0),
                    ..Config::default()
                },
                "signal_quality_db",
            ),
            (
                Config {
                    threshold_sensitivity: Some(-0.1),
                    ..Config::default()
                },
                "threshold_sensitivity",
            ),
            (
                Config {
                    start_m: Some(f32::NAN),
                    ..Config::default()
                },
                "start_m",
            ),
        ];

        for (config, name) in cases {
            assert_eq!(settings(&config), Err(Error::InvalidParameter(name)));
        }
    }

    #[test]
    fn calibration_round_trip() {
        let static_bytes: Vec<u8> = (0..13).collect();
        let dynamic = DynamicCalibration::from_bytes(&[1, 2, 3, 4, 5, 6, 7, 8]);

        let calibration = DetectorCalibration::from_bytes(&static_bytes, dynamic);

        assert_eq!(calibration.static_len(), 13);
        assert_eq!(calibration.static_bytes(), static_bytes);
        assert_eq!(
            calibration.dynamic.data[1],
            u32::from_le_bytes([5, 6, 7, 8])
        );
        assert_eq!(calibration.dynamic.to_bytes(), [1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn reflectors_take_the_valid_count() {
        let distances = [1.0, 2.0, 3.0];
        let strengths = [-10.0, -20.0, -30.0];

        let found = reflectors(&distances, &strengths, 2);
        assert_eq!(found.len(), 2);
        assert_eq!(
            found[1],
            Reflector {
                distance_m: 2.0,
                strength_db: -20.0
            }
        );

        assert_eq!(reflectors(&distances, &strengths, 200).len(), 3);
    }
}
