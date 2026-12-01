//! Distance processor: peaks of the filtered mean sweep of one or more subsweeps.
//!
//! Port of `acconeer.exptool.a121.algo.distance._processors` (Clear BSD, Copyright
//! Acconeer AB).
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Range[range subsweeps]
//!     Range --> Leakage[subtract direct leakage, close range only]
//!     Leakage --> Mean[mean sweep]
//!     Mean --> Filter[filtfilt distance filter]
//!     Filter --> Envelope[abs, crop filter margins]
//!     Envelope --> Threshold
//!     Threshold --> Peaks[find and interpolate peaks]
//!     Peaks --> Strengths
//! ```

mod calibration;
mod threshold;

use core::ops::Range;

use a121::{Frame, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use self::calibration::RecordedThresholdAccumulator;
use self::threshold::Threshold;
use super::DistanceError;
use crate::algo::strength::{StrengthParams, amplitude_to_strength};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, DistanceFilter, ReflectorShape, count_to_f64,
    distance_filter_edge_margin, distance_offset_m, envelope_fwhm_m, find_peaks, interpolate_peaks,
    trunc_to_i64,
};
use crate::prelude::*;

pub(crate) use self::threshold::cfar_margin;

/// Default amplitude of [`ThresholdMethod::FixedAmplitude`].
pub const DEFAULT_FIXED_AMPLITUDE_THRESHOLD: f64 = 100.0;

/// Default strength in dB of [`ThresholdMethod::FixedStrength`].
pub const DEFAULT_FIXED_STRENGTH_THRESHOLD: f64 = 0.0;

/// Default threshold sensitivity.
pub const DEFAULT_THRESHOLD_SENSITIVITY: f64 = 0.5;

/// Start point below which the narrow distance filter is used (about 0.1 m).
pub(crate) const NARROW_FILTER_BREAKPOINT: i32 = 40;

/// Standard deviation of the direct leakage phase over sensor restarts, in radians.
const PHASE_JITTER_RESTART_STD: f64 = 0.05;

/// Index of the loopback subsweep of a close range processor.
const CLOSE_RANGE_LOOPBACK_INDEX: usize = 0;

/// Index of the distance subsweep of a close range processor.
const CLOSE_RANGE_DISTANCE_INDEX: usize = 1;

/// How the processor makes its threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ThresholdMethod {
    /// Constant false alarm rate: the mean of the envelope at both sides of each point.
    #[default]
    Cfar,
    /// A fixed amplitude.
    FixedAmplitude,
    /// The amplitude of a reflector with a fixed strength.
    FixedStrength,
    /// A threshold recorded without targets in front of the sensor.
    Recorded,
}

/// Which part of the range the processor measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum MeasurementType {
    /// In the direct leakage. Subsweep 0 is a loopback, subsweep 1 measures distance.
    CloseRange,
    /// Outside the direct leakage. All subsweeps measure distance.
    #[default]
    FarRange,
}

/// What the processor does with a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ProcessorMode {
    /// Estimates distances.
    #[default]
    DistanceEstimation,
    /// Records the direct leakage for close range measurements.
    LeakageCalibration,
    /// Records the mean sweep and its deviation for the recorded threshold.
    RecordedThresholdCalibration,
}

/// Configuration of a [`Processor`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// What the processor does with a frame.
    pub processor_mode: ProcessorMode,
    /// How the threshold is made.
    pub threshold_method: ThresholdMethod,
    /// Which part of the range the processor measures.
    pub measurement_type: MeasurementType,
    /// Reflector shape for the strength.
    pub reflector_shape: ReflectorShape,
    /// Sensitivity from 0 (8 standard deviations) to 1 (1 standard deviation), see
    /// [`sensitivity_to_std_devs`].
    pub threshold_sensitivity: f64,
    /// Amplitude of [`ThresholdMethod::FixedAmplitude`].
    pub fixed_threshold_value: f64,
    /// Strength in dB of [`ThresholdMethod::FixedStrength`].
    pub fixed_strength_threshold_value: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            processor_mode: ProcessorMode::DistanceEstimation,
            threshold_method: ThresholdMethod::Cfar,
            measurement_type: MeasurementType::FarRange,
            reflector_shape: ReflectorShape::Generic,
            threshold_sensitivity: DEFAULT_THRESHOLD_SENSITIVITY,
            fixed_threshold_value: DEFAULT_FIXED_AMPLITUDE_THRESHOLD,
            fixed_strength_threshold_value: DEFAULT_FIXED_STRENGTH_THRESHOLD,
        }
    }
}

/// Calibration values of one processor.
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorContext {
    /// Direct leakage frame of the close range subsweep, sweep-major.
    pub direct_leakage: Option<Vec<Complex64>>,
    /// Loopback phase per sweep at the leakage calibration, in radians.
    pub phase_jitter_comp_ref: Option<Vec<f64>>,
    /// Recorded mean envelope, without the filter margins.
    pub recorded_threshold_mean_sweep: Option<Vec<f64>>,
    /// Recorded relative deviation per range subsweep.
    pub recorded_threshold_noise_std: Option<Vec<f64>>,
    /// Noise deviation with the transmitter off, per range subsweep.
    pub bg_noise_std: Option<Vec<f64>>,
    /// Sensor temperature at the recorded threshold calibration, in degrees Celsius.
    pub reference_temperature: Option<i16>,
    /// Loopback peak location of the offset calibration, in meters.
    pub loopback_peak_location_m: Option<f64>,
}

/// Distances of one processor and the values behind them.
#[derive(Debug, Clone, PartialEq)]
pub struct ProcessorResult {
    /// Peak distances in meters, in sweep order, with the offset removed.
    pub estimated_distances: Vec<f64>,
    /// Peak strengths in dB, one per distance.
    pub estimated_strengths: Vec<f64>,
    /// An object is close to the start of the range, but not far enough in for a peak.
    pub near_edge_status: bool,
    /// Envelope of the filtered mean sweep. With CFAR, without the CFAR margins.
    pub abs_sweep: Vec<f64>,
    /// Threshold for each point of `abs_sweep`.
    pub used_threshold: Vec<f64>,
    /// Distance of each point of `abs_sweep`, in meters.
    pub distances_m: Vec<f64>,
}

/// Output of [`Processor::process`], by [`ProcessorMode`].
#[derive(Debug, Clone, PartialEq)]
pub enum ProcessorOutput {
    /// Output of [`ProcessorMode::DistanceEstimation`].
    Distances(ProcessorResult),
    /// Output of [`ProcessorMode::LeakageCalibration`].
    Leakage {
        /// The close range frame, sweep-major.
        direct_leakage: Vec<Complex64>,
        /// Loopback phase per sweep, in radians.
        phase_jitter_comp_reference: Vec<f64>,
    },
    /// Output of [`ProcessorMode::RecordedThresholdCalibration`].
    RecordedThreshold {
        /// Mean envelope of all frames so far.
        mean_sweep: Vec<f64>,
        /// Relative deviation per range subsweep. `None` after the first frame.
        noise_std: Option<Vec<f64>>,
    },
}

/// Fixed geometry of the processed sweep.
#[derive(Debug, Clone)]
struct Geometry {
    /// Point ranges of the range subsweeps in a sweep of the frame.
    range_points: Vec<Range<usize>>,
    /// Point of the loopback in a sweep of the frame, for close range.
    loopback_point: Option<usize>,
    /// Number of points in a sweep of the frame.
    sweep_len: usize,
    /// The range subsweeps.
    subsweeps: Vec<SubsweepConfig>,
    /// Profile of all range subsweeps.
    profile: Profile,
    /// Step length of all range subsweeps, in base points.
    step_length: u16,
    /// Start point of the first range subsweep.
    start_point: i32,
    /// Points that the distance filter needs at each end.
    filter_margin: usize,
    /// Start point after the filter margin.
    start_point_cropped: i32,
    /// Number of points after the filter margins.
    num_points_cropped: usize,
    /// Subsweep borders in the uncropped sweep: `[margin, end 1, .., end n - margin]`.
    subsweep_breakpoints: Vec<usize>,
    /// Distance of each cropped point, in meters.
    distances_m: Vec<f64>,
    /// Exact distance between two base points, in meters.
    base_step_length_m: f64,
}

/// The distance processor of a group of subsweeps.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Processor configuration.
    config: ProcessorConfig,
    /// Calibration values.
    context: ProcessorContext,
    /// Geometry of the processed sweep.
    geometry: Geometry,
    /// The distance filter.
    filter: DistanceFilter,
    /// Standard deviations in the CFAR and recorded thresholds.
    num_stds: f64,
    /// State of the configured mode.
    state: ModeState,
    /// Distance offset from the loopback calibration, in meters.
    offset_m: f64,
}

/// State of the configured [`ProcessorMode`].
#[derive(Debug, Clone)]
enum ModeState {
    /// Distance estimation with its threshold.
    Estimation(Threshold),
    /// Leakage calibration. It has no state.
    Leakage,
    /// Recorded threshold calibration with its sums.
    Recording(RecordedThresholdAccumulator),
}

/// Converts a sensitivity to standard deviations: 0 gives 8, 1 gives 1.
///
/// # Errors
///
/// Returns [`DistanceError::Sensitivity`] if `sensitivity` is not in `0..=1`.
pub fn sensitivity_to_std_devs(sensitivity: f64) -> Result<f64, DistanceError> {
    if !(0.0..=1.0).contains(&sensitivity) {
        return Err(DistanceError::Sensitivity);
    }

    Ok(8.0 - 7.0 * sensitivity)
}

impl Processor {
    /// Creates a processor for the subsweeps `subsweep_indexes` of `sensor_config`.
    ///
    /// A close range processor needs the subsweep indexes `[0, 1]`. `base_step_length_m`
    /// comes from the metadata of the session.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::Sensitivity`], [`DistanceError::Subsweeps`] for invalid
    /// subsweeps, [`DistanceError::Filter`] and [`DistanceError::TooFewPoints`] if the
    /// subsweeps do not fit the distance filter, and [`DistanceError::MissingContext`] if
    /// the context lacks a value that the mode and threshold method need.
    pub fn new(
        sensor_config: &SensorConfig,
        base_step_length_m: f64,
        config: ProcessorConfig,
        subsweep_indexes: &[usize],
        context: ProcessorContext,
    ) -> Result<Self, DistanceError> {
        let num_stds = sensitivity_to_std_devs(config.threshold_sensitivity)?;
        check_close_range_context(&config, &context)?;

        let geometry = Geometry::new(sensor_config, &config, subsweep_indexes, base_step_length_m)?;
        let filter = DistanceFilter::new(
            geometry.profile,
            geometry.step_length,
            geometry.start_point < NARROW_FILTER_BREAKPOINT,
        )
        .ok_or(DistanceError::Filter)?;

        let state = init_mode(&config, &context, &geometry, num_stds)?;

        Ok(Self {
            offset_m: distance_offset_m(
                context.loopback_peak_location_m,
                geometry.profile,
                context.reference_temperature.map(f64::from),
            ),
            config,
            context,
            geometry,
            filter,
            num_stds,
            state,
        })
    }

    /// Returns the profile of the range subsweeps.
    #[must_use]
    pub fn profile(&self) -> Profile {
        self.geometry.profile
    }

    /// Processes one frame of the group. `temperature` is the sensor temperature of the
    /// frame in degrees Celsius.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::FrameLayout`] if the frame does not match the sensor
    /// config, and [`DistanceError::MissingContext`] if the direct leakage does not match
    /// the frame.
    pub fn process(
        &mut self,
        frame: &Frame<'_>,
        temperature: i16,
    ) -> Result<ProcessorOutput, DistanceError> {
        if frame.sweep_len() != self.geometry.sweep_len {
            return Err(DistanceError::FrameLayout);
        }

        let mut range_frame = self.geometry.range_frame(frame);
        let lb_angle = self.loopback_angles(frame);

        if let Some(angles) = &lb_angle
            && self.config.processor_mode != ProcessorMode::LeakageCalibration
        {
            self.subtract_leakage(&mut range_frame, angles)?;
        }

        let abs_sweep = self.envelope(&range_frame, frame.num_sweeps())?;

        if let ModeState::Recording(recorder) = &mut self.state {
            let (mean_sweep, noise_std) = recorder.update(&abs_sweep, &self.geometry);
            return Ok(ProcessorOutput::RecordedThreshold {
                mean_sweep,
                noise_std,
            });
        }

        if let ModeState::Estimation(threshold) = &self.state {
            let used = threshold.update(&abs_sweep, temperature, &self.geometry);
            return Ok(ProcessorOutput::Distances(
                self.estimate_distances(abs_sweep, used),
            ));
        }

        Ok(ProcessorOutput::Leakage {
            direct_leakage: range_frame,
            phase_jitter_comp_reference: lb_angle.unwrap_or_default(),
        })
    }

    /// Returns the loopback phase per sweep for close range, or `None` for far range.
    ///
    /// The recorded threshold calibration adds the phase jitter of sensor restarts.
    fn loopback_angles(&self, frame: &Frame<'_>) -> Option<Vec<f64>> {
        let point = self.geometry.loopback_point?;
        let jitter = if self.config.processor_mode == ProcessorMode::RecordedThresholdCalibration {
            PHASE_JITTER_RESTART_STD * self.num_stds
        } else {
            0.0
        };

        Some(
            frame
                .sweeps()
                .map(|sweep| {
                    let iq = sweep[point];
                    f64::from(iq.im).atan2(f64::from(iq.re)) + jitter
                })
                .collect(),
        )
    }

    /// Subtracts the direct leakage, rotated by the phase drift of the loopback.
    fn subtract_leakage(
        &self,
        range_frame: &mut [Complex64],
        lb_angle: &[f64],
    ) -> Result<(), DistanceError> {
        let (Some(leakage), Some(reference)) = (
            self.context.direct_leakage.as_deref(),
            self.context.phase_jitter_comp_ref.as_deref(),
        ) else {
            return Err(DistanceError::MissingContext);
        };

        let points = range_frame.len() / lb_angle.len().max(1);

        if leakage.len() != range_frame.len() || reference.len() != lb_angle.len() {
            return Err(DistanceError::MissingContext);
        }

        for ((values, leak), (&r, &a)) in range_frame
            .chunks_mut(points.max(1))
            .zip(leakage.chunks(points.max(1)))
            .zip(reference.iter().zip(lb_angle))
        {
            let rotation = Complex64::from_polar(1.0, -(r - a));

            for (value, &l) in values.iter_mut().zip(leak) {
                *value -= l * rotation;
            }
        }

        Ok(())
    }

    /// Returns the envelope of the filtered mean sweep, without the filter margins.
    fn envelope(
        &self,
        range_frame: &[Complex64],
        num_sweeps: usize,
    ) -> Result<Vec<f64>, DistanceError> {
        let points = range_frame.len() / num_sweeps.max(1);
        let mut mean = vec![Complex64::default(); points];

        for sweep in range_frame.chunks(points.max(1)) {
            for (m, &v) in mean.iter_mut().zip(sweep) {
                *m += v;
            }
        }

        let count = count_to_f64(num_sweeps.max(1));
        for m in &mut mean {
            *m /= count;
        }

        let filtered = self
            .filter
            .filtfilt(&mean)
            .ok_or(DistanceError::TooFewPoints)?;
        let margin = self.geometry.filter_margin;

        Ok(filtered[margin..filtered.len() - margin]
            .iter()
            .map(|v| v.norm())
            .collect())
    }

    /// Finds, interpolates and converts the peaks of one envelope above the threshold `used`.
    fn estimate_distances(&self, abs_sweep: Vec<f64>, used: Vec<f64>) -> ProcessorResult {
        let geometry = &self.geometry;
        let peaks = find_peaks(&abs_sweep, &used);
        let (distances, amplitudes) = interpolate_peaks(
            &abs_sweep,
            &peaks,
            geometry.start_point_cropped,
            geometry.step_length,
            geometry.base_step_length_m,
        );

        // The strengths use the distances before the offset: the offset can move a peak into
        // the next subsweep, which has other parameters.
        let strengths = self.strengths(&amplitudes, &distances);
        let (abs_sweep, used, distances_m) = self.crop(abs_sweep, used);

        ProcessorResult {
            estimated_distances: distances.iter().map(|d| d - self.offset_m).collect(),
            estimated_strengths: strengths,
            near_edge_status: detect_close_object(&abs_sweep, &used),
            abs_sweep,
            used_threshold: used,
            distances_m,
        }
    }

    /// Returns the strength of each peak, with the parameters of the subsweep of the peak.
    fn strengths(&self, amplitudes: &[f64], distances: &[f64]) -> Vec<f64> {
        let bg = self.context.bg_noise_std.as_deref().unwrap_or_default();
        let subsweeps = &self.geometry.subsweeps;

        amplitudes
            .iter()
            .zip(distances)
            .map(|(&amplitude, &distance)| {
                let index = subsweep_of_distance(subsweeps, distance);
                let subsweep = &subsweeps[index];
                let params = StrengthParams {
                    profile: subsweep.profile,
                    step_length: subsweep.step_length,
                    hwaas: subsweep.hwaas,
                    bg_noise_std: bg.get(index).copied().unwrap_or(f64::NAN),
                };
                amplitude_to_strength(&params, amplitude, distance, self.config.reflector_shape)
            })
            .collect()
    }

    /// Removes the CFAR margins from the envelope, the threshold and the distances.
    ///
    /// The CFAR threshold is NaN in its margins. Other thresholds keep all points.
    fn crop(&self, abs_sweep: Vec<f64>, used: Vec<f64>) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let distances_m = self.geometry.distances_m.clone();
        let ModeState::Estimation(Threshold::Cfar(cfar)) = &self.state else {
            return (abs_sweep, used, distances_m);
        };

        let margin = cfar.margin;
        let cut = |v: Vec<f64>| {
            v.get(margin..v.len().saturating_sub(margin))
                .unwrap_or_default()
                .to_vec()
        };

        (cut(abs_sweep), cut(used), cut(distances_m))
    }
}

/// Prepares the state of the configured mode.
fn init_mode(
    config: &ProcessorConfig,
    context: &ProcessorContext,
    geometry: &Geometry,
    num_stds: f64,
) -> Result<ModeState, DistanceError> {
    Ok(match config.processor_mode {
        ProcessorMode::DistanceEstimation => {
            ModeState::Estimation(Threshold::new(config, context, geometry, num_stds)?)
        }
        ProcessorMode::LeakageCalibration => ModeState::Leakage,
        ProcessorMode::RecordedThresholdCalibration => {
            let bg_noise_std = bg_noise_std(context, geometry)?.to_vec();
            ModeState::Recording(RecordedThresholdAccumulator::new(
                geometry.num_points_cropped,
                bg_noise_std,
            ))
        }
    })
}

/// Returns the noise deviation per range subsweep from the context.
///
/// # Errors
///
/// Returns [`DistanceError::MissingContext`] if it is missing or has another length.
fn bg_noise_std<'a>(
    context: &'a ProcessorContext,
    geometry: &Geometry,
) -> Result<&'a [f64], DistanceError> {
    context
        .bg_noise_std
        .as_deref()
        .filter(|bg| bg.len() == geometry.subsweeps.len())
        .ok_or(DistanceError::MissingContext)
}

/// Returns the index of the subsweep that holds `distance_m`, by subsweep start points.
///
/// A distance before the first subsweep gives the last subsweep, like the negative index
/// of the Python tool.
pub(crate) fn subsweep_of_distance(subsweeps: &[SubsweepConfig], distance_m: f64) -> usize {
    let starts = subsweeps
        .iter()
        .filter(|s| f64::from(s.start_point) * APPROX_BASE_STEP_LENGTH_M < distance_m)
        .count();

    starts
        .checked_sub(1)
        .unwrap_or(subsweeps.len().saturating_sub(1))
}

/// Checks that a close range processor has its leakage context, except when it records it.
fn check_close_range_context(
    config: &ProcessorConfig,
    context: &ProcessorContext,
) -> Result<(), DistanceError> {
    let needs_leakage = config.measurement_type == MeasurementType::CloseRange
        && config.processor_mode != ProcessorMode::LeakageCalibration;

    if needs_leakage
        && (context.direct_leakage.is_none() || context.phase_jitter_comp_ref.is_none())
    {
        return Err(DistanceError::MissingContext);
    }

    Ok(())
}

/// Returns `true` if an object is close to the start, but not far enough in for a peak.
///
/// The envelope then falls over its first 6 points and starts above the threshold.
fn detect_close_object(abs_sweep: &[f64], threshold: &[f64]) -> bool {
    let (Some(head), Some(next), Some(&first), Some(&limit)) = (
        abs_sweep.get(0..3),
        abs_sweep.get(3..6),
        abs_sweep.first(),
        threshold.first(),
    ) else {
        return false;
    };

    head.iter().sum::<f64>() >= next.iter().sum::<f64>() && first >= limit
}

impl Geometry {
    /// Collects and checks the range subsweeps of a processor.
    fn new(
        sensor_config: &SensorConfig,
        config: &ProcessorConfig,
        subsweep_indexes: &[usize],
        base_step_length_m: f64,
    ) -> Result<Self, DistanceError> {
        let close_range = config.measurement_type == MeasurementType::CloseRange;
        let range_indexes: &[usize] = if close_range {
            check_close_range_layout(sensor_config, subsweep_indexes)?;
            &[CLOSE_RANGE_DISTANCE_INDEX]
        } else {
            subsweep_indexes
        };

        let offsets = subsweep_offsets(sensor_config);
        let subsweeps: Vec<SubsweepConfig> = range_indexes
            .iter()
            .map(|&i| sensor_config.subsweeps.get(i).copied())
            .collect::<Option<_>>()
            .ok_or(DistanceError::Subsweeps)?;
        let range_points = range_indexes.iter().map(|&i| offsets[i].clone()).collect();
        let (profile, step_length) = check_range_subsweeps(&subsweeps)?;

        let num_points: usize = subsweeps.iter().map(|s| usize::from(s.num_points)).sum();
        let filter_margin = distance_filter_edge_margin(profile, step_length);
        let num_points_cropped = num_points
            .checked_sub(2 * filter_margin)
            .filter(|&n| n > 0)
            .ok_or(DistanceError::TooFewPoints)?;
        let start_point = subsweeps[0].start_point;
        let margin_points =
            i32::try_from(filter_margin).map_err(|_| DistanceError::TooFewPoints)?;
        let start_point_cropped = start_point + margin_points * i32::from(step_length);

        Ok(Self {
            range_points,
            loopback_point: close_range.then(|| offsets[CLOSE_RANGE_LOOPBACK_INDEX].start),
            sweep_len: offsets.last().map_or(0, |r| r.end),
            subsweep_breakpoints: subsweep_breakpoints(&subsweeps, filter_margin),
            distances_m: (0..num_points_cropped)
                .map(|i| {
                    let point =
                        f64::from(start_point_cropped) + count_to_f64(i) * f64::from(step_length);
                    point * base_step_length_m
                })
                .collect(),
            subsweeps,
            profile,
            step_length,
            start_point,
            filter_margin,
            start_point_cropped,
            num_points_cropped,
            base_step_length_m,
        })
    }

    /// Returns the points of the range subsweeps, sweep-major.
    fn range_frame(&self, frame: &Frame<'_>) -> Vec<Complex64> {
        frame
            .sweeps()
            .flat_map(|sweep| {
                self.range_points
                    .iter()
                    .flat_map(move |range| &sweep[range.clone()])
                    .map(|iq| Complex64::new(f64::from(iq.re), f64::from(iq.im)))
            })
            .collect()
    }
}

/// Returns the point range of each subsweep in a sweep.
fn subsweep_offsets(sensor_config: &SensorConfig) -> Vec<Range<usize>> {
    let mut start = 0;

    sensor_config
        .subsweeps
        .iter()
        .map(|s| {
            let range = start..start + usize::from(s.num_points);
            start = range.end;
            range
        })
        .collect()
}

/// Checks the close range layout: subsweeps `[0, 1]`, with the loopback in subsweep 0.
fn check_close_range_layout(
    sensor_config: &SensorConfig,
    subsweep_indexes: &[usize],
) -> Result<(), DistanceError> {
    let ([loopback, distance], [0, 1]) = (sensor_config.subsweeps.as_slice(), subsweep_indexes)
    else {
        return Err(DistanceError::Subsweeps);
    };

    if !loopback.enable_loopback || distance.enable_loopback {
        return Err(DistanceError::Subsweeps);
    }

    Ok(())
}

/// Checks that the range subsweeps share profile and step length, follow each other
/// without gaps and use phase enhancement. Returns the profile and the step length.
fn check_range_subsweeps(subsweeps: &[SubsweepConfig]) -> Result<(Profile, u16), DistanceError> {
    let first = subsweeps.first().ok_or(DistanceError::Subsweeps)?;
    let step = i64::from(first.step_length);

    for pair in subsweeps.windows(2) {
        let expected = i64::from(pair[0].start_point) + i64::from(pair[0].num_points) * step;

        if i64::from(pair[1].start_point) != expected {
            return Err(DistanceError::Subsweeps);
        }
    }

    let uniform = subsweeps.iter().all(|s| {
        s.profile == first.profile && s.step_length == first.step_length && s.phase_enhancement
    });

    if !uniform {
        return Err(DistanceError::Subsweeps);
    }

    Ok((first.profile, first.step_length))
}

/// Returns the subsweep borders of the uncropped sweep: the cumulative point counts, with
/// the filter margin in front and subtracted from the last.
fn subsweep_breakpoints(subsweeps: &[SubsweepConfig], filter_margin: usize) -> Vec<usize> {
    let mut breakpoints = vec![filter_margin];
    let mut sum = 0;

    for s in subsweeps {
        sum += usize::from(s.num_points);
        breakpoints.push(sum);
    }

    if let Some(last) = breakpoints.last_mut() {
        *last = last.saturating_sub(filter_margin);
    }

    breakpoints
}

/// Returns the CFAR window length in points: a quarter of the envelope width, at least 1.
fn cfar_window_length(profile: Profile, step_length: u16) -> usize {
    let window_m = envelope_fwhm_m(profile) * 0.25;
    let step_m = f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M;

    usize::try_from(trunc_to_i64(window_m / step_m))
        .unwrap_or(0)
        .max(1)
}

/// Returns the CFAR guard half length in points: twice the envelope width.
fn cfar_guard_half_length(profile: Profile, step_length: u16) -> usize {
    let guard_m = envelope_fwhm_m(profile) * 4.0;
    let step_m = f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M;

    usize::try_from(trunc_to_i64(guard_m / 2.0 / step_m)).unwrap_or(0)
}
