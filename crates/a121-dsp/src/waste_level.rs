//! Waste level: fill level of a bin from the phase stability over the sweeps.
//!
//! Port of `acconeer.exptool.a121.algo.waste_level` (Clear BSD, Copyright Acconeer AB).
//!
//! The waste surface reflects with a stable phase; the empty space above it has only
//! noise. The processor centers the phase of each point on the phase of its sweep sum,
//! and takes the standard deviation over the sweeps. The first point that starts a run of
//! stable points is the distance to the waste. A median over the last frames stabilizes
//! it, and the level is the bin end minus that distance.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Phase[phase relative to sweep sum]
//!     Phase --> Std[phase std over sweeps]
//!     Std --> Run[first run of stable points]
//!     Run --> Median[median over frames]
//!     Median --> Level[level in m and %]
//! ```

use alloc::collections::VecDeque;
use core::fmt;

use a121::{Frame, Iq, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, count_to_f64, distances_m, set_subsweeps, trunc_to_i64,
};
use crate::prelude::*;

/// Smallest start point. Profile 1 has direct leakage closer to the sensor.
const MIN_START_POINT: i32 = 32;

/// Smallest number of sweeps per frame.
const MIN_SWEEPS_PER_FRAME: u16 = 4;

/// Returns the sensor config of the Acconeer waste level application.
///
/// Two subsweeps: profile 1 from 0.1 m, then profile 3 from 0.375 m to about 1.04 m. 32
/// sweeps per frame at 5 Hz.
#[must_use]
pub fn sensor_config() -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: 32,
        frame_rate: Some(5.0),
        ..SensorConfig::default()
    };

    set_subsweeps(
        &mut config,
        &[
            SubsweepConfig {
                start_point: 40,
                step_length: 8,
                num_points: 14,
                profile: Profile::Profile1,
                hwaas: 4,
                ..SubsweepConfig::default()
            },
            SubsweepConfig {
                start_point: 150,
                step_length: 12,
                num_points: 23,
                profile: Profile::Profile3,
                hwaas: 8,
                ..SubsweepConfig::default()
            },
        ],
    );

    config
}

/// Configuration of the waste level processor.
///
/// The defaults are the defaults of the Acconeer processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Distance from the sensor to the top of the bin (full), in meters.
    pub bin_start_m: f64,
    /// Distance from the sensor to the bottom of the bin (empty), in meters.
    pub bin_end_m: f64,
    /// Phase standard deviation, in radians, below which a point is stable.
    pub threshold: f64,
    /// Number of stable points in a row that mark the waste surface. Must be 1 or more.
    pub distance_sequence_n: usize,
    /// Number of frames in the median filter of the distance. Must be 1 or more.
    pub median_filter_length: usize,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            bin_start_m: 0.15,
            bin_end_m: 1.0,
            threshold: 0.3,
            distance_sequence_n: 4,
            median_filter_length: 5,
        }
    }
}

/// An error of the waste level processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WasteLevelError {
    /// The bin start is not before the bin end, before 0.08 m, or outside the measured
    /// range.
    Bin,
    /// The sweeps per frame are fewer than 4.
    SweepsPerFrame,
    /// A subsweep starts before point 32, does not start after the previous one, or
    /// overlaps it.
    Subsweeps,
    /// The run length or the median filter length is 0.
    FilterLength,
    /// The frame has another number of points than the config, or no sweeps.
    FrameLayout,
}

impl fmt::Display for WasteLevelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Bin => "bin start must be before bin end, from 0.08 m and in the measured range",
            Self::SweepsPerFrame => "sweeps per frame must be 4 or more",
            Self::Subsweeps => "subsweeps must start from point 32, ascending and without overlap",
            Self::FilterLength => "run length and median filter length must be 1 or more",
            Self::FrameLayout => "frame has no sweeps or another number of points",
        })
    }
}

impl core::error::Error for WasteLevelError {}

impl ProcessorConfig {
    /// Checks the config against a sensor config.
    ///
    /// # Errors
    ///
    /// Returns [`WasteLevelError::Bin`], [`WasteLevelError::SweepsPerFrame`],
    /// [`WasteLevelError::Subsweeps`] or [`WasteLevelError::FilterLength`].
    pub fn validate(&self, sensor_config: &SensorConfig) -> Result<(), WasteLevelError> {
        if self.distance_sequence_n == 0 || self.median_filter_length == 0 {
            return Err(WasteLevelError::FilterLength);
        }

        if sensor_config.sweeps_per_frame < MIN_SWEEPS_PER_FRAME {
            return Err(WasteLevelError::SweepsPerFrame);
        }

        validate_subsweeps(&sensor_config.subsweeps)?;

        let (min_m, max_m) = measured_range_m(&sensor_config.subsweeps);
        let min_bin_m = f64::from(MIN_START_POINT) * APPROX_BASE_STEP_LENGTH_M;
        let in_range = |m: f64| (min_m..=max_m).contains(&m);
        let bin_ok = self.bin_start_m < self.bin_end_m
            && self.bin_start_m >= min_bin_m
            && in_range(self.bin_start_m)
            && in_range(self.bin_end_m);

        if !bin_ok {
            return Err(WasteLevelError::Bin);
        }

        Ok(())
    }
}

/// Checks that each subsweep starts from [`MIN_START_POINT`], after the end of the
/// previous one.
fn validate_subsweeps(subsweeps: &[SubsweepConfig]) -> Result<(), WasteLevelError> {
    if subsweeps.iter().any(|s| s.start_point < MIN_START_POINT) {
        return Err(WasteLevelError::Subsweeps);
    }

    for pair in subsweeps.windows(2) {
        if end_point(&pair[0]) >= i64::from(pair[1].start_point) {
            return Err(WasteLevelError::Subsweeps);
        }
    }

    Ok(())
}

/// Returns the last point of a subsweep, in base points.
fn end_point(subsweep: &SubsweepConfig) -> i64 {
    i64::from(subsweep.start_point)
        + (i64::from(subsweep.num_points) - 1) * i64::from(subsweep.step_length)
}

/// Returns the closest and the farthest measured distance, in meters, from the
/// approximate base step length.
fn measured_range_m(subsweeps: &[SubsweepConfig]) -> (f64, f64) {
    let min = subsweeps
        .iter()
        .map(|s| i64::from(s.start_point))
        .min()
        .unwrap_or(0);
    let max = subsweeps.iter().map(end_point).max().unwrap_or(0);

    #[expect(
        clippy::cast_precision_loss,
        reason = "point numbers of a sensor config stay far below 2^53, which is exact in f64"
    )]
    let to_m = |point: i64| point as f64 * APPROX_BASE_STEP_LENGTH_M;

    (to_m(min), to_m(max))
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// Fill level above the bin bottom, in meters. `None` without a surface in the
    /// median filter.
    pub level_m: Option<f64>,
    /// Fill level in percent of the bin height, rounded half to even. Never negative; above
    /// 100 if the surface is above the bin start.
    pub level_percent: Option<u32>,
    /// Standard deviation of the phase per point, in radians.
    pub phase_std: Vec<f64>,
    /// Median filtered distance to the waste surface, in meters.
    pub distance_m: Option<f64>,
}

/// The waste level processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Configuration.
    config: ProcessorConfig,
    /// Distance of each point, in meters.
    distances_m: Vec<f64>,
    /// Surface distance of the last frames, NaN without a surface. At most
    /// `median_filter_length` values.
    distance_history: VecDeque<f64>,
}

impl Processor {
    /// Creates a processor for a sensor config.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`ProcessorConfig::validate`].
    pub fn new(
        sensor_config: &SensorConfig,
        base_step_length_m: f64,
        config: ProcessorConfig,
    ) -> Result<Self, WasteLevelError> {
        config.validate(sensor_config)?;

        Ok(Self {
            config,
            distances_m: distances_m(sensor_config, base_step_length_m),
            distance_history: VecDeque::with_capacity(config.median_filter_length),
        })
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`WasteLevelError::FrameLayout`] if the frame has no sweeps or another
    /// number of points than the config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<ProcessorResult, WasteLevelError> {
        if frame.num_sweeps() == 0 || frame.sweep_len() != self.distances_m.len() {
            return Err(WasteLevelError::FrameLayout);
        }

        let phase_std = phase_std(frame);
        let distance = self.find_distance_m(&phase_std);

        if self.distance_history.len() == self.config.median_filter_length {
            self.distance_history.pop_front();
        }

        self.distance_history.push_back(distance);
        let distance_m = nan_median(self.distance_history.iter().copied());
        let level_m = distance_m.map(|d| self.config.bin_end_m - d);

        Ok(ProcessorResult {
            level_m,
            level_percent: level_m.map(|level| self.level_percent(level)),
            phase_std,
            distance_m,
        })
    }

    /// Returns the distance of the first point that starts a run of stable points, or
    /// NaN without one.
    ///
    /// A run that the end of the sweep cuts short also counts.
    fn find_distance_m(&self, phase_std: &[f64]) -> f64 {
        let stable: Vec<bool> = phase_std
            .iter()
            .map(|&std| std < self.config.threshold)
            .collect();

        (0..stable.len())
            .find(|&index| {
                let end = (index + self.config.distance_sequence_n).min(stable.len());
                stable[index..end].iter().all(|&s| s)
            })
            .map_or(f64::NAN, |index| self.distances_m[index])
    }

    /// Returns the level in percent of the bin height, rounded half to even, 0 or more.
    fn level_percent(&self, level_m: f64) -> u32 {
        let height = self.config.bin_end_m - self.config.bin_start_m;
        let percent = trunc_to_i64((level_m / height * 100.0).round_ties_even());

        u32::try_from(percent.max(0)).unwrap_or(u32::MAX)
    }
}

/// Returns the standard deviation over the sweeps of the phase per point, with the
/// phase relative to the sum of the sweeps.
fn phase_std(frame: &Frame<'_>) -> Vec<f64> {
    let mut sums = vec![Complex64::default(); frame.sweep_len()];

    for sweep in frame.sweeps() {
        for (sum, &iq) in sums.iter_mut().zip(sweep) {
            *sum += to_complex(iq);
        }
    }

    let n = count_to_f64(frame.num_sweeps());

    (0..frame.sweep_len())
        .map(|point| {
            let reference = sums[point].conj();
            let phases: Vec<f64> = frame
                .sweeps()
                .map(|sweep| (to_complex(sweep[point]) * reference).arg())
                .collect();
            let mean = phases.iter().sum::<f64>() / n;
            let variance = phases.iter().map(|p| (p - mean) * (p - mean)).sum::<f64>() / n;

            variance.sqrt()
        })
        .collect()
}

/// Returns the median of the values that are not NaN, as `numpy.nanmedian`. `None` if
/// all values are NaN.
fn nan_median(values: impl Iterator<Item = f64>) -> Option<f64> {
    let mut known: Vec<f64> = values.filter(|v| !v.is_nan()).collect();
    known.sort_by(f64::total_cmp);
    let middle = known.len() / 2;

    match known.len() {
        0 => None,
        n if n % 2 == 1 => Some(known[middle]),
        _ => Some(f64::midpoint(known[middle - 1], known[middle])),
    }
}

/// Converts an IQ point to `Complex64`.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preset_is_valid() {
        let sensor = sensor_config();
        assert_eq!(sensor.validate(), Ok(()));
        assert!(Processor::new(&sensor, 0.0025, ProcessorConfig::default()).is_ok());
    }

    #[test]
    fn median_ignores_nan() {
        assert_eq!(nan_median([f64::NAN, 3.0, 1.0].into_iter()), Some(2.0));
        assert_eq!(nan_median([f64::NAN].into_iter()), None);
    }
}
