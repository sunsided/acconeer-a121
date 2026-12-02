//! Bilateration: the position of objects in the plane from the distances of two sensors.
//!
//! Port of `acconeer.exptool.a121.algo.bilateration` (Clear BSD, Copyright Acconeer AB).
//!
//! Two sensors side by side, at a known spacing, each run the [distance
//! detector](crate::distance). The processor removes peaks of a sensor that are closer
//! than the spacing to a stronger peak, and tracks the distances of each sensor with a
//! 1-D Kalman filter per object. It pairs the valid tracks of the left sensor with the
//! tracks of the right sensor: two distances that differ by less than the spacing are one
//! object. The difference of the distances gives the angle, and the angle and the mean
//! distance give the position. A track without a partner is an
//! [`ObjectWithoutCounterpart`].
//!
//! The coordinates: the origin is between the sensors, `y` points forward and `x` points
//! from the left to the right sensor. Left and right are seen from the sensors, facing
//! forward.
//!
//! ```mermaid
//! flowchart LR
//!     Left[left distances] --> CleanL[remove close peaks] --> KfL[Kalman filters]
//!     Right[right distances] --> CleanR[remove close peaks] --> KfR[Kalman filters]
//!     KfL --> Pair[pair distances]
//!     KfR --> Pair
//!     Pair --> Points
//!     Pair --> Objects[objects without counterpart]
//! ```
//!
//! # Deviations from the Python tool
//!
//! - The processor takes the update rate instead of the session config, and the results
//!   of the left and the right sensor instead of a map by sensor ID.
//! - [`TimeMatcher`] is not in the Python tool. The Python tool assumes one session that
//!   measures both sensors in the same frame. With two independent sources (two
//!   Exploration Servers, or two XM125 modules with the I²C distance app), the results
//!   arrive at different times. [`TimeMatcher`] pairs them by a time stamp within a
//!   tolerance. The two measurements of a pair are then up to the tolerance apart, so a
//!   moving object gives a position error of its speed times the time difference.
//!
//! The port keeps these quirks of the Python tool, and the golden data covers them:
//!
//! - With more than 10 peaks after the cleanup, the processor keeps the peaks after the
//!   first 10 (`distances[10:]`), not the first 10.
//! - A track of the shorter list pairs with the closest track of the other list, also if
//!   another track took that partner before.
//! - When a Kalman filter ends, the next filter skips the frame, see
//!   `kalman::Tracker::update`.

mod kalman;
mod sync;

use core::fmt;

use crate::distance::DetectorResult;
use crate::prelude::*;

pub use sync::TimeMatcher;

/// Largest number of peaks per sensor and frame, as in the Python tool.
const MAX_NUM_OBJECTS: usize = 10;

/// An error of the bilateration processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BilaterationError {
    /// The update rate is not positive and finite.
    UpdateRate,
    /// A processor parameter is not finite or out of its range, see
    /// [`ProcessorConfig::validate`].
    Config,
    /// The tolerance of a [`TimeMatcher`] is negative or not finite, or its queue length is
    /// 0.
    Tolerance,
}

impl fmt::Display for BilaterationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::UpdateRate => "update rate must be positive and finite",
            Self::Config => "processor parameter is not finite or out of its range",
            Self::Tolerance => "tolerance must be finite and 0 or more, queue length 1 or more",
        })
    }
}

impl core::error::Error for BilaterationError {}

/// The position of a sensor in the pair, seen from the sensors, facing forward.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Side {
    /// The left sensor, at negative `x`.
    Left,
    /// The right sensor, at positive `x`.
    Right,
}

/// Configuration of the bilateration processor.
///
/// The defaults are the defaults of the Acconeer bilateration processor.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Distance between the two sensors, in meters.
    pub sensor_spacing_m: f64,
    /// Largest radial speed of an object, in meters per second. Sets how far a Kalman
    /// filter looks for its next distance.
    pub max_anticipated_velocity_mps: f64,
    /// Time that a Kalman filter continues without a distance, in seconds.
    pub dead_reckoning_duration_s: f64,
    /// Sensitivity of the Kalman filters, 0 to 1. A higher value gives a faster and a
    /// lower value a more robust filter.
    pub sensitivity: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            sensor_spacing_m: 0.1,
            max_anticipated_velocity_mps: 2.0,
            dead_reckoning_duration_s: 0.5,
            sensitivity: 0.5,
        }
    }
}

impl ProcessorConfig {
    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`BilaterationError::Config`] if a parameter is not finite, the sensor
    /// spacing or the speed is not positive, the dead reckoning time is negative, or the
    /// sensitivity is not in 0 to 1.
    pub fn validate(&self) -> Result<(), BilaterationError> {
        let finite = [
            self.sensor_spacing_m,
            self.max_anticipated_velocity_mps,
            self.dead_reckoning_duration_s,
            self.sensitivity,
        ]
        .iter()
        .all(|v| v.is_finite());

        let in_range = self.sensor_spacing_m > 0.0
            && self.max_anticipated_velocity_mps > 0.0
            && self.dead_reckoning_duration_s >= 0.0
            && (0.0..=1.0).contains(&self.sensitivity);

        if !finite || !in_range {
            return Err(BilaterationError::Config);
        }

        Ok(())
    }
}

/// The distance detector config that the Python tool suggests for bilateration.
#[must_use]
pub fn default_detector_config() -> crate::distance::DetectorConfig {
    crate::distance::DetectorConfig {
        end_m: 1.0,
        max_profile: a121::Profile::Profile1,
        threshold_sensitivity: 0.7,
        signal_quality: 25.0,
        update_rate: Some(20.0),
        ..crate::distance::DetectorConfig::default()
    }
}

/// An object that both sensors see.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Point {
    /// Angle from the forward axis, in radians. Positive toward the right sensor. NaN if
    /// the two distances do not fit a triangle.
    pub angle: f64,
    /// Distance from the middle of the sensors, in meters: the mean of the two distances.
    pub distance: f64,
    /// Lateral position, in meters. Positive toward the right sensor.
    pub x_coord: f64,
    /// Forward position, in meters.
    pub y_coord: f64,
}

/// An object that only one sensor sees.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ObjectWithoutCounterpart {
    /// Filtered distance from the sensor, in meters.
    pub distance: f64,
    /// The sensor that sees the object.
    pub sensor_position: Side,
}

/// The objects of one frame.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// Objects that both sensors see.
    pub points: Vec<Point>,
    /// Objects that only one sensor sees: the ones of the sensor with fewer tracks first.
    pub objects_without_counterpart: Vec<ObjectWithoutCounterpart>,
}

/// The peaks of one sensor in one frame: the part of a distance detector result that the
/// processor uses.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Peaks<'a> {
    /// Distances in meters.
    pub distances: &'a [f64],
    /// Strengths in dB, one per distance.
    pub strengths: &'a [f64],
}

impl<'a> From<&'a DetectorResult> for Peaks<'a> {
    fn from(result: &'a DetectorResult) -> Self {
        Self {
            distances: &result.distances,
            strengths: &result.strengths,
        }
    }
}

/// The bilateration processor: Kalman tracks per sensor and the positions of the pairs.
#[derive(Debug)]
pub struct Processor {
    /// Distance between the sensors, in meters.
    sensor_spacing_m: f64,
    /// Tracks of the left sensor.
    left: kalman::Tracker,
    /// Tracks of the right sensor.
    right: kalman::Tracker,
}

impl Processor {
    /// Creates a processor for frames at `update_rate` hertz.
    ///
    /// # Errors
    ///
    /// Returns [`BilaterationError::UpdateRate`] if the update rate is not positive and
    /// finite, and the errors of [`ProcessorConfig::validate`].
    pub fn new(config: &ProcessorConfig, update_rate: f64) -> Result<Self, BilaterationError> {
        if !(update_rate.is_finite() && update_rate > 0.0) {
            return Err(BilaterationError::UpdateRate);
        }

        config.validate()?;

        Ok(Self {
            sensor_spacing_m: config.sensor_spacing_m,
            left: kalman::Tracker::new(config, update_rate),
            right: kalman::Tracker::new(config, update_rate),
        })
    }

    /// Processes the distance detector results of the left and the right sensor of one
    /// frame.
    pub fn process(&mut self, left: &DetectorResult, right: &DetectorResult) -> ProcessorResult {
        self.process_peaks(left.into(), right.into())
    }

    /// Processes the peaks of the left and the right sensor of one frame, for example from
    /// the registers of the XM125 distance app.
    ///
    /// The distances and the strengths are paired by index. If one slice is longer, its
    /// extra entries are ignored, as the `zip` of the Python tool does.
    pub fn process_peaks(&mut self, left: Peaks<'_>, right: Peaks<'_>) -> ProcessorResult {
        let spacing = self.sensor_spacing_m;

        self.left.update(clean_peaks(left, spacing));
        self.right.update(clean_peaks(right, spacing));

        pair_distances(
            &self.left.valid_distances(),
            &self.right.valid_distances(),
            spacing,
        )
    }
}

/// Removes the weaker peak of each two peaks closer than `min_dist`, and limits the number
/// of peaks as the Python tool does. Returns the distances, sorted ascending.
fn clean_peaks(peaks: Peaks<'_>, min_dist: f64) -> Vec<f64> {
    let mut distances = remove_closely_spaced_distances(peaks, min_dist);

    if distances.len() > MAX_NUM_OBJECTS {
        // The Python tool keeps `distances[10:]`, see the module docs.
        distances.drain(..MAX_NUM_OBJECTS);
    }

    distances
}

/// Sorts the peaks by distance and removes the weaker of two neighbors closer than
/// `min_dist`.
///
/// As the Python tool, it finds the close neighbors once, on the sorted peaks, and then
/// removes from the end, so that the indices before stay valid.
fn remove_closely_spaced_distances(peaks: Peaks<'_>, min_dist: f64) -> Vec<f64> {
    let mut sorted: Vec<(f64, f64)> = peaks
        .distances
        .iter()
        .copied()
        .zip(peaks.strengths.iter().copied())
        .collect();
    // Python sorts the tuples: by distance, then by strength.
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));

    let close: Vec<usize> = sorted
        .windows(2)
        .enumerate()
        .filter(|(_, w)| (w[1].0 - w[0].0).abs() < min_dist)
        .map(|(i, _)| i)
        .collect();

    for &index in close.iter().rev() {
        let weaker = if sorted[index].1 < sorted[index + 1].1 {
            index
        } else {
            index + 1
        };
        sorted.remove(weaker);
    }

    sorted.into_iter().map(|(d, _)| d).collect()
}

/// Pairs the track distances of the two sensors into points, and returns the rest as
/// objects without a counterpart.
///
/// Each distance of the shorter list pairs with the closest distance of the other list,
/// if they differ by less than the spacing. The left list counts as shorter if the lists
/// have the same length.
fn pair_distances(left: &[f64], right: &[f64], spacing: f64) -> ProcessorResult {
    let (shorter, longer, flip, sides) = if left.len() <= right.len() {
        (left, right, false, (Side::Left, Side::Right))
    } else {
        (right, left, true, (Side::Right, Side::Left))
    };
    let mut shorter_paired = vec![false; shorter.len()];
    let mut longer_paired = vec![false; longer.len()];
    let mut points = Vec::new();

    for (i, &distance) in shorter.iter().enumerate() {
        let Some(closest) = argmin_abs_diff(distance, longer) else {
            continue;
        };
        let other = longer[closest];

        if (distance - other).abs() >= spacing {
            continue;
        }

        let angle = estimate_angle(distance, other, spacing);
        points.push(point(
            if flip { -angle } else { angle },
            f64::midpoint(distance, other),
        ));
        shorter_paired[i] = true;
        longer_paired[closest] = true;
    }

    let objects_without_counterpart = unpaired(shorter, &shorter_paired, sides.0)
        .chain(unpaired(longer, &longer_paired, sides.1))
        .collect();

    ProcessorResult {
        points,
        objects_without_counterpart,
    }
}

/// Returns the index of the value in `values` closest to `x`; the first of equal values.
fn argmin_abs_diff(x: f64, values: &[f64]) -> Option<usize> {
    values
        .iter()
        .map(|v| (x - v).abs())
        .enumerate()
        .fold(None::<(usize, f64)>, |best, (i, diff)| match best {
            Some((_, b)) if b <= diff => best,
            _ => Some((i, diff)),
        })
        .map(|(i, _)| i)
}

/// Returns the point at `angle` radians and `distance` meters.
fn point(angle: f64, distance: f64) -> Point {
    Point {
        angle,
        distance,
        x_coord: angle.sin() * distance,
        y_coord: angle.cos() * distance,
    }
}

/// Returns the distances that have no partner as objects of sensor `side`.
fn unpaired<'a>(
    distances: &'a [f64],
    paired: &'a [bool],
    side: Side,
) -> impl Iterator<Item = ObjectWithoutCounterpart> + 'a {
    distances
        .iter()
        .zip(paired)
        .filter(|(_, paired)| !**paired)
        .map(move |(&distance, _)| ObjectWithoutCounterpart {
            distance,
            sensor_position: side,
        })
}

/// Returns the angle of an object from the distances `first` and `second` of two sensors,
/// in radians. The formula of the Python tool, with `first` as the left sensor.
///
/// Returns NaN if the distances differ by more than the spacing, or do not fit a triangle.
fn estimate_angle(first: f64, second: f64, spacing: f64) -> f64 {
    if spacing < (first - second).abs() {
        return f64::NAN;
    }

    let x0 = first.powi(2) - second.powi(2);
    let x1 = (2.0 * spacing.powi(2) * (first.powi(2) + second.powi(2))
        - (first.powi(2) - second.powi(2)).powi(2)
        - spacing.powi(4) / 2.0)
        .sqrt();

    (x0 / x1).atan()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn close_peaks_keep_the_stronger() {
        let peaks = Peaks {
            distances: &[0.5, 0.2, 0.52, 1.0],
            strengths: &[1.0, 3.0, 2.0, 0.0],
        };
        assert_eq!(
            remove_closely_spaced_distances(peaks, 0.1),
            [0.2, 0.52, 1.0]
        );
    }

    #[test]
    fn more_than_ten_peaks_keep_the_tail() {
        let distances: Vec<f64> = (0..12).map(|i| f64::from(i) * 0.5).collect();
        let strengths = vec![0.0; 12];
        let peaks = Peaks {
            distances: &distances,
            strengths: &strengths,
        };
        assert_eq!(clean_peaks(peaks, 0.1), [5.0, 5.5]);
    }

    #[test]
    fn pairs_and_unpaired_objects() {
        let result = pair_distances(&[0.5, 0.9], &[0.52], 0.1);
        assert_eq!(result.points.len(), 1);
        assert!((result.points[0].distance - 0.51).abs() < 1e-12);
        // Closer to the left sensor: negative angle and x.
        assert!(result.points[0].angle < 0.0 && result.points[0].x_coord < 0.0);
        assert_eq!(
            result.objects_without_counterpart,
            [ObjectWithoutCounterpart {
                distance: 0.9,
                sensor_position: Side::Left
            }]
        );
    }

    #[test]
    fn symmetric_object_is_straight_ahead() {
        let result = pair_distances(&[0.7], &[0.7], 0.1);
        assert!(result.points[0].angle.abs() < 1e-12);
        assert!((result.points[0].y_coord - 0.7).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_config() {
        assert!(Processor::new(&ProcessorConfig::default(), 0.0).is_err());
        let config = ProcessorConfig {
            sensor_spacing_m: 0.0,
            ..ProcessorConfig::default()
        };
        assert_eq!(
            Processor::new(&config, 20.0).unwrap_err(),
            BilaterationError::Config
        );
    }

    #[test]
    fn rejects_out_of_range_dead_reckoning_and_sensitivity() {
        for config in [
            ProcessorConfig {
                dead_reckoning_duration_s: -0.1,
                ..ProcessorConfig::default()
            },
            ProcessorConfig {
                sensitivity: 1.5,
                ..ProcessorConfig::default()
            },
            ProcessorConfig {
                sensitivity: -0.1,
                ..ProcessorConfig::default()
            },
        ] {
            assert_eq!(
                config.validate(),
                Err(BilaterationError::Config),
                "{config:?}"
            );
        }

        let edges = ProcessorConfig {
            dead_reckoning_duration_s: 0.0,
            sensitivity: 1.0,
            ..ProcessorConfig::default()
        };
        assert_eq!(edges.validate(), Ok(()));
    }
}
