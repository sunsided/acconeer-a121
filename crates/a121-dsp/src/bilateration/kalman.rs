//! Kalman filters that track the distances that one sensor measures over the frames.
//!
//! Port of `_KalmanFilter` and `Processor._update_kalman_filters` of
//! `acconeer.exptool.a121.algo.bilateration._processor` (Clear BSD, Copyright Acconeer AB).
//!
//! The track rules (start, association, end) follow the Python tool line by line. The
//! filter math (prediction and correction) comes from `minikalman`, as in the obstacle
//! detector.

use minikalman::prelude::*;
use minikalman::regular::CovarianceUpdate;
use minikalman::regular::builder::{
    KalmanFilterBuilder, KalmanFilterObservationType, KalmanFilterType,
};

use super::ProcessorConfig;
use crate::algo::trunc_to_i64;
use crate::prelude::*;

/// Standard deviation of the random acceleration, in m/s².
const PROCESS_NOISE_STD: f64 = 0.01;

/// Standard deviation of a distance measurement, in meters.
const MEASUREMENT_NOISE_STD: f64 = 0.005;

/// The `minikalman` filter: state `[distance m, speed m/s]`.
type Filter = KalmanFilterType<2, f64>;

/// The `minikalman` observation: measures the distance in meters.
type Observation = KalmanFilterObservationType<2, 1, f64>;

/// Returns the process noise covariance of the constant speed model, row-major.
///
/// The Python tool scales the random acceleration variance with the sensitivity.
fn process_noise(dt: f64, sensitivity: f64) -> [[f64; 2]; 2] {
    let gain = 0.01 + sensitivity * 20.0;
    let scale = PROCESS_NOISE_STD.powi(2) * gain;

    [
        [dt.powi(4) / 4.0 * scale, dt.powi(3) / 2.0 * scale],
        [dt.powi(3) / 2.0 * scale, dt.powi(2) * scale],
    ]
}

/// Returns the observation of a measured distance: `H = [1, 0]`, `R = 0.005²`.
///
/// The covariance update is the short form `P = (I - K H) P` of the Python tool, not the
/// Joseph form.
fn observation() -> Observation {
    let mut observation = KalmanFilterBuilder::<2, f64>::default()
        .observations()
        .build::<1>();

    observation
        .observation_matrix_mut()
        .apply(|h| h.as_mut_slice().copy_from_slice(&[1.0, 0.0]));
    observation
        .measurement_noise_covariance_mut()
        .apply(|r| r.as_mut_slice().fill(MEASUREMENT_NOISE_STD.powi(2)));
    observation.set_covariance_update(CovarianceUpdate::Standard);

    observation
}

/// A Kalman filter with the state distance and speed, and a constant speed model, plus the
/// track counters of the Python tool.
struct KalmanFilter {
    /// The `minikalman` filter with the state, the covariance and the model.
    filter: Filter,
    /// Frames in a row without a measurement.
    dead_reckoning_count: i64,
    /// Number of measurements.
    num_updates: i64,
    /// The filter has had enough measurements to count as valid.
    has_init: bool,
}

impl KalmanFilter {
    /// Creates a filter at a measured distance with speed 0 and the identity as covariance.
    fn new(dt: f64, sensitivity: f64, distance_m: f64) -> Self {
        let q = process_noise(dt, sensitivity);
        let mut filter = KalmanFilterBuilder::<2, f64>::default().build();

        filter.state_transition_mut().apply(|a| {
            a.make_identity();
            a.set_at(0, 1, dt);
        });
        filter
            .direct_process_noise_mut()
            .apply(|m| m.as_mut_slice().copy_from_slice(q.as_flattened()));
        filter.state_vector_mut().apply(|x| {
            x[0] = distance_m;
            x[1] = 0.0;
        });
        filter
            .estimate_covariance_mut()
            .apply(SquareMatrixMut::make_identity);

        Self {
            filter,
            dead_reckoning_count: 0,
            num_updates: 0,
            has_init: false,
        }
    }

    /// Returns the distance in meters.
    fn distance(&self) -> f64 {
        self.filter.state_vector()[0]
    }

    /// Corrects the state with a measured distance `z` in meters.
    ///
    /// `minikalman` skips a correction if the innovation variance is not positive. This
    /// does not occur: the variance is a state variance plus `R > 0`.
    fn update(&mut self, observation: &mut Observation, z: f64) {
        observation.measurement_vector_mut().apply(|m| m[0] = z);

        // A skipped correction keeps the prediction, see above.
        let _applied = self.filter.correct(observation).is_applied();
        self.num_updates += 1;
    }
}

impl core::fmt::Debug for KalmanFilter {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("KalmanFilter")
            .field("x", &self.filter.state_vector().as_slice())
            .field("dead_reckoning_count", &self.dead_reckoning_count)
            .field("num_updates", &self.num_updates)
            .field("has_init", &self.has_init)
            .finish_non_exhaustive()
    }
}

/// The Kalman filters of one sensor and the rules that start, feed and end them.
#[derive(Debug)]
pub(super) struct Tracker {
    /// The filters, oldest first.
    filters: Vec<KalmanFilter>,
    /// Time between two frames, in seconds.
    dt: f64,
    /// Sensitivity of new filters.
    sensitivity: f64,
    /// Frames without a measurement after which a filter ends.
    num_dead_reckoning_frames: i64,
    /// Measurements after which a filter is valid.
    min_num_updates: i64,
    /// Largest distance between a filter and its measurement, in meters.
    max_meas_state_diff_m: f64,
}

impl Tracker {
    /// Creates a tracker without filters. `update_rate` is the frame rate in hertz.
    pub(super) fn new(config: &ProcessorConfig, update_rate: f64) -> Self {
        Self {
            filters: Vec::new(),
            dt: 1.0 / update_rate,
            sensitivity: config.sensitivity,
            num_dead_reckoning_frames: trunc_to_i64(config.dead_reckoning_duration_s * update_rate),
            min_num_updates: trunc_to_i64(2.0 + (1.0 - config.sensitivity) * 20.0),
            // 4 times the largest distance change between two frames, as margin.
            max_meas_state_diff_m: config.max_anticipated_velocity_mps / update_rate * 4.0,
        }
    }

    /// Returns the distance of each valid filter in meters, oldest first.
    pub(super) fn valid_distances(&self) -> Vec<f64> {
        self.filters
            .iter()
            .filter(|f| f.has_init)
            .map(KalmanFilter::distance)
            .collect()
    }

    /// Feeds the distances of one frame to the filters.
    ///
    /// Each filter takes the closest distance within the limit and removes it. A filter
    /// without a distance predicts only. It ends after more than
    /// `num_dead_reckoning_frames` misses in a row, or at a miss while it has fewer than
    /// `num_dead_reckoning_frames - 1` measurements. Each distance that is left starts a
    /// new filter.
    ///
    /// The end rule is the rule of the bilateration processor in exptool
    /// (bilateration/_processor.py lines 314-318), not the `!has_init` rule of the obstacle
    /// detector. The golden data fails with the obstacle rule.
    ///
    /// The Python tool removes filters from the list that it iterates
    /// (bilateration/_processor.py lines 302-318). The list iterator keeps its index, so
    /// the filter that moves into the place of the removed filter skips the frame: no
    /// prediction, no measurement. This port does the same. The golden data covers this.
    pub(super) fn update(&mut self, mut distances: Vec<f64>) {
        // shortcut: builds the observation buffers each frame. Keep them in the tracker
        // if the allocations show up in a profile.
        let mut observation = observation();
        let mut index = 0;

        while index < self.filters.len() {
            if self.step_filter(index, &mut observation, &mut distances) {
                self.filters.remove(index);
            }

            // Also after a removal, as the Python list iterator.
            index += 1;
        }

        for distance in distances {
            self.filters
                .push(KalmanFilter::new(self.dt, self.sensitivity, distance));
        }
    }

    /// Steps filter `index` and takes its distance from `distances`. Returns `true` if the
    /// filter ends.
    fn step_filter(
        &mut self,
        index: usize,
        observation: &mut Observation,
        distances: &mut Vec<f64>,
    ) -> bool {
        let filter = &mut self.filters[index];
        // The gate and the choice use the state before the prediction, as exptool does.
        let closest = closest_within(filter.distance(), distances, self.max_meas_state_diff_m);

        // The returned guard only chains control inputs; the prediction is done.
        filter.filter.predict();

        let Some(closest) = closest else {
            filter.dead_reckoning_count += 1;
            // exptool bilateration/_processor.py lines 315-316, not the obstacle rule.
            return self.num_dead_reckoning_frames < filter.dead_reckoning_count
                || filter.num_updates < self.num_dead_reckoning_frames - 1;
        };

        filter.dead_reckoning_count = 0;
        filter.update(observation, distances.remove(closest));

        if self.min_num_updates <= filter.num_updates {
            filter.has_init = true;
        }

        false
    }
}

/// Returns the index of the distance closest to `state`, if it is closer than `limit`.
/// The first of equal distances wins, as `np.argmin`.
fn closest_within(state: f64, distances: &[f64], limit: f64) -> Option<usize> {
    distances
        .iter()
        .map(|d| (state - d).abs())
        .enumerate()
        .filter(|(_, diff)| *diff < limit)
        .fold(None::<(usize, f64)>, |best, (i, diff)| match best {
            Some((_, b)) if b <= diff => best,
            _ => Some((i, diff)),
        })
        .map(|(i, _)| i)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a tracker at 20 Hz with the default processor parameters.
    fn tracker() -> Tracker {
        Tracker::new(&ProcessorConfig::default(), 20.0)
    }

    #[test]
    fn filter_follows_a_target() {
        let mut tracker = tracker();

        for frame in 0..40 {
            tracker.update(vec![0.5 + 0.01 * f64::from(frame)]);
        }

        let distances = tracker.valid_distances();
        assert_eq!(distances.len(), 1);
        assert!((distances[0] - 0.89).abs() < 0.01, "{distances:?}");
    }

    #[test]
    fn young_filter_ends_at_first_miss() {
        let mut tracker = tracker();
        tracker.update(vec![0.5]);
        tracker.update(Vec::new());
        assert!(tracker.filters.is_empty());
    }

    #[test]
    fn removal_skips_the_next_filter() {
        let mut tracker = tracker();
        tracker.update(vec![0.2, 0.8]);
        // The first filter ends; the second skips this frame and keeps its state.
        tracker.update(vec![0.8]);
        assert_eq!(tracker.filters.len(), 2);
        assert_eq!(tracker.filters[0].num_updates, 0);
    }

    #[test]
    fn closest_within_takes_the_first_minimum() {
        assert_eq!(closest_within(0.5, &[0.75, 0.25, 0.625], 0.3), Some(2));
        assert_eq!(closest_within(0.5, &[0.75, 0.25], 0.3), Some(0));
        assert_eq!(closest_within(0.5, &[0.875], 0.3), None);
    }
}
