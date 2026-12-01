//! Kalman filters that track the distance and speed of the targets over the frames.
//!
//! Port of `_KalmanFilter` and `Processor._update_kalman_filters` of
//! `acconeer.exptool.a121.algo.obstacle._processors` (Clear BSD, Copyright Acconeer AB).

use super::ProcessorConfig;
use crate::algo::trunc_to_i64;
use crate::prelude::*;

/// Standard deviation of the random acceleration, in m/s².
const PROCESS_NOISE_STD: f64 = 0.01;

/// Standard deviation of a distance measurement, in meters.
const MEASUREMENT_NOISE_STD: f64 = 0.005;

/// A 2 × 2 matrix, row-major.
type Matrix = [[f64; 2]; 2];

/// The identity matrix.
const IDENTITY: Matrix = [[1.0, 0.0], [0.0, 1.0]];

/// A Kalman filter with the state distance and speed, and a constant speed model.
#[derive(Debug, Clone)]
struct KalmanFilter {
    /// Time between two frames, in seconds.
    dt: f64,
    /// Process noise covariance.
    q: Matrix,
    /// State: distance in meters, speed in meters per second.
    x: [f64; 2],
    /// State covariance.
    p: Matrix,
    /// Frames in a row without a measurement.
    dead_reckoning_count: i64,
    /// Number of measurements.
    num_updates: i64,
    /// The filter has had enough measurements to count as valid.
    has_init: bool,
}

impl KalmanFilter {
    /// Creates a filter at a measured distance and speed.
    fn new(dt: f64, sensitivity: f64, distance_m: f64, velocity_mps: f64) -> Self {
        let gain = 0.01 + sensitivity * 20.0;
        let scale = PROCESS_NOISE_STD.powi(2) * gain;

        Self {
            dt,
            q: [
                [dt.powi(4) / 4.0 * scale, dt.powi(3) / 2.0 * scale],
                [dt.powi(3) / 2.0 * scale, dt.powi(2) * scale],
            ],
            x: [distance_m, velocity_mps],
            p: IDENTITY,
            dead_reckoning_count: 0,
            num_updates: 0,
            has_init: false,
        }
    }

    /// Moves the state one frame ahead with the constant speed model.
    fn predict(&mut self) {
        let a = [[1.0, self.dt], [0.0, 1.0]];

        self.x = [self.x[0] + self.dt * self.x[1], self.x[1]];
        self.p = add(&mul(&mul(&a, &self.p), &transpose(&a)), &self.q);
    }

    /// Corrects the state with a measured distance and speed.
    ///
    /// The measurement matrix is the identity. As in the Python tool, the scalar
    /// measurement noise goes into all 4 cells of the innovation covariance.
    fn update(&mut self, z: [f64; 2]) {
        let r = MEASUREMENT_NOISE_STD.powi(2);
        let s = self.p.map(|row| row.map(|v| v + r));
        let k = mul(&self.p, &inverse(&s));
        let innovation = [z[0] - self.x[0], z[1] - self.x[1]];

        for (x, row) in self.x.iter_mut().zip(&k) {
            *x += row[0] * innovation[0] + row[1] * innovation[1];
        }

        self.p = mul(&sub(&IDENTITY, &k), &self.p);
        self.num_updates += 1;
    }
}

/// Returns `a + b`.
fn add(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [a[0][0] + b[0][0], a[0][1] + b[0][1]],
        [a[1][0] + b[1][0], a[1][1] + b[1][1]],
    ]
}

/// Returns `a - b`.
fn sub(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [a[0][0] - b[0][0], a[0][1] - b[0][1]],
        [a[1][0] - b[1][0], a[1][1] - b[1][1]],
    ]
}

/// Returns the matrix product `a b`.
fn mul(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1],
        ],
    ]
}

/// Returns the transpose of `a`.
fn transpose(a: &Matrix) -> Matrix {
    [[a[0][0], a[1][0]], [a[0][1], a[1][1]]]
}

/// Returns the inverse of `a`. A singular matrix gives infinite or NaN cells.
///
/// The innovation covariance is the state covariance plus a positive semidefinite
/// matrix, so it is not singular in practice.
fn inverse(a: &Matrix) -> Matrix {
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];

    [
        [a[1][1] / det, -a[0][1] / det],
        [-a[1][0] / det, a[0][0] / det],
    ]
}

/// The Kalman filters of one sensor and the rules that start, feed and end them.
#[derive(Debug, Clone)]
pub(super) struct Tracker {
    /// The filters, oldest first.
    filters: Vec<KalmanFilter>,
    /// Time between two frames, in seconds.
    dt: f64,
    /// Sensitivity of new filters.
    sensitivity: f64,
    /// Frames without a measurement after which a valid filter ends.
    num_dead_reckoning_frames: i64,
    /// Measurements after which a filter is valid.
    min_num_updates: i64,
    /// Largest distance between a filter and its measurement, in meters.
    max_meas_state_diff_m: f64,
    /// Largest robot speed, in meters per second. Scales the speed in the association.
    max_robot_speed: f64,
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
            max_meas_state_diff_m: config.max_robot_speed / update_rate * 4.0,
            max_robot_speed: config.max_robot_speed,
        }
    }

    /// Returns the distance and speed of each filter, oldest first.
    pub(super) fn states(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.filters.iter().map(|f| (f.x[0], f.x[1]))
    }

    /// Feeds the measured targets of one frame to the filters.
    ///
    /// Each filter takes the best measurement within the distance limit and removes it.
    /// A filter without a measurement predicts only. It ends if it is not valid yet, or
    /// after too many frames without a measurement. Each measurement that is left starts
    /// a new filter.
    ///
    /// The Python tool removes filters from the list that it iterates (`for kf in kfs:` and
    /// `kfs.remove(kf)`, obstacle/_processors.py lines 484-497). The list iterator keeps
    /// its index, so the filter that moves into the place of the removed filter skips the
    /// frame: no prediction, no measurement. This port does the same. The golden data
    /// covers this case.
    pub(super) fn update(&mut self, mut distances: Vec<f64>, mut velocities: Vec<f64>) {
        let mut index = 0;

        while index < self.filters.len() {
            if self.step_filter(index, &mut distances, &mut velocities) {
                self.filters.remove(index);
            }

            // Also after a removal, as the Python list iterator.
            index += 1;
        }

        for (distance, velocity) in distances.into_iter().zip(velocities) {
            self.filters.push(KalmanFilter::new(
                self.dt,
                self.sensitivity,
                distance,
                velocity,
            ));
        }
    }

    /// Steps filter `index` and takes its measurement from the lists. Returns `true` if
    /// the filter ends.
    fn step_filter(
        &mut self,
        index: usize,
        distances: &mut Vec<f64>,
        velocities: &mut Vec<f64>,
    ) -> bool {
        let limit = self.max_meas_state_diff_m;
        let filter = &mut self.filters[index];
        // The gate uses the state before the prediction, the cost the state after it, as
        // exptool does (obstacle/_processors.py lines 486-490 and 505-510).
        let close: Vec<usize> = distances
            .iter()
            .enumerate()
            .filter(|(_, d)| (filter.x[0] - *d).abs() < limit)
            .map(|(i, _)| i)
            .collect();

        filter.predict();

        let Some(best) = self.closest_target(index, &close, distances, velocities) else {
            let filter = &mut self.filters[index];
            filter.dead_reckoning_count += 1;
            // A filter that is not valid yet ends at its first miss
            // (obstacle/_processors.py line 496).
            return self.num_dead_reckoning_frames < filter.dead_reckoning_count
                || !filter.has_init;
        };

        let filter = &mut self.filters[index];
        filter.dead_reckoning_count = 0;
        filter.update([distances.remove(best), velocities.remove(best)]);

        if self.min_num_updates <= filter.num_updates {
            filter.has_init = true;
        }

        false
    }

    /// Returns the index of the measurement in `close` with the lowest cost to filter
    /// `index`: distance and speed differences, scaled with their limits.
    fn closest_target(
        &self,
        index: usize,
        close: &[usize],
        distances: &[f64],
        velocities: &[f64],
    ) -> Option<usize> {
        let filter = &self.filters[index];
        let cost = |i: usize| {
            let dv = (velocities[i] - filter.x[1]) / self.max_robot_speed;
            let dd = (distances[i] - filter.x[0]) / self.max_meas_state_diff_m;
            (dv * dv + dd * dd).sqrt()
        };

        close
            .iter()
            .copied()
            .fold(None::<(usize, f64)>, |best, i| match best {
                Some((_, c)) if c <= cost(i) => best,
                _ => Some((i, cost(i))),
            })
            .map(|(i, _)| i)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a tracker at 10 Hz with the default processor parameters.
    fn tracker() -> Tracker {
        Tracker::new(&ProcessorConfig::default(), 10.0)
    }

    #[test]
    fn filter_follows_a_target() {
        let mut tracker = tracker();
        for frame in 0..30 {
            let d = 0.5 - 0.01 * f64::from(frame);
            tracker.update(vec![d], vec![-0.1]);
        }
        let (distance, velocity) = tracker.states().next().unwrap();
        assert!((distance - 0.21).abs() < 0.01, "{distance}");
        assert!((velocity + 0.1).abs() < 0.02, "{velocity}");
        assert_eq!(tracker.filters.len(), 1);
    }

    #[test]
    fn filter_without_init_ends() {
        let mut tracker = tracker();
        tracker.update(vec![0.5], vec![0.0]);
        tracker.update(Vec::new(), Vec::new());
        assert_eq!(tracker.filters.len(), 0);
    }

    #[test]
    fn removal_skips_the_next_filter() {
        let mut tracker = tracker();
        tracker.update(vec![0.2, 0.8], vec![0.0, 0.0]);
        // The first filter ends; the second skips this frame and keeps its state.
        tracker.update(vec![0.8], vec![0.0]);
        assert_eq!(tracker.filters.len(), 2);
        assert_eq!(tracker.filters[0].num_updates, 0);
    }
}
