//! Kalman filters that track the distance and speed of the targets over the frames.
//!
//! Port of `_KalmanFilter` and `Processor._update_kalman_filters` of
//! `acconeer.exptool.a121.algo.obstacle._processors` (Clear BSD, Copyright Acconeer AB).
//!
//! The track rules (start, association, end) follow the Python tool line by line. The
//! filter math (prediction and correction) comes from `minikalman`. In a test build, each
//! filter also steps the hand-written filter of the first port ([`reference`]), and the
//! tests compare the two.

#[cfg(test)]
mod reference;

use core::fmt;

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

/// The `minikalman` observation: measures `[distance m, speed m/s]`.
type Observation = KalmanFilterObservationType<2, 2, f64>;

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

/// Returns the observation of a measured distance and speed, as the Python tool models it.
///
/// The measurement matrix is the identity. The Python tool adds the scalar measurement
/// variance to all 4 cells of the innovation covariance, so all 4 cells of `R` hold it.
/// The covariance update is the short form `P = (I - K H) P` of the Python tool, not the
/// Joseph form.
fn observation() -> Observation {
    let r = MEASUREMENT_NOISE_STD.powi(2);
    let mut observation = KalmanFilterBuilder::<2, f64>::default()
        .observations()
        .build::<2>();

    observation
        .observation_matrix_mut()
        .apply(SquareMatrixMut::make_identity);
    observation
        .measurement_noise_covariance_mut()
        .apply(|m| m.as_mut_slice().fill(r));
    observation.set_covariance_update(CovarianceUpdate::Standard);

    observation
}

/// A Kalman filter with the state distance and speed, and a constant speed model, plus the
/// track counters of the Python tool.
struct KalmanFilter {
    /// The `minikalman` filter with the state, the covariance and the model.
    filter: Filter,
    /// The hand-written filter of the first port. It gets the same steps.
    #[cfg(test)]
    reference: reference::KalmanFilter,
    /// Frames in a row without a measurement.
    dead_reckoning_count: i64,
    /// Number of measurements.
    num_updates: i64,
    /// The filter has had enough measurements to count as valid.
    has_init: bool,
}

impl KalmanFilter {
    /// Creates a filter at a measured distance and speed, with the identity as covariance.
    fn new(dt: f64, sensitivity: f64, distance_m: f64, velocity_mps: f64) -> Self {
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
            x[1] = velocity_mps;
        });
        filter
            .estimate_covariance_mut()
            .apply(SquareMatrixMut::make_identity);

        Self {
            filter,
            #[cfg(test)]
            reference: reference::KalmanFilter::new(dt, sensitivity, distance_m, velocity_mps),
            dead_reckoning_count: 0,
            num_updates: 0,
            has_init: false,
        }
    }

    /// Returns the distance in meters and the speed in meters per second.
    fn state(&self) -> (f64, f64) {
        let x = self.filter.state_vector();

        (x[0], x[1])
    }

    /// Moves the state one frame ahead with the constant speed model.
    fn predict(&mut self) {
        // The returned guard only chains control inputs; the prediction is done.
        self.filter.predict();

        #[cfg(test)]
        self.reference.predict();
    }

    /// Corrects the state with a measured distance and speed `z`.
    ///
    /// `minikalman` skips a correction if the innovation covariance is not positive
    /// definite, or if the innovation is NaN. The filter then keeps its prediction. This
    /// does not occur in practice: the innovation covariance is the state covariance plus
    /// a positive semidefinite matrix. The Python tool gives NaN states in that case.
    fn update(&mut self, observation: &mut Observation, z: [f64; 2]) {
        observation.measurement_vector_mut().apply(|m| {
            m[0] = z[0];
            m[1] = z[1];
        });

        // A skipped correction keeps the prediction, see above. The track counters do not
        // change, as in the Python tool.
        let _applied = self.filter.correct(observation).is_applied();
        self.num_updates += 1;

        #[cfg(test)]
        self.reference.update(z);
    }
}

impl Clone for KalmanFilter {
    fn clone(&self) -> Self {
        let mut filter = KalmanFilterBuilder::<2, f64>::default().build();

        filter
            .state_transition_mut()
            .as_mut_slice()
            .copy_from_slice(self.filter.state_transition().as_slice());
        filter
            .direct_process_noise_mut()
            .as_mut_slice()
            .copy_from_slice(self.filter.direct_process_noise().as_slice());
        filter
            .state_vector_mut()
            .as_mut_slice()
            .copy_from_slice(self.filter.state_vector().as_slice());
        filter
            .estimate_covariance_mut()
            .as_mut_slice()
            .copy_from_slice(self.filter.estimate_covariance().as_slice());

        Self {
            filter,
            #[cfg(test)]
            reference: self.reference.clone(),
            dead_reckoning_count: self.dead_reckoning_count,
            num_updates: self.num_updates,
            has_init: self.has_init,
        }
    }
}

impl fmt::Debug for KalmanFilter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("KalmanFilter")
            .field("x", &self.filter.state_vector().as_slice())
            .field("p", &self.filter.estimate_covariance().as_slice())
            .field("dead_reckoning_count", &self.dead_reckoning_count)
            .field("num_updates", &self.num_updates)
            .field("has_init", &self.has_init)
            .finish_non_exhaustive()
    }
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
        self.filters.iter().map(KalmanFilter::state)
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
        // shortcut: builds the observation buffers each frame. Keep them in the tracker
        // if the allocations show up in a profile.
        let mut observation = observation();
        let mut index = 0;

        while index < self.filters.len() {
            if self.step_filter(index, &mut observation, &mut distances, &mut velocities) {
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
        observation: &mut Observation,
        distances: &mut Vec<f64>,
        velocities: &mut Vec<f64>,
    ) -> bool {
        let limit = self.max_meas_state_diff_m;
        let filter = &mut self.filters[index];
        let (distance, _) = filter.state();
        // The gate uses the state before the prediction, the cost the state after it, as
        // exptool does (obstacle/_processors.py lines 486-490 and 505-510).
        let close: Vec<usize> = distances
            .iter()
            .enumerate()
            .filter(|(_, d)| (distance - *d).abs() < limit)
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
        filter.update(
            observation,
            [distances.remove(best), velocities.remove(best)],
        );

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
        let (distance, velocity) = self.filters[index].state();
        let cost = |i: usize| {
            let dv = (velocities[i] - velocity) / self.max_robot_speed;
            let dd = (distances[i] - distance) / self.max_meas_state_diff_m;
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

    /// Largest relative difference that the differential tests accept between the
    /// `minikalman` filters and the reference filters.
    const DIFFERENCE_TOLERANCE: f64 = 1e-11;

    /// Largest relative difference at a low sensitivity, where `S` is ill-conditioned. The
    /// tolerance of the golden test in `tests/obstacle.rs`.
    const ILL_CONDITIONED_TOLERANCE: f64 = 1e-6;

    /// Returns the largest difference between each `minikalman` filter of `tracker` and its
    /// reference filter, over the state and the covariance. Each difference is relative to
    /// the larger of 1 and the reference value.
    fn max_difference(tracker: &Tracker) -> f64 {
        let mut max = 0.0_f64;

        for filter in &tracker.filters {
            let actual = filter
                .filter
                .state_vector()
                .as_slice()
                .iter()
                .chain(filter.filter.estimate_covariance().as_slice());
            let expected = filter
                .reference
                .x
                .iter()
                .chain(filter.reference.p.as_flattened());

            for (a, e) in actual.zip(expected) {
                max = max.max((a - e).abs() / e.abs().max(1.0));
            }
        }

        max
    }

    /// Feeds the frames `(distances, velocities)` to a new tracker and returns the largest
    /// difference of [`max_difference`] over all frames.
    fn run_differential(
        config: &ProcessorConfig,
        update_rate: f64,
        frames: impl IntoIterator<Item = (Vec<f64>, Vec<f64>)>,
    ) -> f64 {
        let mut tracker = Tracker::new(config, update_rate);
        let mut max = 0.0_f64;

        for (distances, velocities) in frames {
            tracker.update(distances, velocities);
            max = max.max(max_difference(&tracker));
        }

        max
    }

    /// Returns a JSON array of numbers.
    fn numbers(value: &serde_json::Value) -> Vec<f64> {
        value
            .as_array()
            .expect("value is an array")
            .iter()
            .map(|v| v.as_f64().expect("value is a number"))
            .collect()
    }

    /// The tracker inputs of the obstacle golden scenarios agree with the reference filter.
    ///
    /// `obstacle_tracker.json` holds the targets that the processor gives to the tracker in
    /// `tests/obstacle.rs`, one list per sensor, recorded from the port.
    #[test]
    fn minikalman_matches_reference_on_golden_inputs() {
        let sensors: serde_json::Value =
            serde_json::from_str(include_str!("../../tests/fixtures/obstacle_tracker.json"))
                .expect("obstacle_tracker.json is valid");
        let mut max = 0.0_f64;

        for sensor in sensors.as_array().expect("value is an array") {
            let config = ProcessorConfig {
                sensitivity: sensor["sensitivity"].as_f64().expect("number"),
                dead_reckoning_duration_s: sensor["dead_reckoning_duration_s"]
                    .as_f64()
                    .expect("number"),
                max_robot_speed: sensor["max_robot_speed"].as_f64().expect("number"),
                ..ProcessorConfig::default()
            };
            let frames = sensor["frames"]
                .as_array()
                .expect("value is an array")
                .iter()
                .map(|f| (numbers(&f["distances"]), numbers(&f["velocities"])));
            let update_rate = sensor["update_rate"].as_f64().expect("number");

            max = max.max(run_differential(&config, update_rate, frames));
        }

        std::eprintln!("golden inputs: largest difference {max:e}");
        assert!(max <= DIFFERENCE_TOLERANCE, "{max:e}");
    }

    /// A deterministic pseudo-random generator (xorshift64*).
    struct Rng(u64);

    impl Rng {
        /// Returns a value in `[0, 1)`.
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            let bits = self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11;

            #[expect(clippy::cast_precision_loss, reason = "bits < 2^53, exact in f64")]
            let value = bits as f64;

            value / 9_007_199_254_740_992.0
        }
    }

    /// Returns `count` frames of up to 3 moving reflectors with noise, misses and clutter.
    fn random_frames(rng: &mut Rng, count: usize) -> Vec<(Vec<f64>, Vec<f64>)> {
        let mut reflectors = [(0.3, 0.05), (0.6, -0.1), (1.0, 0.0)];
        let dt = 0.05;

        (0..count)
            .map(|_| {
                let mut distances = Vec::new();
                let mut velocities = Vec::new();

                for (distance, velocity) in &mut reflectors {
                    *velocity += (rng.next() - 0.5) * 0.02;
                    *distance += *velocity * dt;

                    // A reflector shows in 80 % of the frames.
                    if rng.next() < 0.8 {
                        distances.push(*distance + (rng.next() - 0.5) * 0.01);
                        velocities.push(*velocity + (rng.next() - 0.5) * 0.05);
                    }
                }

                if rng.next() < 0.2 {
                    distances.push(rng.next() * 1.5);
                    velocities.push((rng.next() - 0.5) * 0.4);
                }

                (distances, velocities)
            })
            .collect()
    }

    /// Returns the largest difference of [`run_differential`] on 500 random frames for each
    /// sensitivity and the frame rates 5, 15 and 60 Hz.
    fn random_max_difference(rng: &mut Rng, sensitivities: &[f64]) -> f64 {
        let mut max = 0.0_f64;

        for &sensitivity in sensitivities {
            for update_rate in [5.0, 15.0, 60.0] {
                let config = ProcessorConfig {
                    sensitivity,
                    max_robot_speed: 0.3,
                    ..ProcessorConfig::default()
                };
                let frames = random_frames(rng, 500);

                max = max.max(run_differential(&config, update_rate, frames));
            }
        }

        max
    }

    /// Random measurement sequences agree with the reference filter.
    #[test]
    fn minikalman_matches_reference_on_random_inputs() {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
        let max = random_max_difference(&mut rng, &[0.5, 0.9, 1.0]);

        std::eprintln!("random inputs: largest difference {max:e}");
        assert!(max <= DIFFERENCE_TOLERANCE, "{max:e}");
    }

    /// Random measurement sequences at a low sensitivity agree with the reference filter
    /// to the tolerance of the golden test.
    ///
    /// The Python model puts the measurement variance into all 4 cells of `R`, so `R` has
    /// rank 1. After some updates, `P` is also close to rank 1, and only the process noise
    /// keeps `S = P + R` from singular. A low sensitivity makes the process noise small, so
    /// `S` is ill-conditioned. Then the rounding of the two inversions (`minikalman`
    /// factors `S`, the reference uses the adjugate) gives larger differences.
    #[test]
    fn minikalman_matches_reference_at_low_sensitivity() {
        let mut rng = Rng(0x2545_f491_4f6c_dd1d);
        let max = random_max_difference(&mut rng, &[0.0, 0.1]);

        std::eprintln!("random inputs, low sensitivity: largest difference {max:e}");
        assert!(max <= ILL_CONDITIONED_TOLERANCE, "{max:e}");
    }
}
