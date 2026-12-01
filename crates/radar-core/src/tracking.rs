//! Multi-target tracking of CFAR targets with one Kalman filter per track.
//!
//! Each track is a constant-velocity filter (minikalman) on the state `[distance,
//! velocity]`. The radar measures both directly: distance from the range bin, radial
//! velocity from the Doppler bin. So the observation matrix is the identity.
//!
//! ```mermaid
//! flowchart LR
//!     Predict[predict all tracks by dt] --> Gate[gate: Mahalanobis distance ≤ gate]
//!     Gate --> Assign[assign closest pairs first]
//!     Assign --> Correct[correct assigned tracks]
//!     Assign --> Miss[count misses of unassigned tracks]
//!     Assign --> Spawn[new tentative tracks from unassigned targets]
//!     Miss --> Prune[drop tracks with too many misses]
//! ```

use std::collections::VecDeque;

use minikalman::prelude::*;
use minikalman::regular::builder::{
    KalmanFilterBuilder, KalmanFilterObservationType, KalmanFilterType,
};

use crate::Target;

/// Kalman filter of one track: state `[distance m, velocity m/s]`.
type Filter = KalmanFilterType<2, f32>;

/// Observation of one track: measures `[distance m, velocity m/s]`.
type Observation = KalmanFilterObservationType<2, 2, f32>;

/// Parameters of the [`Tracker`].
#[derive(Debug, Clone, PartialEq)]
pub struct TrackerConfig {
    /// Largest squared Mahalanobis distance for a target to join a track.
    /// 9.21 is the 99 % quantile of a chi-squared distribution with 2 degrees of freedom.
    pub gate: f32,
    /// Hits a new track needs to become confirmed.
    pub confirm_hits: u8,
    /// Frames in a row without a hit after which a track is dropped.
    pub max_misses: u8,
    /// Standard deviation of the target acceleration, in m/s². Process noise.
    pub acceleration_sigma: f32,
    /// Standard deviation of a distance measurement, in meters.
    pub distance_sigma_m: f32,
    /// Standard deviation of a velocity measurement, in m/s.
    pub velocity_sigma_mps: f32,
    /// Largest number of tracks. Unassigned targets beyond it are ignored.
    pub max_tracks: usize,
    /// Number of past positions kept per track.
    pub history: usize,
}

impl Default for TrackerConfig {
    fn default() -> Self {
        Self {
            gate: 9.21,
            confirm_hits: 3,
            max_misses: 5,
            acceleration_sigma: 3.0,
            distance_sigma_m: 0.03,
            velocity_sigma_mps: 0.08,
            max_tracks: 16,
            history: 100,
        }
    }
}

/// A track as the views show it.
#[derive(Debug, Clone, PartialEq)]
pub struct Track {
    /// Unique ID within the tracker's lifetime.
    pub id: u32,
    /// Estimated distance, in meters.
    pub distance_m: f32,
    /// Estimated radial velocity, in m/s. Positive values move away.
    pub velocity_mps: f32,
    /// The track had enough hits to count as a real target.
    pub confirmed: bool,
    /// Frames in a row without a hit.
    pub misses: u8,
    /// Past estimates as `(time s, distance m)`, oldest first.
    pub history: Vec<(f32, f32)>,
}

/// State of one track.
struct TrackState {
    /// Track ID.
    id: u32,
    /// The Kalman filter.
    filter: Filter,
    /// The observation, with the measurement noise.
    observation: Observation,
    /// Number of hits since the start, saturating.
    hits: u8,
    /// Frames in a row without a hit.
    misses: u8,
    /// Past estimates as `(time s, distance m)`.
    history: VecDeque<(f32, f32)>,
}

impl TrackState {
    /// Starts a track at a target.
    fn new(id: u32, target: &Target, config: &TrackerConfig) -> Self {
        let builder = KalmanFilterBuilder::<2, f32>::default();
        let mut filter = builder.build();
        let mut observation = builder.observations().build::<2>();
        let (r_var, v_var) = measurement_variances(config);

        filter.state_vector_mut().apply(|x| {
            x[0] = target.distance_m;
            x[1] = target.velocity_mps;
        });
        filter.estimate_covariance_mut().apply(|p| {
            p.set_zero();
            p.set_at(0, 0, 4.0 * r_var);
            p.set_at(1, 1, 4.0 * v_var);
        });
        observation
            .observation_matrix_mut()
            .apply(SquareMatrixMut::make_identity);
        observation.measurement_noise_covariance_mut().apply(|r| {
            r.set_zero();
            r.set_at(0, 0, r_var);
            r.set_at(1, 1, v_var);
        });

        Self {
            id,
            filter,
            observation,
            hits: 1,
            misses: 0,
            history: VecDeque::new(),
        }
    }

    /// Predicts the state `dt` seconds ahead with a constant-velocity model.
    fn predict(&mut self, dt: f32, acceleration_sigma: f32) {
        let q = acceleration_sigma * acceleration_sigma;

        self.filter.state_transition_mut().apply(|f| {
            f.make_identity();
            f.set_at(0, 1, dt);
        });
        self.filter.direct_process_noise_mut().apply(|m| {
            m.set_at(0, 0, q * dt.powi(4) / 4.0);
            m.set_at(0, 1, q * dt.powi(3) / 2.0);
            m.set_at(1, 0, q * dt.powi(3) / 2.0);
            m.set_at(1, 1, q * dt * dt);
        });

        // The prediction runs in `predict`; the returned guard only chains controls.
        self.filter.predict();
    }

    /// Returns the squared Mahalanobis distance of a target to the predicted state,
    /// with `S = P + R` (the observation matrix is the identity).
    fn gate_distance(&self, target: &Target, config: &TrackerConfig) -> f32 {
        let x = self.filter.state_vector();
        let p = self.filter.estimate_covariance();
        let (r_var, v_var) = measurement_variances(config);

        let y = [target.distance_m - x[0], target.velocity_mps - x[1]];
        let s = [
            [p.get_at(0, 0) + r_var, p.get_at(0, 1)],
            [p.get_at(1, 0), p.get_at(1, 1) + v_var],
        ];
        let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
        if det <= f32::EPSILON {
            return f32::INFINITY;
        }

        (y[0] * y[0] * s[1][1] - y[0] * y[1] * (s[0][1] + s[1][0]) + y[1] * y[1] * s[0][0]) / det
    }

    /// Corrects the track with an assigned target.
    fn correct(&mut self, target: &Target) {
        self.observation.measurement_vector_mut().apply(|z| {
            z[0] = target.distance_m;
            z[1] = target.velocity_mps;
        });
        // A failed correction (singular S) keeps the prediction, which is the safe fallback.
        self.filter.correct(&mut self.observation);
        self.hits = self.hits.saturating_add(1);
        self.misses = 0;
    }

    /// Records the current estimate in the history.
    fn record(&mut self, time_s: f32, limit: usize) {
        self.history
            .push_back((time_s, self.filter.state_vector()[0]));
        while self.history.len() > limit {
            self.history.pop_front();
        }
    }

    /// Returns the view of this track.
    fn to_track(&self, confirm_hits: u8) -> Track {
        let x = self.filter.state_vector();

        Track {
            id: self.id,
            distance_m: x[0],
            velocity_mps: x[1],
            confirmed: self.hits >= confirm_hits,
            misses: self.misses,
            history: self.history.iter().copied().collect(),
        }
    }
}

/// Returns the measurement variances `(distance m², velocity (m/s)²)`.
fn measurement_variances(config: &TrackerConfig) -> (f32, f32) {
    (
        config.distance_sigma_m * config.distance_sigma_m,
        config.velocity_sigma_mps * config.velocity_sigma_mps,
    )
}

/// Tracks CFAR targets over frames.
pub struct Tracker {
    /// Parameters.
    config: TrackerConfig,
    /// Live tracks.
    tracks: Vec<TrackState>,
    /// ID of the next new track.
    next_id: u32,
    /// Time since the start, in seconds.
    time_s: f32,
}

impl Tracker {
    /// Creates a tracker without tracks.
    #[must_use]
    pub fn new(config: TrackerConfig) -> Self {
        Self {
            config,
            tracks: Vec::new(),
            next_id: 1,
            time_s: 0.0,
        }
    }

    /// Advances all tracks by `dt_s` seconds and feeds the targets of one frame.
    ///
    /// Returns all live tracks, confirmed ones first. A `dt_s` that is not positive
    /// and finite skips the prediction.
    pub fn update(&mut self, dt_s: f32, targets: &[Target]) -> Vec<Track> {
        if dt_s.is_finite() && dt_s > 0.0 {
            self.time_s += dt_s;
            for track in &mut self.tracks {
                track.predict(dt_s, self.config.acceleration_sigma);
            }
        }

        let assigned = self.associate(targets);
        self.spawn(targets, &assigned);
        self.prune_and_record();

        let mut out: Vec<Track> = self
            .tracks
            .iter()
            .map(|t| t.to_track(self.config.confirm_hits))
            .collect();
        out.sort_by_key(|t| (!t.confirmed, t.id));

        out
    }

    /// Assigns targets to tracks, closest pairs first, and corrects or ages the tracks.
    /// Returns which targets were assigned.
    fn associate(&mut self, targets: &[Target]) -> Vec<bool> {
        let mut pairs: Vec<(f32, usize, usize)> = Vec::new();
        for (ti, track) in self.tracks.iter().enumerate() {
            for (mi, target) in targets.iter().enumerate() {
                let d = track.gate_distance(target, &self.config);
                if d <= self.config.gate {
                    pairs.push((d, ti, mi));
                }
            }
        }

        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut track_hit = vec![false; self.tracks.len()];
        let mut target_used = vec![false; targets.len()];

        for (_, ti, mi) in pairs {
            if track_hit[ti] || target_used[mi] {
                continue;
            }

            self.tracks[ti].correct(&targets[mi]);
            track_hit[ti] = true;
            target_used[mi] = true;
        }

        for (track, hit) in self.tracks.iter_mut().zip(track_hit) {
            if !hit {
                track.misses = track.misses.saturating_add(1);
            }
        }

        target_used
    }

    /// Starts tentative tracks for unassigned targets, up to the track limit.
    fn spawn(&mut self, targets: &[Target], assigned: &[bool]) {
        for (target, &used) in targets.iter().zip(assigned) {
            if used || self.tracks.len() >= self.config.max_tracks {
                continue;
            }

            self.tracks
                .push(TrackState::new(self.next_id, target, &self.config));
            self.next_id = self.next_id.wrapping_add(1);
        }
    }

    /// Drops lost tracks and records the estimates of the others.
    fn prune_and_record(&mut self) {
        let config = &self.config;
        // A tentative track dies on its first miss; a confirmed one after `max_misses`.
        self.tracks.retain(|t| {
            let limit = if t.hits >= config.confirm_hits {
                config.max_misses
            } else {
                1
            };
            t.misses < limit
        });

        for track in &mut self.tracks {
            track.record(self.time_s, config.history);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a target at a distance and velocity.
    fn target(distance_m: f32, velocity_mps: f32) -> Target {
        Target {
            distance_m,
            velocity_mps,
            snr_db: 20.0,
            row: 0,
            col: 0,
        }
    }

    #[test]
    #[expect(
        clippy::cast_precision_loss,
        reason = "frame index below 30, exact in f32"
    )]
    fn follows_a_moving_target() {
        let mut tracker = Tracker::new(TrackerConfig::default());
        let dt = 0.1;
        let mut tracks = Vec::new();

        for frame in 0..20 {
            let distance = 0.5 + 0.4 * dt * frame as f32;
            // Alternate a small error to simulate measurement noise.
            let noise = if frame % 2 == 0 { 0.01 } else { -0.01 };
            tracks = tracker.update(dt, &[target(distance + noise, 0.4)]);
        }

        assert_eq!(tracks.len(), 1);
        let track = &tracks[0];
        assert!(track.confirmed);
        assert_eq!(track.id, 1);
        assert!((track.distance_m - 1.26).abs() < 0.03, "{track:?}");
        assert!((track.velocity_mps - 0.4).abs() < 0.05, "{track:?}");
    }

    #[test]
    fn separates_two_targets_and_drops_lost_ones() {
        let mut tracker = Tracker::new(TrackerConfig::default());

        for _ in 0..5 {
            tracker.update(0.1, &[target(0.5, 0.0), target(1.2, -0.5)]);
        }

        let tracks = tracker.update(0.1, &[target(0.5, 0.0), target(1.15, -0.5)]);
        assert_eq!(tracks.iter().filter(|t| t.confirmed).count(), 2);

        let mut tracks = Vec::new();
        for _ in 0..6 {
            tracks = tracker.update(0.1, &[target(0.5, 0.0)]);
        }

        assert_eq!(tracks.len(), 1);
        assert!((tracks[0].distance_m - 0.5).abs() < 0.02);
    }

    #[test]
    fn single_hit_does_not_confirm() {
        let mut tracker = Tracker::new(TrackerConfig::default());
        let tracks = tracker.update(0.1, &[target(0.8, 0.2)]);
        assert_eq!(tracks.len(), 1);
        assert!(!tracks[0].confirmed);
        assert_eq!(tracker.update(0.1, &[]), Vec::new());
    }
}
