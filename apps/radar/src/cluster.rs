//! Grouping of CFAR targets that belong to one object.
//!
//! An extended target such as a person gives many local peaks on the range-Doppler map:
//! body parts move at different speeds and lie at slightly different distances. The
//! clustering links two targets if they are close in distance *and* in velocity, and
//! takes the connected components of these links (single linkage, as DBSCAN with a minimum
//! of one point). Each cluster becomes one target for the tracker.

use crate::Target;

/// Parameters of [`cluster_targets`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClusterConfig {
    /// Largest distance difference of two linked targets, in meters.
    pub range_gate_m: f32,
    /// Largest velocity difference of two linked targets, in meters per second.
    pub velocity_gate_mps: f32,
}

impl Default for ClusterConfig {
    fn default() -> Self {
        Self {
            // Tuned on a recording of one person walking at 0.3 to 1.0 m: the person gives
            // more than one cluster in 14 of 139 frames with targets.
            range_gate_m: 0.3,
            velocity_gate_mps: 0.5,
        }
    }
}

/// Groups targets into clusters and returns one target per cluster, strongest first.
///
/// Two targets are linked if their distances differ by at most
/// [`ClusterConfig::range_gate_m`] and their velocities by at most
/// [`ClusterConfig::velocity_gate_mps`]. A cluster is a connected component of links, so
/// a chain of close targets forms one cluster. Gates of 0 keep every target on its own.
///
/// The distance and velocity of a cluster are the power-weighted means of its targets.
/// The SNR, row and column are those of its strongest target.
///
/// The work is quadratic in the number of targets. CFAR with the peak test gives at most a
/// few tens of targets per frame.
// shortcut: velocity is not wrapped at the edge of the Doppler axis; wrap it if targets near ±v_max split.
#[must_use]
pub fn cluster_targets(targets: &[Target], config: &ClusterConfig) -> Vec<Target> {
    let labels = component_labels(targets, *config);
    let clusters = labels.iter().copied().max().map_or(0, |m| m + 1);

    let mut out: Vec<Target> = (0..clusters)
        .filter_map(|label| {
            let members = targets
                .iter()
                .zip(&labels)
                .filter(|&(_, &l)| l == label)
                .map(|(t, _)| t);
            merge(members)
        })
        .collect();
    out.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));

    out
}

/// Returns `true` if two targets are closer than both gates.
///
/// The comparison is strict, so a gate of 0 links nothing, not even identical targets.
fn linked(a: &Target, b: &Target, config: ClusterConfig) -> bool {
    (a.distance_m - b.distance_m).abs() < config.range_gate_m
        && (a.velocity_mps - b.velocity_mps).abs() < config.velocity_gate_mps
}

/// Returns the cluster label of each target. Labels count up from 0 without gaps.
///
/// Uses a flood fill with an explicit stack, so the depth does not grow with the input.
fn component_labels(targets: &[Target], config: ClusterConfig) -> Vec<usize> {
    let mut labels: Vec<Option<usize>> = vec![None; targets.len()];
    let mut next = 0;
    let mut stack = Vec::new();

    for start in 0..targets.len() {
        if labels[start].is_some() {
            continue;
        }

        labels[start] = Some(next);
        stack.push(start);
        while let Some(i) = stack.pop() {
            for (j, label) in labels.iter_mut().enumerate() {
                if label.is_none() && linked(&targets[i], &targets[j], config) {
                    *label = Some(next);
                    stack.push(j);
                }
            }
        }

        next += 1;
    }

    labels
        .into_iter()
        .map(|l| l.expect("the flood fill labels every target"))
        .collect()
}

/// Merges the targets of one cluster into one target. Returns `None` for no targets.
fn merge<'a>(members: impl Iterator<Item = &'a Target> + Clone) -> Option<Target> {
    let strongest = members
        .clone()
        .max_by(|a, b| a.snr_db.total_cmp(&b.snr_db))?;

    let mut weight_sum = 0.0;
    let mut distance_sum = 0.0;
    let mut velocity_sum = 0.0;
    for target in members {
        // Relative to the strongest member, so the weights stay in (0, 1] and never overflow.
        let weight = 10.0_f32.powf((target.snr_db - strongest.snr_db) / 10.0);
        weight_sum += weight;
        distance_sum += weight * target.distance_m;
        velocity_sum += weight * target.velocity_mps;
    }

    Some(Target {
        distance_m: distance_sum / weight_sum,
        velocity_mps: velocity_sum / weight_sum,
        ..*strongest
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a target at a distance and velocity with an SNR.
    fn target(distance_m: f32, velocity_mps: f32, snr_db: f32) -> Target {
        Target {
            distance_m,
            velocity_mps,
            snr_db,
            row: 0,
            col: 0,
        }
    }

    #[test]
    fn empty_input_has_no_clusters() {
        assert_eq!(cluster_targets(&[], &ClusterConfig::default()), Vec::new());
    }

    #[test]
    fn merges_one_person_into_one_target() {
        // Body parts: a chain of peaks within the gates of each other.
        let targets = [
            target(0.80, 0.50, 20.0),
            target(0.85, 0.30, 15.0),
            target(0.75, 0.70, 15.0),
            target(0.95, 0.20, 10.0),
            target(0.70, 0.90, 10.0),
        ];

        let clusters = cluster_targets(&targets, &ClusterConfig::default());

        assert_eq!(clusters.len(), 1);
        assert!((clusters[0].snr_db - 20.0).abs() < f32::EPSILON);
        // The power weighting pulls the centroid toward the strongest peak.
        assert!((clusters[0].distance_m - 0.81).abs() < 0.01, "{clusters:?}");
        assert!(
            (clusters[0].velocity_mps - 0.49).abs() < 0.02,
            "{clusters:?}"
        );
    }

    #[test]
    fn keeps_separate_objects_apart() {
        let targets = [
            target(0.40, 0.50, 18.0),
            // Same velocity, far in distance.
            target(1.00, 0.50, 20.0),
            // Same distance, opposite velocity.
            target(0.40, -0.50, 12.0),
        ];

        let clusters = cluster_targets(&targets, &ClusterConfig::default());

        assert_eq!(clusters.len(), 3);
        let snrs: Vec<f32> = clusters.iter().map(|c| c.snr_db).collect();
        assert_eq!(snrs, [20.0, 18.0, 12.0]);
        assert!((clusters[1].distance_m - 0.40).abs() < f32::EPSILON);
    }

    #[test]
    fn zero_gates_keep_every_target() {
        let targets = [target(0.80, 0.50, 20.0), target(0.80, 0.50, 15.0)];
        let config = ClusterConfig {
            range_gate_m: 0.0,
            velocity_gate_mps: 0.0,
        };

        assert_eq!(cluster_targets(&targets, &config).len(), 2);
    }

    #[test]
    fn keeps_row_and_column_of_the_strongest_target() {
        let mut weak = target(0.80, 0.50, 10.0);
        weak.col = 3;
        let mut strong = target(0.85, 0.50, 20.0);
        strong.col = 7;

        let clusters = cluster_targets(&[weak, strong], &ClusterConfig::default());

        assert_eq!(clusters.len(), 1);
        assert_eq!(clusters[0].col, 7);
    }
}
