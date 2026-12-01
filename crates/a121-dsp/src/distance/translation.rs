//! Translation of a [`DetectorConfig`] into a session config and processor specs.
//!
//! Port of `acconeer.exptool.a121.algo.distance._translation` (Clear BSD, Copyright
//! Acconeer AB).
//!
//! The range splits into up to four parts, from near to far:
//!
//! - **close range**: in the direct leakage of profile 1. Needs leakage cancellation, a
//!   loopback subsweep for the phase reference, and its own group with 10 sweeps.
//! - **transition P1**: profile 1, from its leakage-free distance to that of profile 3.
//! - **transition P3**: profile 3, up to the leakage-free distance of the max profile.
//! - **max profile**: the max profile, in the remaining subsweeps of the far group.
//!
//! Each subsweep gets margins for the distance filter and, with CFAR, for the CFAR window.

use a121::{Prf, Profile, SensorConfig, SensorEntry, SensorGroup, SessionConfig, SubsweepConfig};

use super::processor::{MeasurementType, ProcessorConfig, ThresholdMethod, cfar_margin};
use super::{DetectorConfig, DistanceError};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, count_to_f64, distance_filter_edge_margin, envelope_fwhm_m,
    processing_gain, rlg_per_hwaas_db, select_prf, trunc_to_i64,
};
use crate::prelude::*;

/// Shortest distance without direct leakage per profile, in meters, without CFAR margin.
const MIN_LEAKAGE_FREE_DIST_M: [f64; 5] = [0.12, 0.28, 0.56, 0.76, 1.28];

/// Smallest number of points in the envelope width.
const MIN_POINTS_IN_ENVELOPE_FWHM: f64 = 4.0;

/// Valid step lengths below 24, ascending.
const VALID_STEP_LENGTHS: [u16; 8] = [1, 2, 3, 4, 6, 8, 12, 24];

/// Number of subsweeps in the far group.
const NUM_FAR_SUBSWEEPS: usize = 4;

/// Distance below which the HWAAS calculation uses 1 m, in meters.
const HWAAS_MIN_DISTANCE_M: f64 = 1.0;

/// Largest HWAAS value.
const MAX_HWAAS: u16 = 511;

/// Sweeps per frame of the close range group.
const CLOSE_RANGE_SWEEPS_PER_FRAME: u16 = 10;

/// One processor of the detector: which group and subsweeps it reads, and how.
#[derive(Debug, Clone, PartialEq)]
pub struct ProcessorSpec {
    /// Processor configuration.
    pub processor_config: ProcessorConfig,
    /// Index of the group in the session.
    pub group_index: usize,
    /// Indexes of the subsweeps in the sensor config of the group.
    pub subsweep_indexes: Vec<usize>,
}

/// The parts of the range that the detector measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "the fields are the independent flags of the Python RangeTypes"
)]
struct RangeTypes {
    /// Close range with leakage cancellation.
    close_range: bool,
    /// Profile 1 transition.
    transition_p1: bool,
    /// Profile 3 transition.
    transition_p3: bool,
    /// Max profile.
    max_profile: bool,
}

impl RangeTypes {
    /// Returns the number of transition parts.
    fn num_transitions(self) -> usize {
        usize::from(self.transition_p1) + usize::from(self.transition_p3)
    }

    /// Returns `true` if a transition part exists.
    fn any_transition(self) -> bool {
        self.transition_p1 || self.transition_p3
    }
}

/// Returns the session config of the detector, with one group entry per sensor.
///
/// # Errors
///
/// Returns the errors of [`DetectorConfig::validate`], [`DistanceError::NoPrf`] if no PRF
/// reaches the range, and [`DistanceError::SessionCapacity`] for more than 5 sensors.
pub fn session_config(
    config: &DetectorConfig,
    sensor_ids: &[u8],
) -> Result<SessionConfig, DistanceError> {
    config.validate()?;

    let range_types = range_types(config);
    let min_dist = leakage_free_min_dist(config);
    let prf = max_prf(config, range_types)?;
    let mut session = SessionConfig {
        update_rate: config.update_rate,
        ..SessionConfig::default()
    };

    if range_types.close_range {
        let close = close_range_subsweeps(config, range_types, &min_dist);
        push_group(
            &mut session,
            &sensor_config(&close, CLOSE_RANGE_SWEEPS_PER_FRAME)?,
            sensor_ids,
        )?;
    }

    let far = far_subsweeps(config, range_types, &min_dist, prf);

    if !far.is_empty() {
        push_group(&mut session, &sensor_config(&far, 1)?, sensor_ids)?;
    }

    Ok(session)
}

/// Returns the processor specs of the detector.
///
/// `num_far_subsweeps` is the number of subsweeps of the far group, see
/// [`num_far_subsweeps`].
#[must_use]
pub fn processor_specs(config: &DetectorConfig, num_far_subsweeps: usize) -> Vec<ProcessorSpec> {
    let range_types = range_types(config);
    let far_config = ProcessorConfig {
        threshold_method: config.threshold_method,
        fixed_threshold_value: config.fixed_threshold_value,
        fixed_strength_threshold_value: config.fixed_strength_threshold_value,
        threshold_sensitivity: config.threshold_sensitivity,
        reflector_shape: config.reflector_shape,
        ..ProcessorConfig::default()
    };
    let mut specs = Vec::new();

    if range_types.close_range {
        specs.push(ProcessorSpec {
            processor_config: ProcessorConfig {
                threshold_method: ThresholdMethod::Recorded,
                measurement_type: MeasurementType::CloseRange,
                threshold_sensitivity: config.threshold_sensitivity,
                reflector_shape: config.reflector_shape,
                ..ProcessorConfig::default()
            },
            group_index: 0,
            subsweep_indexes: vec![0, 1],
        });
    }

    let group_index = usize::from(range_types.close_range);
    let mut next = 0..num_far_subsweeps.min(NUM_FAR_SUBSWEEPS);
    let transitions = [range_types.transition_p1, range_types.transition_p3];

    for _ in transitions.into_iter().filter(|&t| t) {
        specs.push(ProcessorSpec {
            processor_config: far_config.clone(),
            group_index,
            subsweep_indexes: next.next().into_iter().collect(),
        });
    }

    if range_types.max_profile {
        specs.push(ProcessorSpec {
            processor_config: far_config,
            group_index,
            subsweep_indexes: next.collect(),
        });
    }

    specs
}

/// Returns the number of subsweeps in the far group of `session`: 0 without a far group.
#[must_use]
pub fn num_far_subsweeps(session: &SessionConfig, config: &DetectorConfig) -> usize {
    if range_types(config).close_range && session.groups.len() == 1 {
        return 0;
    }

    session
        .groups
        .last()
        .and_then(|group| group.first())
        .map_or(0, |entry| entry.config.subsweeps.len())
}

/// Returns `true` if the detector has a close range part.
#[must_use]
pub fn has_close_range(config: &DetectorConfig) -> bool {
    range_types(config).close_range
}

/// Returns a sensor config with `subsweeps` and `sweeps_per_frame`, defaults otherwise.
///
/// # Errors
///
/// Returns [`DistanceError::SessionCapacity`] for more than 4 subsweeps.
fn sensor_config(
    subsweeps: &[SubsweepConfig],
    sweeps_per_frame: u16,
) -> Result<SensorConfig, DistanceError> {
    let mut sensor = SensorConfig {
        sweeps_per_frame,
        ..SensorConfig::default()
    };
    sensor.subsweeps.clear();
    sensor
        .subsweeps
        .extend_from_slice(subsweeps)
        .map_err(|()| DistanceError::SessionCapacity)?;

    Ok(sensor)
}

/// Appends a group that runs `sensor` on all sensors.
fn push_group(
    session: &mut SessionConfig,
    sensor: &SensorConfig,
    sensor_ids: &[u8],
) -> Result<(), DistanceError> {
    let mut group = SensorGroup::new();

    for &sensor_id in sensor_ids {
        group
            .push(SensorEntry {
                sensor_id,
                config: sensor.clone(),
            })
            .map_err(|_| DistanceError::SessionCapacity)?;
    }

    session
        .groups
        .push(group)
        .map_err(|_| DistanceError::SessionCapacity)
}

/// Returns the index of a profile in per-profile tables.
fn profile_index(profile: Profile) -> usize {
    usize::from(profile.number() - 1)
}

/// Returns the shortest leakage-free distance per profile, plus the CFAR margin with CFAR.
fn leakage_free_min_dist(config: &DetectorConfig) -> [f64; 5] {
    let mut min_dist = MIN_LEAKAGE_FREE_DIST_M;

    if config.threshold_method == ThresholdMethod::Cfar {
        for profile in Profile::ALL {
            let step_length = limit_step_length(profile, config.max_step_length);
            min_dist[profile_index(profile)] += count_to_f64(cfar_margin(profile, step_length))
                * f64::from(step_length)
                * APPROX_BASE_STEP_LENGTH_M;
        }
    }

    min_dist
}

/// Returns the parts of the range that the detector measures.
fn range_types(config: &DetectorConfig) -> RangeTypes {
    let min_dist = leakage_free_min_dist(config);
    let p1_min = min_dist[profile_index(Profile::Profile1)];
    let mut types = RangeTypes::default();

    if config.start_m < p1_min {
        if config.close_range_leakage_cancellation {
            types.close_range = true;
        } else if config.max_profile == Profile::Profile1 {
            types.max_profile = true;
        } else {
            types.transition_p1 = true;
        }
    }

    if config.max_profile > Profile::Profile1 {
        let bounding = config.max_profile.min(Profile::Profile3);
        let range = (p1_min, min_dist[profile_index(bounding)]);
        types.transition_p1 |= overlaps_enough(config, range, Profile::Profile1);
    }

    if config.max_profile > Profile::Profile3 {
        let range = (
            min_dist[profile_index(Profile::Profile3)],
            min_dist[profile_index(config.max_profile)],
        );
        types.transition_p3 |= overlaps_enough(config, range, Profile::Profile3);
    }

    if min_dist[profile_index(config.max_profile)] < config.end_m {
        types.max_profile = true;
    }

    types
}

/// Returns `true` if the configured range overlaps `range` by a step of `profile` or more,
/// or by the whole configured range if that is shorter.
fn overlaps_enough(config: &DetectorConfig, range: (f64, f64), profile: Profile) -> bool {
    let step_length_m =
        f64::from(limit_step_length(profile, config.max_step_length)) * APPROX_BASE_STEP_LENGTH_M;
    let min_overlap = step_length_m.min(config.end_m - config.start_m);

    range_overlap((config.start_m, config.end_m), range).is_some_and(|o| o >= min_overlap)
}

/// Returns the length of the overlap of two ranges, or `None` if they do not overlap.
fn range_overlap(a: (f64, f64), b: (f64, f64)) -> Option<f64> {
    let (a_start, a_end) = (a.0.min(a.1), a.0.max(a.1));
    let (b_start, b_end) = (b.0.min(b.1), b.0.max(b.1));

    if a_start >= b_end || b_start >= a_end {
        return None;
    }

    let start = a_start.clamp(b_start, b_end);
    let end = a_end.clamp(b_start, b_end);

    Some((end - start).abs())
}

/// Returns the longest valid step length for `profile` that keeps 4 points in the envelope
/// width and does not exceed `user_limit`.
fn limit_step_length(profile: Profile, user_limit: Option<u16>) -> u16 {
    let fwhm_points = envelope_fwhm_m(profile) / APPROX_BASE_STEP_LENGTH_M;
    let own_limit =
        u16::try_from(trunc_to_i64(fwhm_points / MIN_POINTS_IN_ENVELOPE_FWHM)).unwrap_or(u16::MAX);
    let limit = user_limit.map_or(own_limit, |user| user.min(own_limit));
    let largest = VALID_STEP_LENGTHS[VALID_STEP_LENGTHS.len() - 1];

    if limit < largest {
        // A limit of 0 is rejected by the validation, so a valid step length exists.
        VALID_STEP_LENGTHS
            .into_iter()
            .rev()
            .find(|&step| step <= limit)
            .unwrap_or(1)
    } else {
        limit / largest * largest
    }
}

/// Converts `distance_m` to a point, rounded down to a multiple of `step_length`.
///
/// The point is counted from the rounded start point, so all points of a subsweep stay on
/// one grid.
fn m_to_point(start_m: f64, distance_m: f64, step_length: u16) -> i32 {
    let start_point = (start_m / APPROX_BASE_STEP_LENGTH_M).round_ties_even();
    let point =
        ((distance_m - start_m) / APPROX_BASE_STEP_LENGTH_M + start_point).round_ties_even();
    let point = i32::try_from(trunc_to_i64(point)).unwrap_or(i32::MAX);
    let step = i32::from(step_length);

    point.div_euclid(step) * step
}

/// Returns the HWAAS that reaches the signal quality at `distance_m`, from 1 to 511.
fn hwaas(config: &DetectorConfig, profile: Profile, step_length: u16, distance_m: f64) -> u16 {
    let distance_m = distance_m.max(HWAAS_MIN_DISTANCE_M);
    // The Python tool subtracts log10 of the gain, not 10 * log10. Kept for equal configs.
    let rlg = config.signal_quality + config.reflector_shape.exponent() * 10.0 * distance_m.log10()
        - processing_gain(profile, step_length).log10();
    let hwaas = 10.0_f64
        .powf((rlg - rlg_per_hwaas_db(profile)) / 10.0)
        .round_ties_even();

    u16::try_from(trunc_to_i64(hwaas).clamp(1, i64::from(MAX_HWAAS))).unwrap_or(MAX_HWAAS)
}

/// Returns the CFAR margin in base points, or 0 without CFAR.
fn cfar_margin_points(config: &DetectorConfig, profile: Profile, step_length: u16) -> i32 {
    if config.threshold_method != ThresholdMethod::Cfar {
        return 0;
    }

    let margin = i32::try_from(cfar_margin(profile, step_length)).unwrap_or(i32::MAX);

    margin * i32::from(step_length)
}

/// Returns the filter margin of `profile` in base points.
fn filter_margin_points(profile: Profile, step_length: u16) -> i32 {
    let margin = i32::try_from(distance_filter_edge_margin(profile, step_length)).unwrap_or(0);

    margin * i32::from(step_length)
}

/// Returns the left and right margins of the close range subsweep, in base points.
fn close_range_margins(step_length: u16, types: RangeTypes) -> (i32, i32) {
    let margin = filter_margin_points(Profile::Profile1, step_length);
    let right = if types.any_transition() {
        2 * margin
    } else {
        margin
    };

    (margin, right)
}

/// Returns the left and right margins of the profile 1 transition, in base points.
fn transition_p1_margins(step_length: u16, types: RangeTypes) -> (i32, i32) {
    let margin = filter_margin_points(Profile::Profile1, step_length);
    let left = if types.close_range {
        2 * margin
    } else {
        margin
    };

    (left, margin)
}

/// Returns the left and right margins of the profile 3 transition, in base points.
fn transition_p3_margins(step_length: u16, types: RangeTypes) -> (i32, i32) {
    let margin = filter_margin_points(Profile::Profile3, step_length);
    let left = if types.transition_p1 || types.close_range {
        2 * margin
    } else {
        margin
    };

    (left, margin)
}

/// Returns the left and right margins of the max profile part, in base points.
fn max_profile_margins(step_length: u16, profile: Profile, types: RangeTypes) -> (i32, i32) {
    let margin = filter_margin_points(profile, step_length);
    let left = if types.close_range || types.any_transition() {
        2 * margin
    } else {
        margin
    };

    (left, margin)
}

/// Returns the subsweeps of the close range group: a loopback subsweep for the phase
/// reference and a profile 1 subsweep for the distances.
fn close_range_subsweeps(
    config: &DetectorConfig,
    types: RangeTypes,
    min_dist: &[f64; 5],
) -> [SubsweepConfig; 2] {
    let end_m = config.end_m.min(min_dist[profile_index(Profile::Profile1)]);
    let step_length = limit_step_length(Profile::Profile1, config.max_step_length);
    let (left, right) = close_range_margins(step_length, types);
    let end_point = m_to_point(config.start_m, end_m, step_length) + right;
    let hwaas = hwaas(
        config,
        Profile::Profile1,
        step_length,
        f64::from(end_point) * APPROX_BASE_STEP_LENGTH_M,
    );
    let start_point = m_to_point(config.start_m, config.start_m, step_length) - left;

    let loopback = SubsweepConfig {
        start_point: 0,
        num_points: 1,
        step_length: 1,
        profile: Profile::Profile4,
        hwaas,
        receiver_gain: 15,
        enable_loopback: true,
        ..detector_subsweep(Prf::Prf15_6MHz)
    };
    let close = SubsweepConfig {
        start_point,
        num_points: num_points(start_point, end_point, step_length),
        step_length,
        profile: Profile::Profile1,
        hwaas,
        receiver_gain: 5,
        ..detector_subsweep(Prf::Prf15_6MHz)
    };

    [loopback, close]
}

/// Returns a subsweep with the switches that all detector subsweeps share.
fn detector_subsweep(prf: Prf) -> SubsweepConfig {
    SubsweepConfig {
        receiver_gain: 10,
        phase_enhancement: true,
        iq_imbalance_compensation: true,
        prf,
        ..SubsweepConfig::default()
    }
}

/// Returns the number of points from `start_point` to `end_point`.
fn num_points(start_point: i32, end_point: i32, step_length: u16) -> u16 {
    let points = (end_point - start_point) / i32::from(step_length);

    u16::try_from(points).unwrap_or(0)
}

/// A part of the range with one profile, before the margins.
#[derive(Debug, Clone, Copy)]
struct Part {
    /// Profile of the part.
    profile: Profile,
    /// Start of the part, in meters.
    start_m: f64,
    /// End of the part, in meters.
    end_m: f64,
    /// Left and right margins, in base points.
    margins: (i32, i32),
}

/// Returns the subsweeps of the far group.
fn far_subsweeps(
    config: &DetectorConfig,
    types: RangeTypes,
    min_dist: &[f64; 5],
    prf: Prf,
) -> Vec<SubsweepConfig> {
    let mut subsweeps: Vec<SubsweepConfig> = transition_parts(config, types, min_dist)
        .into_iter()
        .map(|part| transition_subsweep(config, part, prf))
        .collect();

    if types.max_profile {
        let room = NUM_FAR_SUBSWEEPS - types.num_transitions();
        subsweeps.extend(max_profile_subsweeps(config, types, min_dist, prf, room));
    }

    subsweeps
}

/// Returns the transition parts of the range.
fn transition_parts(config: &DetectorConfig, types: RangeTypes, min_dist: &[f64; 5]) -> Vec<Part> {
    let mut parts = Vec::new();

    if types.transition_p1 {
        let bounding = config.max_profile.min(Profile::Profile3);
        let closest = !types.close_range;
        let start_m = if closest {
            config.start_m
        } else {
            config
                .start_m
                .max(min_dist[profile_index(Profile::Profile1)])
        };
        let step_length = limit_step_length(Profile::Profile1, config.max_step_length);

        parts.push(Part {
            profile: Profile::Profile1,
            start_m,
            end_m: config.end_m.min(min_dist[profile_index(bounding)]),
            margins: transition_p1_margins(step_length, types),
        });
    }

    if types.transition_p3 {
        let step_length = limit_step_length(Profile::Profile3, config.max_step_length);

        parts.push(Part {
            profile: Profile::Profile3,
            start_m: config
                .start_m
                .max(min_dist[profile_index(Profile::Profile3)]),
            end_m: config
                .end_m
                .min(min_dist[profile_index(config.max_profile)]),
            margins: transition_p3_margins(step_length, types),
        });
    }

    parts
}

/// Returns the single subsweep of a transition part.
fn transition_subsweep(config: &DetectorConfig, part: Part, prf: Prf) -> SubsweepConfig {
    let step_length = limit_step_length(part.profile, config.max_step_length);
    let cfar = cfar_margin_points(config, part.profile, step_length);
    let marginless_start = m_to_point(part.start_m, part.start_m, step_length);
    let mut marginless_end = m_to_point(part.start_m, part.end_m, step_length);

    if marginless_start == marginless_end {
        marginless_end += i32::from(step_length);
    }

    let start_point = marginless_start - part.margins.0 - cfar;
    let end_point = marginless_end + part.margins.1 + cfar;
    let end_m = f64::from(marginless_end) * APPROX_BASE_STEP_LENGTH_M;

    SubsweepConfig {
        start_point,
        num_points: num_points(start_point, end_point, step_length),
        step_length,
        profile: part.profile,
        hwaas: hwaas(config, part.profile, step_length, end_m),
        ..detector_subsweep(prf)
    }
}

/// Returns the subsweeps of the max profile part, at most `room` of them.
///
/// The part splits into equal subsweeps. Subsweeps that round to the same point merge.
fn max_profile_subsweeps(
    config: &DetectorConfig,
    types: RangeTypes,
    min_dist: &[f64; 5],
    prf: Prf,
    room: usize,
) -> Vec<SubsweepConfig> {
    let profile = config.max_profile;
    let closest = !(types.close_range || types.any_transition());
    let start_m = if closest {
        config.start_m
    } else {
        config.start_m.max(min_dist[profile_index(profile)])
    };
    let step_length = limit_step_length(profile, config.max_step_length);
    let (left, right) = max_profile_margins(step_length, profile, types);
    let cfar = cfar_margin_points(config, profile, step_length);
    let breakpoints = max_profile_breakpoints(start_m, config.end_m, step_length, room);
    let last = breakpoints.len().saturating_sub(2);

    breakpoints
        .windows(2)
        .enumerate()
        .map(|(i, pair)| {
            let start_point = if i == 0 {
                pair[0] - (left + cfar)
            } else {
                pair[0]
            };
            let end_point = if i == last {
                pair[1] + (right + cfar)
            } else {
                pair[1]
            };
            let end_m = f64::from(pair[1]) * APPROX_BASE_STEP_LENGTH_M;

            SubsweepConfig {
                start_point,
                num_points: num_points(start_point, end_point, step_length),
                step_length,
                profile,
                hwaas: hwaas(config, profile, step_length, end_m),
                ..detector_subsweep(prf)
            }
        })
        .collect()
}

/// Returns `room + 1` evenly spaced breakpoints from `start_m` to `end_m`, in points,
/// without duplicates after the first.
fn max_profile_breakpoints(start_m: f64, end_m: f64, step_length: u16, room: usize) -> Vec<i32> {
    let step = (end_m - start_m) / count_to_f64(room.max(1));
    let mut rest: Vec<i32> = (1..=room)
        .map(|i| {
            if i == room {
                end_m
            } else {
                count_to_f64(i) * step + start_m
            }
        })
        .map(|m| m_to_point(start_m, m, step_length))
        .collect();
    rest.sort_unstable();
    rest.dedup();

    let mut breakpoints = vec![m_to_point(start_m, start_m, step_length)];
    breakpoints.extend(rest);

    breakpoints
}

/// Returns the farthest measured distance in meters and its profile.
fn furthest_measurement(config: &DetectorConfig, types: RangeTypes) -> (f64, Profile) {
    let (profile, right_margin, cfar) = if types.max_profile {
        let profile = config.max_profile;
        let step = limit_step_length(profile, config.max_step_length);
        let (_, right) = max_profile_margins(step, profile, types);
        (profile, right, cfar_margin_points(config, profile, step))
    } else if types.transition_p3 {
        let step = limit_step_length(Profile::Profile3, config.max_step_length);
        let (_, right) = transition_p3_margins(step, types);
        (
            Profile::Profile3,
            right,
            cfar_margin_points(config, Profile::Profile3, step),
        )
    } else if types.transition_p1 {
        let step = limit_step_length(Profile::Profile1, config.max_step_length);
        let (_, right) = transition_p1_margins(step, types);
        (
            Profile::Profile1,
            right,
            cfar_margin_points(config, Profile::Profile1, step),
        )
    } else {
        let step = limit_step_length(Profile::Profile1, config.max_step_length);
        let (_, right) = close_range_margins(step, types);
        (Profile::Profile1, right, 0)
    };

    let distance_m = config.end_m + f64::from(right_margin + cfar) * APPROX_BASE_STEP_LENGTH_M;

    (distance_m, profile)
}

/// Returns the highest PRF that reaches the farthest measured distance.
fn max_prf(config: &DetectorConfig, types: RangeTypes) -> Result<Prf, DistanceError> {
    let (distance_m, profile) = furthest_measurement(config, types);

    select_prf(distance_m, profile).ok_or(DistanceError::NoPrf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_length_limits() {
        assert_eq!(limit_step_length(Profile::Profile1, None), 4);
        assert_eq!(limit_step_length(Profile::Profile3, None), 12);
        assert_eq!(limit_step_length(Profile::Profile5, None), 24);
        assert_eq!(limit_step_length(Profile::Profile5, Some(5)), 4);
        assert_eq!(limit_step_length(Profile::Profile5, Some(100)), 24);
    }

    #[test]
    fn meters_to_points() {
        assert_eq!(m_to_point(0.25, 0.25, 4), 100);
        assert_eq!(m_to_point(0.25, 3.0, 24), 1200);
        assert_eq!(m_to_point(0.25, 0.261, 4), 104);
    }

    #[test]
    fn default_session_is_valid() {
        let session = session_config(&DetectorConfig::default(), &[1]).unwrap();
        assert_eq!(session.validate(), Ok(()));
    }
}
