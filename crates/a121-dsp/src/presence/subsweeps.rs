//! Automatic subsweeps of the presence detector: profile and HWAAS per part of the range.
//!
//! Port of `acconeer.exptool.a121.algo.presence._subsweep_utils` (Clear BSD, Copyright
//! Acconeer AB).
//!
//! Close to the sensor, the subsweeps use the highest profile whose direct leakage ends
//! before them (profiles 1 to 4). From twice the profile 5 envelope width on, all
//! subsweeps use profile 5, and farther subsweeps get more HWAAS. Each subsweep gets the
//! HWAAS that gives the requested signal quality at its end.
//!
//! ```mermaid
//! flowchart LR
//!     Range --> Split{end before 0.64 m? start after?}
//!     Split -- close --> Profiles[profile subsweeps, up to 4]
//!     Split -- far --> Hwaas[profile 5 subsweeps, up to 4]
//!     Split -- both --> Both[profile subsweeps, then profile 5 subsweeps]
//! ```

use a121::{Profile, SubsweepConfig};

use super::detector::PresenceDetectorError;
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, envelope_fwhm_m, max_profile_without_direct_leakage,
    max_step_length, rlg_per_hwaas_db, select_prf, trunc_to_i64,
};
use crate::prelude::*;

/// Largest number of subsweeps.
const MAX_NUM_SUBSWEEPS: usize = 4;

/// Smallest HWAAS of a subsweep.
const MIN_HWAAS: i64 = 1;

/// Largest HWAAS of a subsweep.
const MAX_HWAAS: i64 = 511;

/// Range extension, in meters, when the start and the end are equal.
const SINGLE_POINT_EXTENSION_M: f64 = 0.01;

/// Returns the fractions of the range where the profile 5 subsweeps end, for 1 to 4
/// subsweeps. The first value is the start of the range.
fn break_point_fractions(num_subsweeps: usize) -> &'static [f64] {
    match num_subsweeps {
        0 | 1 => &[0.0, 1.0],
        2 => &[0.0, 0.74, 1.0],
        3 => &[0.0, 0.54, 0.81, 1.0],
        _ => &[0.0, 0.47, 0.70, 0.87, 1.0],
    }
}

/// Returns the closest distance, in meters, that a profile measures without direct
/// leakage: 0 for profile 1, twice the envelope width for the others.
fn min_dist_m(profile: Profile) -> f64 {
    if profile == Profile::Profile1 {
        0.0
    } else {
        2.0 * envelope_fwhm_m(profile)
    }
}

/// Returns the subsweeps of the range from `start_m` to `end_m`.
///
/// Both ends are rounded up to a multiple of the base step length. The subsweeps hold all
/// points before `end_m`, plus one point at or after it.
///
/// # Errors
///
/// Returns [`PresenceDetectorError::NoPrf`] if no PRF reaches a subsweep, and
/// [`PresenceDetectorError::Range`] if a subsweep has more points than a `u16` holds.
pub(super) fn subsweep_configs(
    start_m: f64,
    end_m: f64,
    signal_quality: f64,
) -> Result<Vec<SubsweepConfig>, PresenceDetectorError> {
    let start_m = (start_m / APPROX_BASE_STEP_LENGTH_M).ceil() * APPROX_BASE_STEP_LENGTH_M;
    let end_m = (end_m / APPROX_BASE_STEP_LENGTH_M).ceil() * APPROX_BASE_STEP_LENGTH_M;
    let breakpoint_m = min_dist_m(Profile::Profile5);

    if end_m < breakpoint_m {
        return profile_subsweeps(start_m, end_m, MAX_NUM_SUBSWEEPS, signal_quality, true);
    }

    if start_m >= breakpoint_m {
        return hwaas_subsweeps(start_m, end_m, MAX_NUM_SUBSWEEPS, signal_quality, true);
    }

    let num_hwaas = num_hwaas_subsweeps(end_m, breakpoint_m);
    let mut subsweeps = profile_subsweeps(
        start_m,
        breakpoint_m,
        MAX_NUM_SUBSWEEPS - num_hwaas,
        signal_quality,
        false,
    )?;
    subsweeps.extend(hwaas_subsweeps(
        breakpoint_m,
        end_m,
        num_hwaas,
        signal_quality,
        true,
    )?);

    Ok(subsweeps)
}

/// Returns the number of profile 5 subsweeps for a range that starts before and ends
/// after `breakpoint_m`: one per started breakpoint distance, 1 to 3.
fn num_hwaas_subsweeps(end_m: f64, breakpoint_m: f64) -> usize {
    let started = trunc_to_i64((end_m / breakpoint_m).ceil().round_ties_even());

    usize::try_from((started - 1).clamp(1, 3)).expect("value is 1 to 3")
}

/// Returns the profiles of the profile subsweeps, from `min` to `max` (at most profile
/// 4), without the profiles 2, 4 and 3 (in this order) until `max_subsweeps` remain.
///
/// The first profile always stays.
fn profiles(min: Profile, max: Profile, max_subsweeps: usize) -> Vec<Profile> {
    let mut base: Vec<Profile> = [
        Profile::Profile1,
        Profile::Profile2,
        Profile::Profile3,
        Profile::Profile4,
    ]
    .into_iter()
    .filter(|profile| (min..=max).contains(profile))
    .collect();

    for profile in [Profile::Profile2, Profile::Profile4, Profile::Profile3] {
        if base.len() <= max_subsweeps {
            break;
        }

        if base.first() != Some(&profile)
            && let Some(index) = base.iter().position(|&p| p == profile)
        {
            base.remove(index);
        }
    }

    base
}

/// Returns the subsweeps that split a range by profile (profiles 1 to 4).
///
/// The HWAAS also differs per subsweep. With `add_final_point`, the last subsweep gets
/// one more point, which can be after `end_m`.
fn profile_subsweeps(
    start_m: f64,
    end_m: f64,
    max_subsweeps: usize,
    signal_quality: f64,
    add_final_point: bool,
) -> Result<Vec<SubsweepConfig>, PresenceDetectorError> {
    let (end_m, add_final_point) = single_point_range(start_m, end_m, add_final_point);
    let clamp = |profile: Profile| profile.min(Profile::Profile4);
    let min = clamp(max_profile_without_direct_leakage(start_m));
    let max = clamp(max_profile_without_direct_leakage(end_m));
    let profiles = profiles(min, max, max_subsweeps);
    let cut_points: Vec<f64> = profiles
        .iter()
        .skip(1)
        .map(|&profile| min_dist_m(profile))
        .chain([end_m])
        .collect();
    let parts: Vec<(Profile, f64)> = profiles.into_iter().zip(cut_points).collect();

    split(start_m, &parts, signal_quality, add_final_point)
}

/// Returns the profile 5 subsweeps that split a range by HWAAS: farther subsweeps get
/// more HWAAS.
///
/// With `add_final_point`, the last subsweep gets one more point, which can be after
/// `end_m`.
fn hwaas_subsweeps(
    start_m: f64,
    end_m: f64,
    max_subsweeps: usize,
    signal_quality: f64,
    add_final_point: bool,
) -> Result<Vec<SubsweepConfig>, PresenceDetectorError> {
    let (end_m, add_final_point) = single_point_range(start_m, end_m, add_final_point);
    let parts: Vec<(Profile, f64)> = break_point_fractions(max_subsweeps)
        .iter()
        .skip(1)
        .map(|fraction| (Profile::Profile5, start_m + fraction * (end_m - start_m)))
        .collect();

    split(start_m, &parts, signal_quality, add_final_point)
}

/// Extends a range of one point by [`SINGLE_POINT_EXTENSION_M`].
///
/// Returns the end and the final point flag. A range of one point gets no final point.
fn single_point_range(start_m: f64, end_m: f64, add_final_point: bool) -> (f64, bool) {
    #[expect(
        clippy::float_cmp,
        reason = "the Python tool compares the rounded ends for exact equality"
    )]
    let single = start_m == end_m;

    if single {
        (end_m + SINGLE_POINT_EXTENSION_M, false)
    } else {
        (end_m, add_final_point)
    }
}

/// Splits the range from `start_m` into one subsweep per part.
///
/// Each part has a profile and the distance where it ends. A subsweep holds the points
/// before its end. A part without points gets no subsweep.
fn split(
    start_m: f64,
    parts: &[(Profile, f64)],
    signal_quality: f64,
    add_final_point: bool,
) -> Result<Vec<SubsweepConfig>, PresenceDetectorError> {
    let mut current_m = start_m;
    let mut subsweeps = Vec::new();

    for &(profile, cut_m) in parts {
        let step_length = max_step_length(profile);
        let step_m = f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M;
        let subsweep_start_m = current_m;
        let mut num_points: u16 = 0;

        while current_m < cut_m {
            current_m += step_m;
            num_points = num_points
                .checked_add(1)
                .ok_or(PresenceDetectorError::Range)?;
        }

        if num_points > 0 {
            let end_point = to_point(current_m)?;

            subsweeps.push(SubsweepConfig {
                profile,
                start_point: to_point(subsweep_start_m)?,
                step_length,
                num_points,
                hwaas: hwaas(signal_quality, current_m, profile),
                prf: select_prf(f64::from(end_point) * APPROX_BASE_STEP_LENGTH_M, profile)
                    .ok_or(PresenceDetectorError::NoPrf)?,
                ..SubsweepConfig::default()
            });
        }
    }

    if add_final_point && let Some(last) = subsweeps.last_mut() {
        last.num_points = last
            .num_points
            .checked_add(1)
            .ok_or(PresenceDetectorError::Range)?;
    }

    Ok(subsweeps)
}

/// Converts a distance to the nearest point, as Python `int(round(x / step))`.
///
/// # Errors
///
/// Returns [`PresenceDetectorError::Range`] if the point does not fit into `i32`.
fn to_point(distance_m: f64) -> Result<i32, PresenceDetectorError> {
    let point = (distance_m / APPROX_BASE_STEP_LENGTH_M).round_ties_even();

    i32::try_from(trunc_to_i64(point)).map_err(|_| PresenceDetectorError::Range)
}

/// Returns the HWAAS that gives `signal_quality` (in dB) at `end_m` with `profile`, 1 to
/// 511.
///
/// The radar loop gain needed grows with 40 dB per decade of distance.
fn hwaas(signal_quality: f64, end_m: f64, profile: Profile) -> u16 {
    let rlg = signal_quality + 4.0 * 10.0 * end_m.log10();
    let hwaas = 10f64
        .powf((rlg - rlg_per_hwaas_db(profile)) / 10.0)
        .round_ties_even();
    let hwaas = trunc_to_i64(hwaas).clamp(MIN_HWAAS, MAX_HWAAS);

    u16::try_from(hwaas).expect("HWAAS is clamped to 1 to 511")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_selection_matches_python() {
        use Profile::{Profile1, Profile2, Profile3, Profile4};

        assert_eq!(
            profiles(Profile1, Profile4, 4),
            [Profile1, Profile2, Profile3, Profile4]
        );
        assert_eq!(profiles(Profile1, Profile4, 2), [Profile1, Profile3]);
        assert_eq!(profiles(Profile2, Profile4, 1), [Profile2]);
        assert_eq!(profiles(Profile3, Profile4, 1), [Profile3]);
    }

    #[test]
    fn hwaas_is_clamped() {
        assert_eq!(hwaas(-100.0, 1.0, Profile::Profile5), 1);
        assert_eq!(hwaas(100.0, 10.0, Profile::Profile1), 511);
    }
}
