//! Helpers that several detectors share: profile constants, PRF selection, peak search,
//! the distance filter, the double-buffering frame filter, phase unwrapping, real
//! spectra, and the conversion from amplitude to reflector strength.
//!
//! Port of `acconeer.exptool.a121.algo._utils` (Clear BSD, Copyright Acconeer AB).
//!
//! The helpers compute in `f64`, as the Python tool does. Values that the Python tool
//! truncates or rounds to integers (filter margins, step lengths, point indexes) then come
//! out the same.

pub mod double_buffering;
pub mod filter;
pub mod peaks;
pub mod spectrum;
pub mod strength;

use core::f64::consts::{PI, TAU};

use a121::{Prf, Profile, SPARSE_IQ_PPC, SensorConfig, SubsweepConfig};

use crate::prelude::*;

pub use double_buffering::double_buffering_frame_filter;
pub use filter::{DistanceFilter, distance_filter_edge_margin};
pub use peaks::{find_peaks, interpolate_peaks};
pub use strength::{
    amplitude_to_strength, distance_offset_m, processing_gain, temperature_adjustment_factors,
};

/// Approximate distance between two base points, in meters.
///
/// The `f32` constant [`a121::APPROX_BASE_STEP_LENGTH_M`] is not exact in `f64`, so the
/// ports use this one.
pub const APPROX_BASE_STEP_LENGTH_M: f64 = 2.5e-3;

/// Speed of light in vacuum, in meters per second.
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;

/// Center frequency of the A121, in hertz.
pub const RADIO_FREQUENCY_HZ: f64 = 60.5e9;

/// Half the wavelength of the A121, in meters. One phase turn equals this radial motion.
pub const PERCEIVED_WAVELENGTH_M: f64 = SPEED_OF_LIGHT_MPS / RADIO_FREQUENCY_HZ / 2.0;

/// Shape of the reflector that the strength and the signal quality refer to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ReflectorShape {
    /// Reflectors of any shape. The signal falls with the 4th power of the distance.
    #[default]
    Generic,
    /// Planar reflectors that face the radar, for example water surfaces. The signal
    /// falls with the 2nd power of the distance.
    Planar,
}

impl ReflectorShape {
    /// Returns the exponent of the distance in the radar equation.
    #[must_use]
    pub const fn exponent(self) -> f64 {
        match self {
            Self::Generic => 4.0,
            Self::Planar => 2.0,
        }
    }
}

/// Order of the detected peaks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PeakSortingMethod {
    /// The closest peak comes first.
    Closest,
    /// The strongest peak comes first.
    #[default]
    Strongest,
}

/// Returns the full width at half maximum of the pulse envelope, in meters.
#[must_use]
pub const fn envelope_fwhm_m(profile: Profile) -> f64 {
    match profile {
        Profile::Profile1 => 0.04,
        Profile::Profile2 => 0.07,
        Profile::Profile3 => 0.14,
        Profile::Profile4 => 0.19,
        Profile::Profile5 => 0.32,
    }
}

/// Returns the radar loop gain per HWAAS, in dB.
#[must_use]
pub const fn rlg_per_hwaas_db(profile: Profile) -> f64 {
    match profile {
        Profile::Profile1 => 11.3,
        Profile::Profile2 => 13.7,
        Profile::Profile3 => 19.0,
        Profile::Profile4 => 20.5,
        Profile::Profile5 => 21.6,
    }
}

/// Returns the temperature change, in kelvin, that doubles or halves the signal amplitude.
#[must_use]
pub const fn signal_temperature_model_parameter(profile: Profile) -> f64 {
    match profile {
        Profile::Profile1 => 67.0,
        Profile::Profile2 => 85.0,
        Profile::Profile3 => 86.0,
        Profile::Profile4 => 99.0,
        Profile::Profile5 => 104.0,
    }
}

/// Returns the maximum measurable distance of a PRF, in meters, as the Python tool has it.
#[must_use]
pub const fn max_measurable_distance_m(prf: Prf) -> f64 {
    match prf {
        Prf::Prf19_5MHz => 3.1,
        Prf::Prf15_6MHz => 5.1,
        Prf::Prf13_0MHz => 7.0,
        Prf::Prf8_7MHz => 12.7,
        Prf::Prf6_5MHz => 18.5,
        Prf::Prf5_2MHz => 24.3,
    }
}

/// Returns the highest PRF that measures to `distance_m`.
///
/// 19.5 MHz is only a choice for [`Profile::Profile1`]. Returns `None` if no PRF reaches
/// the distance.
#[must_use]
pub fn select_prf(distance_m: f64, profile: Profile) -> Option<Prf> {
    // `Prf::ALL` is sorted from the highest to the lowest frequency.
    Prf::ALL
        .into_iter()
        .filter(|&prf| prf != Prf::Prf19_5MHz || profile == Profile::Profile1)
        .find(|&prf| distance_m < max_measurable_distance_m(prf))
}

/// Returns the highest profile whose direct leakage ends before `start_m`.
///
/// Returns [`Profile::Profile1`] if all profiles reach `start_m`.
#[must_use]
pub fn max_profile_without_direct_leakage(start_m: f64) -> Profile {
    Profile::ALL
        .into_iter()
        .rev()
        .find(|&profile| envelope_fwhm_m(profile) * 2.0 <= start_m)
        .unwrap_or(Profile::Profile1)
}

/// Returns the longest step length, in base points, that keeps the envelope width of
/// `profile` sampled: 12, 24, 48, 72 or 120 for profiles 1 to 5.
///
/// The step length is a divisor or a multiple of [`SPARSE_IQ_PPC`]. This is
/// `get_max_step_length` of the Python tool.
///
/// # Panics
///
/// Does not panic: the step lengths of all profiles fit into `u16`.
#[must_use]
pub fn max_step_length(profile: Profile) -> u16 {
    let ppc = f64::from(SPARSE_IQ_PPC);
    let fwhm_points = envelope_fwhm_m(profile) / APPROX_BASE_STEP_LENGTH_M;
    // The envelope widths are 16 to 128 points, so both quotients are small and positive.
    let quotient = if fwhm_points < ppc {
        let divisor = trunc_to_i64((ppc / fwhm_points).ceil());
        i64::from(SPARSE_IQ_PPC) / divisor
    } else {
        trunc_to_i64((fwhm_points / ppc).floor()) * i64::from(SPARSE_IQ_PPC)
    };

    u16::try_from(quotient).expect("step lengths of the profiles are 12 to 120")
}

/// Returns the distance of each point of a sweep (all subsweeps in order), in meters.
///
/// `base_step_length_m` is the distance between base points, as the session metadata
/// gives it. This is `get_distances_m` of the Python tool.
#[must_use]
pub fn distances_m(config: &SensorConfig, base_step_length_m: f64) -> Vec<f64> {
    config
        .subsweeps
        .iter()
        .flat_map(|subsweep| {
            (0..i64::from(subsweep.num_points)).map(move |index| {
                let point =
                    i64::from(subsweep.start_point) + index * i64::from(subsweep.step_length);
                point_to_f64(point) * base_step_length_m
            })
        })
        .collect()
}

/// Replaces the subsweeps of a preset sensor config.
///
/// The presets hold at most 4 subsweeps, which a sensor config always has room for.
pub(crate) fn set_subsweeps(config: &mut SensorConfig, subsweeps: &[SubsweepConfig]) {
    config.subsweeps.clear();

    for subsweep in subsweeps {
        config
            .subsweeps
            .push(*subsweep)
            .expect("a sensor config holds 4 subsweeps, a preset at most 4");
    }
}

/// Converts a point number to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "point numbers of a sensor config stay far below 2^53, which is exact in f64"
)]
const fn point_to_f64(point: i64) -> f64 {
    point as f64
}

/// Returns `count` evenly spaced values from `start` to `stop`, as `numpy.linspace`.
///
/// The last value is exactly `stop`. A count of 1 gives `start`.
pub(crate) fn linspace(start: f64, stop: f64, count: usize) -> impl Iterator<Item = f64> {
    let increment = (stop - start) / count_to_f64(count.saturating_sub(1).max(1));

    (0..count).map(move |i| {
        if count > 1 && i == count - 1 {
            stop
        } else {
            count_to_f64(i) * increment + start
        }
    })
}

/// Returns the coefficient `c` of the exponential smoothing `y = c y + (1 - c) x`.
///
/// `fs` is the sample rate in hertz, `time_constant` the time constant in seconds.
#[must_use]
pub fn exponential_smoothing_coefficient(fs: f64, time_constant: f64) -> f64 {
    (-(1.0 / fs) / time_constant).exp()
}

/// Unwraps phases in place, as `numpy.unwrap`: a step larger than π becomes the
/// equivalent step in `[-π, π]`.
pub fn unwrap(phases: &mut [f64]) {
    let mut correction = 0.0;
    let mut previous = phases.first().copied().unwrap_or_default();

    for phase in phases.iter_mut().skip(1) {
        let step = *phase - previous;
        previous = *phase;
        correction += unwrap_correction(step);
        *phase += correction;
    }
}

/// Returns the correction of one phase step, as `numpy.unwrap` computes it.
fn unwrap_correction(step: f64) -> f64 {
    if step.abs() < PI {
        return 0.0;
    }

    // numpy.mod: the result has the sign of the divisor.
    let mut wrapped = (step + PI) % TAU;

    if wrapped < 0.0 {
        wrapped += TAU;
    }

    wrapped -= PI;

    // A step of exactly +π stays +π.
    #[expect(clippy::float_cmp, reason = "the value -π is exact by construction")]
    let is_minus_pi = wrapped == -PI;

    if is_minus_pi && step > 0.0 {
        wrapped = PI;
    }

    wrapped - step
}

/// Converts a count or an index to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "counts and indexes of frame data stay far below 2^53, which is exact in f64"
)]
pub(crate) const fn count_to_f64(n: usize) -> f64 {
    n as f64
}

/// Truncates a finite `f64` toward zero to `i64`, like Python `int()`.
///
/// Values out of range saturate. NaN gives 0.
#[expect(
    clippy::cast_possible_truncation,
    reason = "truncation toward zero is the intended Python int() semantics; `as` saturates"
)]
pub(crate) const fn trunc_to_i64(x: f64) -> i64 {
    x as i64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prf_selection_matches_python() {
        assert_eq!(select_prf(3.0, Profile::Profile1), Some(Prf::Prf19_5MHz));
        assert_eq!(select_prf(3.0, Profile::Profile3), Some(Prf::Prf15_6MHz));
        assert_eq!(select_prf(13.0, Profile::Profile5), Some(Prf::Prf6_5MHz));
        assert_eq!(select_prf(30.0, Profile::Profile5), None);
    }

    #[test]
    fn max_profile_without_leakage() {
        assert_eq!(max_profile_without_direct_leakage(0.05), Profile::Profile1);
        assert_eq!(max_profile_without_direct_leakage(0.3), Profile::Profile3);
        assert_eq!(max_profile_without_direct_leakage(1.0), Profile::Profile5);
    }

    #[test]
    fn unwrap_matches_numpy() {
        // numpy.unwrap([0, 3, 6.5, -0.5, 3.2]) = [0, 3, 0.21681469, -0.5, -3.08318531]
        let mut phases = [0.0, 3.0, 6.5, -0.5, 3.2];
        unwrap(&mut phases);
        let expected = [0.0, 3.0, 0.216_814_69, -0.5, -3.083_185_31];
        for (a, e) in phases.iter().zip(expected) {
            assert!((a - e).abs() < 1e-8, "{a} != {e}");
        }
    }

    #[test]
    fn max_step_lengths_match_python() {
        let steps = Profile::ALL.map(max_step_length);
        assert_eq!(steps, [12, 24, 48, 72, 120]);
    }

    #[test]
    fn perceived_wavelength() {
        assert!((PERCEIVED_WAVELENGTH_M - 0.002_477_623).abs() < 1e-9);
    }
}
