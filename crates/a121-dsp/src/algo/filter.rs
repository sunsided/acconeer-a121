//! The distance filter: a first-order Butterworth low-pass along the distance axis, run
//! forward and backward (zero phase), as `scipy.signal.filtfilt` does.
//!
//! Port of `get_distance_filter_coeffs` and `get_distance_filter_edge_margin` of
//! `acconeer.exptool.a121.algo._utils` (Clear BSD, Copyright Acconeer AB).

use core::f64::consts::PI;

use a121::Profile;
use num_complex::Complex64;

use super::{APPROX_BASE_STEP_LENGTH_M, envelope_fwhm_m, trunc_to_i64};

use alloc::format;

use crate::prelude::*;

/// Factor that widens the pass band of the narrow filter.
const NARROW_FILTER_MULTIPLIER: f64 = 2.0;

/// Number of points that `filtfilt` adds at each end: `3 * max(len(a), len(b))`.
const PAD_LEN: usize = 6;

/// A first-order low-pass filter matched to the pulse envelope of a profile.
///
/// The transfer function is `H(z) = b (1 + z⁻¹) / (1 + a1 z⁻¹)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DistanceFilter {
    /// Numerator coefficient `b0 = b1`.
    b: f64,
    /// Denominator coefficient `a1`. `a0` is 1.
    a1: f64,
}

impl DistanceFilter {
    /// Creates the matched filter for a profile and a step length in base points.
    ///
    /// The narrow filter has twice the bandwidth: the envelope smears less. The Python tool
    /// uses it close to the sensor.
    ///
    /// Returns `None` if the cutoff is at or above the Nyquist frequency, which happens for
    /// a step length that is long compared to the pulse.
    #[must_use]
    pub fn new(profile: Profile, step_length: u16, narrow: bool) -> Option<Self> {
        let mut cutoff =
            APPROX_BASE_STEP_LENGTH_M * f64::from(step_length) / envelope_fwhm_m(profile);

        if narrow {
            cutoff *= NARROW_FILTER_MULTIPLIER;
        }

        Self::butterworth(cutoff)
    }

    /// Designs a first-order digital Butterworth low-pass, as `scipy.signal.butter(1, wn)`.
    ///
    /// `wn` is the cutoff relative to the Nyquist frequency and must be in `(0, 1)`.
    fn butterworth(wn: f64) -> Option<Self> {
        if !(wn > 0.0 && wn < 1.0) {
            return None;
        }

        // Bilinear transform with pre-warping of the analog prototype pole at -1.
        let k = (PI * wn / 2.0).tan();

        Some(Self {
            b: k / (1.0 + k),
            a1: -(1.0 - k) / (1.0 + k),
        })
    }

    /// Filters `x` forward and backward, as `scipy.signal.filtfilt(b, a, x)`.
    ///
    /// The signal is extended at each end by an odd reflection of 6 points. The filter
    /// state starts at the steady state of the first value.
    ///
    /// Returns `None` if `x` has 6 points or fewer. The Python tool fails there too.
    #[must_use]
    pub fn filtfilt(&self, x: &[Complex64]) -> Option<Vec<Complex64>> {
        let extended = odd_extension(x)?;
        let zi = self.steady_state();

        let first = extended.first().copied().unwrap_or_default();
        let mut forward = self.lfilter(extended.iter().copied(), zi * first);
        let last = forward.last().copied().unwrap_or_default();
        forward.reverse();
        let mut backward = self.lfilter(forward.into_iter(), zi * last);
        backward.reverse();

        Some(backward[PAD_LEN..backward.len() - PAD_LEN].to_vec())
    }

    /// Returns the filter state for a unit step in steady state, as `scipy.signal.lfilter_zi`.
    fn steady_state(&self) -> f64 {
        (self.b - self.a1 * self.b) / (1.0 + self.a1)
    }

    /// Runs the filter once (direct form II transposed) from the state `z`.
    fn lfilter(&self, x: impl Iterator<Item = Complex64>, mut z: Complex64) -> Vec<Complex64> {
        x.map(|value| {
            let y = self.b * value + z;
            z = self.b * value - self.a1 * y;
            y
        })
        .collect()
    }
}

/// Extends `x` by an odd reflection of [`PAD_LEN`] points at each end.
///
/// Returns `None` if `x` has [`PAD_LEN`] points or fewer.
fn odd_extension(x: &[Complex64]) -> Option<Vec<Complex64>> {
    let (&first, &last) = (x.first()?, x.last()?);

    if x.len() <= PAD_LEN {
        return None;
    }

    let left = x[1..=PAD_LEN].iter().rev().map(|&v| 2.0 * first - v);
    let right = x[x.len() - 1 - PAD_LEN..x.len() - 1]
        .iter()
        .rev()
        .map(|&v| 2.0 * last - v);

    Some(left.chain(x.iter().copied()).chain(right).collect())
}

/// Returns the number of points at each end that the distance filter needs to settle.
///
/// This is `int(fwhm / step_length_m)`. The Python tool first rounds the quotient to 16
/// significant digits, so a quotient like 15.999999999999998 counts as 16.
#[must_use]
pub fn distance_filter_edge_margin(profile: Profile, step_length: u16) -> usize {
    let quotient = envelope_fwhm_m(profile) / (APPROX_BASE_STEP_LENGTH_M * f64::from(step_length));
    let rounded: f64 = format!("{quotient:.15e}").parse().unwrap_or(quotient);

    usize::try_from(trunc_to_i64(rounded)).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn butterworth_matches_scipy() {
        // scipy.signal.butter(1, 0.25) = ([0.29289322, 0.29289322], [1, -0.41421356])
        let filter = DistanceFilter::butterworth(0.25).unwrap();
        assert!((filter.b - 0.292_893_22).abs() < 1e-8);
        assert!((filter.a1 + 0.414_213_56).abs() < 1e-8);
        assert!(DistanceFilter::butterworth(1.0).is_none());
    }

    #[test]
    fn filtfilt_keeps_constant_signal() {
        let filter = DistanceFilter::new(Profile::Profile1, 1, false).unwrap();
        let x = vec![Complex64::new(3.0, -1.0); 20];
        let y = filter.filtfilt(&x).unwrap();
        assert_eq!(y.len(), 20);
        assert!(y.iter().all(|v| (v - x[0]).norm() < 1e-12));
        assert!(filter.filtfilt(&x[..6]).is_none());
    }

    #[test]
    fn edge_margins() {
        assert_eq!(distance_filter_edge_margin(Profile::Profile1, 1), 16);
        assert_eq!(distance_filter_edge_margin(Profile::Profile1, 4), 4);
        assert_eq!(distance_filter_edge_margin(Profile::Profile5, 24), 5);
    }
}
