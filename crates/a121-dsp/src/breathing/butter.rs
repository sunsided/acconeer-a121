//! Digital Butterworth filter design, as `scipy.signal.butter` with `output="ba"`.
//!
//! The design goes from the analog prototype poles through the frequency transform and
//! the bilinear transform (with pre-warping) to the transfer function coefficients.

use core::f64::consts::PI;

use num_complex::Complex64;

use crate::prelude::*;

/// Transfer function coefficients `b / a` of a digital filter. `a[0]` is 1.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Coefficients {
    /// Numerator coefficients.
    pub b: Vec<f64>,
    /// Denominator coefficients.
    pub a: Vec<f64>,
}

/// Designs a low-pass filter of order `order` with cutoff `fc` hertz at `fs` hertz.
pub(super) fn lowpass(order: u8, fc: f64, fs: f64) -> Coefficients {
    let wo = prewarp(fc, fs);
    let poles: Vec<Complex64> = prototype_poles(order).iter().map(|p| p * wo).collect();
    let gain = wo.powi(i32::from(order));

    bilinear(&[], &poles, gain)
}

/// Designs a band-pass filter of order `order` from `low` to `high` hertz at `fs` hertz.
///
/// The result has the order `2 * order`.
pub(super) fn bandpass(order: u8, low: f64, high: f64, fs: f64) -> Coefficients {
    let (w1, w2) = (prewarp(low, fs), prewarp(high, fs));
    let bw = w2 - w1;
    let wo2 = w1 * w2;
    let lowpass: Vec<Complex64> = prototype_poles(order)
        .iter()
        .map(|p| p * bw / 2.0)
        .collect();
    let root = |p: &Complex64| (p * p - wo2).sqrt();
    let poles: Vec<Complex64> = lowpass
        .iter()
        .map(|p| p + root(p))
        .chain(lowpass.iter().map(|p| p - root(p)))
        .collect();
    let zeros = vec![Complex64::default(); usize::from(order)];

    bilinear(&zeros, &poles, bw.powi(i32::from(order)))
}

/// Returns the analog frequency for the digital frequency `f` hertz at `fs` hertz, in the
/// normalized units of `scipy.signal.iirfilter` (sample rate 2).
fn prewarp(f: f64, fs: f64) -> f64 {
    let wn = 2.0 * f / fs;

    4.0 * (PI * wn / 2.0).tan()
}

/// Returns the poles of the analog Butterworth prototype with cutoff 1 rad/s.
fn prototype_poles(order: u8) -> Vec<Complex64> {
    let n = f64::from(order);

    (0..order)
        .map(|k| {
            let m = f64::from(2 * k) - n + 1.0;
            -Complex64::from_polar(1.0, PI * m / (2.0 * n))
        })
        .collect()
}

/// Maps analog zeros, poles and gain to digital coefficients with the bilinear transform
/// at the normalized sample rate 2.
fn bilinear(zeros: &[Complex64], poles: &[Complex64], gain: f64) -> Coefficients {
    let fs2 = Complex64::new(4.0, 0.0);
    let map = |s: &Complex64| (fs2 + s) / (fs2 - s);
    let mut digital_zeros: Vec<Complex64> = zeros.iter().map(map).collect();
    let digital_poles: Vec<Complex64> = poles.iter().map(map).collect();
    // Zeros at infinity map to the Nyquist frequency.
    digital_zeros.resize(poles.len(), Complex64::new(-1.0, 0.0));

    let numerator: Complex64 = zeros.iter().map(|z| fs2 - z).product();
    let denominator: Complex64 = poles.iter().map(|p| fs2 - p).product();
    let k = gain * (numerator / denominator).re;

    Coefficients {
        b: polynomial(&digital_zeros).iter().map(|c| k * c).collect(),
        a: polynomial(&digital_poles),
    }
}

/// Returns the real parts of the coefficients of the monic polynomial with the given
/// roots, highest power first, as `numpy.poly`.
fn polynomial(roots: &[Complex64]) -> Vec<f64> {
    let mut coefficients = vec![Complex64::new(1.0, 0.0)];

    for root in roots {
        let mut next = coefficients.clone();
        next.push(Complex64::default());

        for (i, c) in coefficients.iter().enumerate() {
            next[i + 1] -= root * c;
        }

        coefficients = next;
    }

    coefficients.iter().map(|c| c.re).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Asserts that two coefficient lists agree to 1e-10.
    fn assert_coefficients(actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len());
        for (a, e) in actual.iter().zip(expected) {
            assert!((a - e).abs() < 1e-10, "{actual:?} != {expected:?}");
        }
    }

    #[test]
    fn lowpass_matches_scipy() {
        // scipy.signal.butter(2, 0.1, fs=20)
        let c = lowpass(2, 0.1, 20.0);
        assert_coefficients(
            &c.b,
            &[
                0.000_241_359_049_041_981_1,
                0.000_482_718_098_083_962_2,
                0.000_241_359_049_041_981_1,
            ],
        );
        assert_coefficients(
            &c.a,
            &[1.0, -1.955_578_240_315_035_4, 0.956_543_676_511_203_3],
        );
    }

    #[test]
    fn bandpass_matches_scipy() {
        // scipy.signal.butter(2, [0.1, 1.0], btype="bandpass", fs=20)
        let c = bandpass(2, 0.1, 1.0, 20.0);
        assert_eq!(c.b.len(), 5);
        assert_coefficients(
            &c.b,
            &[
                0.016_581_931_669_303_045,
                0.0,
                -0.033_163_863_338_606_09,
                0.0,
                0.016_581_931_669_303_045,
            ],
        );
        assert_coefficients(
            &c.a,
            &[
                1.0,
                -3.586_239_808_116_909,
                4.846_289_804_288_024,
                -2.930_427_216_820_137_7,
                0.670_457_905_953_174_3,
            ],
        );
    }
}
