//! Complex float math for the C99 functions `cabsf` and `cexpf` (see `ffi/complex.rs`).
//!
//! The functions are separate from the C exports so that the host tests can check them:
//! a host test binary must not export `cabsf` or `cexpf` next to the system C library.
//!
//! # Panics
//!
//! None. The functions use only `libm::hypotf`, `libm::expf` and `libm::sincosf`. These
//! return early for NaN and infinite input and are checked with `no_panic` in the `libm`
//! CI. A panic would not cause undefined behavior anyway: a panic that reaches an
//! `extern "C"` function aborts.

/// Returns the magnitude of `re + i im`, without overflow in the intermediate squares.
///
/// An infinite part gives `+inf`, also if the other part is NaN (C99 Annex G).
pub(crate) fn abs(re: f32, im: f32) -> f32 {
    libm::hypotf(re, im)
}

/// Returns `e` to the power of `re + i im`: `exp(re) * (cos(im) + i sin(im))`.
///
/// Follows the special cases of C99 Annex G where the plain formula gives a different
/// result:
///
/// - `im == 0` gives `exp(re) + i im`, also for an infinite `exp(re)`.
/// - `re == -inf` with an infinite or NaN `im` gives `0 + i0`.
/// - `re == +inf` with an infinite or NaN `im` gives `inf + iNaN`.
///
/// All other non-finite input follows the formula: a NaN or infinite `im` gives NaN parts.
pub(crate) fn exp(re: f32, im: f32) -> (f32, f32) {
    if im == 0.0 {
        return (libm::expf(re), im);
    }

    if re.is_infinite() && !im.is_finite() {
        return if re < 0.0 {
            (0.0, 0.0)
        } else {
            (f32::INFINITY, f32::NAN)
        };
    }

    let scale = libm::expf(re);
    let (sin, cos) = libm::sincosf(im);

    (scale * cos, scale * sin)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns `true` if `a` and `b` differ by at most `1e-6` relative to `b`.
    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() <= 1e-6 * b.abs().max(1.0)
    }

    #[test]
    fn abs_of_finite_and_infinite_values() {
        assert!(close(abs(3.0, -4.0), 5.0));
        assert!(close(abs(1e30, 1e30), 1.414_213_6e30));
        assert_eq!(abs(f32::NAN, f32::NEG_INFINITY), f32::INFINITY);
        assert!(abs(f32::NAN, 1.0).is_nan());
    }

    #[test]
    fn exp_of_finite_values() {
        let (re, im) = exp(1.0, core::f32::consts::FRAC_PI_2);
        assert!(close(re, 0.0));
        assert!(close(im, core::f32::consts::E));

        assert_eq!(exp(0.0, 0.0), (1.0, 0.0));
    }

    #[test]
    fn exp_special_cases() {
        assert_eq!(exp(f32::INFINITY, 0.0), (f32::INFINITY, 0.0));
        assert_eq!(exp(f32::NEG_INFINITY, f32::NAN), (0.0, 0.0));

        let (re, im) = exp(f32::INFINITY, f32::INFINITY);
        assert_eq!(re, f32::INFINITY);
        assert!(im.is_nan());

        let (re, im) = exp(1.0, f32::NAN);
        assert!(re.is_nan() && im.is_nan());

        let (re, im) = exp(f32::NAN, 2.0);
        assert!(re.is_nan() && im.is_nan());
    }
}
