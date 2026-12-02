//! The C99 complex float functions that the detector libraries call.
//!
//! Rust targets for bare-metal ARM have no C library. When the firmware calls the distance
//! detector, the linker reports `cabsf` and `cexpf` as undefined, so this module defines
//! them with `libm`. A firmware that links its own C library must not link these too.
//!
//! The math is in [`crate::complex_math`]; see there for the special cases and why no
//! call can panic.

use crate::complex_math;

/// A C `float _Complex`.
///
/// The ARM procedure call standard treats a complex float as a homogeneous aggregate of
/// two floats, like this `repr(C)` struct. With the hard-float ABI both go in VFP
/// registers, as arguments and as return value.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(crate) struct ComplexF32 {
    /// Real part.
    re: f32,
    /// Imaginary part.
    im: f32,
}

/// Returns the magnitude of `z`. See [`complex_math::abs`].
#[unsafe(no_mangle)]
extern "C" fn cabsf(z: ComplexF32) -> f32 {
    complex_math::abs(z.re, z.im)
}

/// Returns `e` to the power of `z`. See [`complex_math::exp`].
#[unsafe(no_mangle)]
extern "C" fn cexpf(z: ComplexF32) -> ComplexF32 {
    let (re, im) = complex_math::exp(z.re, z.im);

    ComplexF32 { re, im }
}
