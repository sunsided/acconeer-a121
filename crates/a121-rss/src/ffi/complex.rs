//! The C99 complex float functions that the detector libraries call.
//!
//! Rust targets for bare-metal ARM have no C library. When the firmware calls the distance
//! detector, the linker reports `cabsf` and `cexpf` as undefined, so this module defines
//! them with `libm`. A firmware that links its own C library must not link these too.
//!
//! The results equal the C99 definitions for finite input. Infinite and NaN input follows
//! the `libm` functions, not the special cases of C99 Annex G.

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

/// Returns the magnitude of `z`, without overflow in the intermediate squares.
#[unsafe(no_mangle)]
extern "C" fn cabsf(z: ComplexF32) -> f32 {
    libm::hypotf(z.re, z.im)
}

/// Returns `e` to the power of `z`: `exp(re) * (cos(im) + i sin(im))`.
#[unsafe(no_mangle)]
extern "C" fn cexpf(z: ComplexF32) -> ComplexF32 {
    let scale = libm::expf(z.re);
    let (sin, cos) = libm::sincosf(z.im);

    ComplexF32 {
        re: scale * cos,
        im: scale * sin,
    }
}
