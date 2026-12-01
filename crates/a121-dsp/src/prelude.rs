//! Names that the `std` prelude gives and a `no_std` crate must import.
//!
//! Every module imports this with `use crate::prelude::*;`. Without the `std` feature, the
//! module also brings [`num_traits::Float`] and `RoundTiesEven` into scope. The float
//! methods (`sqrt`, `sin`, `ln`, `round_ties_even`, ...) then come from `libm`. With `std`,
//! the inherent methods of `f32` and `f64` take precedence, so the results stay the same.
//!
//! A test build links `std` and so has the inherent methods also. Thus the float imports
//! are only in non-test builds without `std`.

pub(crate) use alloc::vec;
pub(crate) use alloc::vec::Vec;
#[cfg(not(any(feature = "std", test)))]
pub(crate) use num_traits::Float as _;

/// Rounding to the nearest integer with ties to even, which [`num_traits::Float`] does not
/// have.
#[cfg(not(any(feature = "std", test)))]
pub(crate) trait RoundTiesEven {
    /// Rounds to the nearest integer. A value halfway between two integers rounds to the
    /// even integer, as `f64::round_ties_even` in `std`.
    fn round_ties_even(self) -> Self;
}

#[cfg(not(any(feature = "std", test)))]
impl RoundTiesEven for f64 {
    fn round_ties_even(self) -> Self {
        libm::roundeven(self)
    }
}

#[cfg(not(any(feature = "std", test)))]
impl RoundTiesEven for f32 {
    fn round_ties_even(self) -> Self {
        libm::roundevenf(self)
    }
}
