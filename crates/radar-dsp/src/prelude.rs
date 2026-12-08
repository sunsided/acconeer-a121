//! Names that the `std` prelude gives and a `no_std` crate must import.
//!
//! Every module imports this with `use crate::prelude::*;`. Without the `std` feature, the
//! module also brings [`num_traits::Float`] into scope. The float methods (`sqrt`, `sin`,
//! `ln`, ...) then come from `libm`. With `std`, the inherent methods of `f32` and `f64`
//! take precedence, so the results stay the same.
//!
//! A test build links `std` and so has the inherent methods also. Thus the float import is
//! only in non-test builds without `std`.

pub(crate) use alloc::vec;
pub(crate) use alloc::vec::Vec;
#[cfg(not(any(feature = "std", test)))]
pub(crate) use num_traits::Float as _;
