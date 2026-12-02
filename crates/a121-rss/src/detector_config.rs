//! Parameter checks that the distance and presence detector configs share.
//!
//! A `None` parameter keeps the library value, so every check passes for `None`.

use crate::Error;

/// Checks that every float parameter in `values` is finite.
///
/// # Errors
///
/// Returns [`Error::InvalidParameter`] with the name of the first NaN or infinite value.
pub(crate) fn check_finite(values: &[(&'static str, Option<f32>)]) -> Result<(), Error> {
    match values
        .iter()
        .find(|(_, value)| value.is_some_and(|value| !value.is_finite()))
    {
        Some((name, _)) => Err(Error::InvalidParameter(name)),
        None => Ok(()),
    }
}

/// Checks that the range end comes after the range start, if both are set.
///
/// # Errors
///
/// Returns [`Error::InvalidParameter`] for `end_m` if `end_m` is not greater than
/// `start_m`.
pub(crate) fn check_order(start_m: Option<f32>, end_m: Option<f32>) -> Result<(), Error> {
    match (start_m, end_m) {
        (Some(start), Some(end)) if end <= start => Err(Error::InvalidParameter("end_m")),
        _ => Ok(()),
    }
}

/// Checks that `value` is in `min..=max`.
///
/// # Errors
///
/// Returns [`Error::InvalidParameter`] with `name` if `value` is outside the range.
pub(crate) fn check_range<T: PartialOrd + Copy>(
    name: &'static str,
    value: Option<T>,
    min: T,
    max: T,
) -> Result<(), Error> {
    match value {
        Some(value) if value < min || value > max => Err(Error::InvalidParameter(name)),
        _ => Ok(()),
    }
}
