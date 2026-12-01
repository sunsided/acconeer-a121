//! Value types for the detector tuning, with their valid ranges built in.

use core::fmt;

/// Threshold sensitivity of the distance detector, from 0.0 (fewest detections) to 1.0
/// (most detections). Stored as per-mille, as the module register holds it.
///
/// Raise it for weak reflectors, such as a hand beyond half a meter; lower it if peaks
/// appear without a target.
///
/// ```
/// use xm125::Sensitivity;
///
/// assert_eq!(Sensitivity::from_fraction(0.8).permille(), 800);
/// assert_eq!(Sensitivity::from_fraction(1.7), Sensitivity::MAX);
/// assert_eq!(Sensitivity::from_permille(1001), None);
/// ```
#[derive(Debug, Copy, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sensitivity(u16);

impl Sensitivity {
    /// 0.0: the fewest detections.
    pub const MIN: Self = Self(0);
    /// 0.5: the module's power-up value.
    pub const DEFAULT: Self = Self(500);
    /// 1.0: the most detections.
    pub const MAX: Self = Self(1000);

    /// Creates a sensitivity from per-mille (0 to 1000), or `None` above 1000.
    #[must_use]
    pub const fn from_permille(permille: u16) -> Option<Self> {
        if permille <= Self::MAX.0 {
            Some(Self(permille))
        } else {
            None
        }
    }

    /// Creates a sensitivity from a fraction, clamped to 0.0..=1.0 and rounded to
    /// per-mille. NaN becomes 0.0.
    #[must_use]
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the value is clamped to 0.0..=1.0 first, so the result is 0..=1000"
    )]
    pub fn from_fraction(fraction: f32) -> Self {
        let clamped = if fraction.is_nan() {
            0.0
        } else {
            fraction.clamp(0.0, 1.0)
        };

        Self((clamped * 1000.0 + 0.5) as u16)
    }

    /// Returns the value in per-mille (0 to 1000), the unit of the register.
    #[must_use]
    pub const fn permille(self) -> u16 {
        self.0
    }

    /// Returns the value as a fraction (0.0 to 1.0).
    #[must_use]
    pub fn fraction(self) -> f32 {
        f32::from(self.0) / 1000.0
    }
}

impl Default for Sensitivity {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Clamps to 0.0..=1.0, see [`Sensitivity::from_fraction`].
impl From<f32> for Sensitivity {
    fn from(fraction: f32) -> Self {
        Self::from_fraction(fraction)
    }
}

impl fmt::Display for Sensitivity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{:03}", self.0 / 1000, self.0 % 1000)
    }
}

/// Signal quality of the distance and presence detectors in dB, stored as milli-dB like the
/// registers.
///
/// Higher values average more samples per point (more HWAAS): better SNR, longer
/// measurements and more power.
///
/// ```
/// use xm125::SignalQuality;
///
/// assert_eq!(SignalQuality::from_db(30.0).millidb(), 30_000);
/// assert_eq!(SignalQuality::DEFAULT.db(), 20.8);
/// ```
#[derive(Debug, Copy, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SignalQuality(i32);

impl SignalQuality {
    /// 20.8 dB: the power-up value of the distance detector.
    pub const DEFAULT: Self = Self(20_800);

    /// 15 dB: the power-up value of the presence detector.
    pub const PRESENCE_DEFAULT: Self = Self(15_000);

    /// Creates a signal quality from milli-dB, the unit of the register.
    #[must_use]
    pub const fn from_millidb(millidb: i32) -> Self {
        Self(millidb)
    }

    /// Creates a signal quality from dB, rounded to milli-dB. NaN becomes 0 dB; values
    /// beyond the `i32` range saturate.
    #[must_use]
    pub fn from_db(db: f32) -> Self {
        Self(milli_signed(db))
    }

    /// Returns the value in milli-dB.
    #[must_use]
    pub const fn millidb(self) -> i32 {
        self.0
    }

    /// Returns the value in dB.
    #[must_use]
    #[expect(
        clippy::cast_precision_loss,
        reason = "useful signal qualities are far below 2^24 milli-dB, which is exact in f32"
    )]
    pub fn db(self) -> f32 {
        self.0 as f32 / 1000.0
    }
}

impl Default for SignalQuality {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Converts dB, see [`SignalQuality::from_db`].
impl From<f32> for SignalQuality {
    fn from(db: f32) -> Self {
        Self::from_db(db)
    }
}

/// Converts a value to signed milli-units, rounded half away from zero. NaN becomes 0;
/// values beyond the `i32` range saturate.
#[expect(
    clippy::cast_possible_truncation,
    reason = "float-to-integer casts saturate, which is the documented behavior"
)]
pub(crate) fn milli_signed(value: f32) -> i32 {
    let scaled = value * 1000.0;
    let rounded = if scaled < 0.0 {
        scaled - 0.5
    } else {
        scaled + 0.5
    };

    rounded as i32
}

/// Converts a non-negative value to milli-units, rounded. Negative values and NaN become 0;
/// values beyond the range saturate (float-to-integer `as` casts saturate).
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the cast saturates by definition, which is the documented behavior"
)]
pub(crate) fn milli_unsigned(value: f32) -> u32 {
    (value * 1000.0 + 0.5) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensitivity_edges() {
        assert_eq!(Sensitivity::from_fraction(f32::NAN), Sensitivity::MIN);
        assert_eq!(Sensitivity::from_fraction(-3.0), Sensitivity::MIN);
        assert_eq!(Sensitivity::from_fraction(0.0005).permille(), 1);
        assert_eq!(Sensitivity::from_permille(1000), Some(Sensitivity::MAX));
        assert!((Sensitivity::from_fraction(0.25).fraction() - 0.25).abs() < 1e-6);
    }

    #[test]
    fn signal_quality_rounding() {
        assert_eq!(SignalQuality::from_db(-12.3456).millidb(), -12_346);
        assert_eq!(SignalQuality::from_db(f32::NAN).millidb(), 0);
        assert_eq!(SignalQuality::from_db(1e12).millidb(), i32::MAX);
    }
}
