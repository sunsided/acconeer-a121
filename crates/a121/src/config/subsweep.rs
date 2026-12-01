//! Configuration of one subsweep: a contiguous range of measured points.

use super::{ConfigError, Prf, Profile};
use crate::{APPROX_BASE_STEP_LENGTH_M, SPARSE_IQ_PPC};

/// Largest valid HWAAS value.
pub const MAX_HWAAS: u16 = 511;

/// Largest valid receiver gain value.
pub const MAX_RECEIVER_GAIN: u8 = 23;

/// Smallest valid start point.
pub const MIN_START_POINT: i32 = -275;

/// Configuration of one subsweep.
///
/// A sweep is made of 1 to [`MAX_SUBSWEEPS`](super::MAX_SUBSWEEPS) subsweeps. Each subsweep
/// measures `num_points` points, starting at `start_point` and spaced `step_length` base
/// points apart. One base point is about [`APPROX_BASE_STEP_LENGTH_M`] (2.5 mm).
///
/// The defaults are the defaults of the Acconeer SDK.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[expect(
    clippy::struct_excessive_bools,
    reason = "the fields mirror independent RSS config switches one to one"
)]
pub struct SubsweepConfig {
    /// First measured point, in base points from the sensor. Must be -275 or more.
    pub start_point: i32,
    /// Number of measured points. Must be 1 or more.
    pub num_points: u16,
    /// Distance between measured points, in base points.
    ///
    /// Must be a divisor or a multiple of [`SPARSE_IQ_PPC`] (24).
    pub step_length: u16,
    /// Pulse profile.
    pub profile: Profile,
    /// Hardware accelerated average samples. Must be 1 to 511.
    ///
    /// More samples give better SNR and need more measurement time and power.
    pub hwaas: u16,
    /// Receiver gain setting. Must be 0 to 23.
    pub receiver_gain: u8,
    /// Enables the transmitter. Disable it to measure only noise.
    pub enable_tx: bool,
    /// Enables the internal loopback. Incompatible with profile 2.
    pub enable_loopback: bool,
    /// Enables phase enhancement, which makes the phase stable over distance.
    pub phase_enhancement: bool,
    /// Enables IQ imbalance compensation.
    pub iq_imbalance_compensation: bool,
    /// Pulse repetition frequency.
    pub prf: Prf,
}

impl Default for SubsweepConfig {
    fn default() -> Self {
        Self {
            start_point: 80,
            num_points: 160,
            step_length: 1,
            profile: Profile::Profile3,
            hwaas: 8,
            receiver_gain: 16,
            enable_tx: true,
            enable_loopback: false,
            phase_enhancement: false,
            iq_imbalance_compensation: false,
            prf: Prf::Prf15_6MHz,
        }
    }
}

impl SubsweepConfig {
    /// Returns the last measured point, in base points.
    #[must_use]
    pub fn end_point(&self) -> i64 {
        let span = i64::from(self.num_points.saturating_sub(1)) * i64::from(self.step_length);
        i64::from(self.start_point) + span
    }

    /// Returns the distance of the point at `index` in meters.
    ///
    /// Use [`Metadata::base_step_length_m`](crate::Metadata::base_step_length_m) for
    /// `base_step_length_m` once a session is set up.
    #[must_use]
    #[expect(
        clippy::cast_precision_loss,
        reason = "point positions are below 2^24 in magnitude, so f32 is exact"
    )]
    pub fn distance_m(&self, index: u16, base_step_length_m: f32) -> f32 {
        let point = i64::from(self.start_point) + i64::from(index) * i64::from(self.step_length);
        point as f32 * base_step_length_m
    }

    /// Checks the rules of this subsweep.
    ///
    /// # Errors
    ///
    /// Returns the first [`ConfigError`] that applies. `index` goes into the error.
    pub fn validate(&self, index: usize) -> Result<(), ConfigError> {
        self.validate_ranges(index)?;
        self.validate_combinations(index)?;
        self.validate_mmd(index)
    }

    /// Checks that each field is in its valid range.
    fn validate_ranges(&self, subsweep: usize) -> Result<(), ConfigError> {
        if self.num_points == 0 {
            return Err(ConfigError::NumPointsZero { subsweep });
        }

        if !(1..=MAX_HWAAS).contains(&self.hwaas) {
            return Err(ConfigError::HwaasOutOfRange { subsweep });
        }

        if self.receiver_gain > MAX_RECEIVER_GAIN {
            return Err(ConfigError::ReceiverGainOutOfRange { subsweep });
        }

        if !is_valid_step_length(self.step_length) {
            return Err(ConfigError::InvalidStepLength { subsweep });
        }

        if self.start_point < MIN_START_POINT {
            return Err(ConfigError::StartPointTooLow { subsweep });
        }

        Ok(())
    }

    /// Checks the combinations of profile, PRF and loopback.
    fn validate_combinations(&self, subsweep: usize) -> Result<(), ConfigError> {
        if self.enable_loopback && self.profile == Profile::Profile2 {
            return Err(ConfigError::LoopbackWithProfile2 { subsweep });
        }

        if self.prf == Prf::Prf19_5MHz && self.profile != Profile::Profile1 {
            return Err(ConfigError::Prf19_5RequiresProfile1 { subsweep });
        }

        Ok(())
    }

    /// Checks that the end point is not farther than the maximum measurable distance.
    fn validate_mmd(&self, subsweep: usize) -> Result<(), ConfigError> {
        let end_point_m =
            self.distance_m(self.num_points.saturating_sub(1), APPROX_BASE_STEP_LENGTH_M);
        let mmd_m = self.prf.max_measurable_distance_m();

        if end_point_m > mmd_m {
            return Err(ConfigError::RangeExceedsMmd {
                subsweep,
                end_point_m,
                mmd_m,
            });
        }

        Ok(())
    }
}

/// Returns `true` if `step_length` is a divisor or a multiple of [`SPARSE_IQ_PPC`].
fn is_valid_step_length(step_length: u16) -> bool {
    step_length != 0
        && (SPARSE_IQ_PPC.is_multiple_of(step_length) || step_length.is_multiple_of(SPARSE_IQ_PPC))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_is_valid() {
        assert_eq!(SubsweepConfig::default().validate(0), Ok(()));
    }

    #[test]
    fn step_length_rules() {
        for ok in [1, 2, 3, 4, 6, 8, 12, 24, 48, 72] {
            assert!(is_valid_step_length(ok), "{ok} must be valid");
        }

        for bad in [0, 5, 7, 9, 25, 36] {
            assert!(!is_valid_step_length(bad), "{bad} must be invalid");
        }
    }

    #[test]
    fn prf_19_5_needs_profile_1() {
        let config = SubsweepConfig {
            prf: Prf::Prf19_5MHz,
            ..SubsweepConfig::default()
        };
        assert_eq!(
            config.validate(2),
            Err(ConfigError::Prf19_5RequiresProfile1 { subsweep: 2 })
        );
    }

    #[test]
    fn range_beyond_mmd_is_rejected() {
        let config = SubsweepConfig {
            start_point: 2000,
            num_points: 100,
            ..SubsweepConfig::default()
        };
        assert!(matches!(
            config.validate(0),
            Err(ConfigError::RangeExceedsMmd { .. })
        ));
    }

    #[test]
    fn distance_uses_start_and_step() {
        let config = SubsweepConfig {
            start_point: 100,
            step_length: 4,
            ..SubsweepConfig::default()
        };
        let d = config.distance_m(10, 0.0025);
        assert!((d - 0.35).abs() < 1e-6, "distance was {d}");
    }
}
