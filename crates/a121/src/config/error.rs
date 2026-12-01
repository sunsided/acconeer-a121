//! Validation errors of a sensor configuration.

use core::fmt;

/// A rule that a [`SensorConfig`](super::SensorConfig) breaks.
///
/// Fields named `subsweep` hold the zero-based index of the subsweep that breaks the rule.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ConfigError {
    /// The configuration has no subsweeps.
    NoSubsweeps,
    /// The number of points is zero.
    NumPointsZero {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// HWAAS is not in `1..=511`.
    HwaasOutOfRange {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// The receiver gain is not in `0..=23`.
    ReceiverGainOutOfRange {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// The step length is not a divisor or a multiple of [`SPARSE_IQ_PPC`](crate::SPARSE_IQ_PPC).
    InvalidStepLength {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// The start point is less than -275.
    StartPointTooLow {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// Loopback is enabled together with profile 2.
    LoopbackWithProfile2 {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// The 19.5 MHz PRF is used with a profile other than profile 1.
    Prf19_5RequiresProfile1 {
        /// Index of the subsweep.
        subsweep: usize,
    },
    /// The end point is farther away than the maximum measurable distance of the PRF.
    RangeExceedsMmd {
        /// Index of the subsweep.
        subsweep: usize,
        /// Approximate end point, in meters.
        end_point_m: f32,
        /// Maximum measurable distance of the PRF, in meters.
        mmd_m: f32,
    },
    /// A subsweep has a higher PRF than the subsweep before it.
    PrfNotDescending {
        /// Index of the subsweep with the higher PRF.
        subsweep: usize,
    },
    /// The frame does not fit into the sensor buffer.
    BufferTooLarge {
        /// Number of points the frame needs.
        required: u32,
        /// Number of points the buffer has.
        available: u32,
    },
    /// The sweeps per frame value is zero.
    SweepsPerFrameZero,
    /// The inter frame idle state is lighter than the inter sweep idle state.
    IdleStateOrder,
    /// The frame rate is higher than the sweep rate allows.
    FrameRateTooHigh,
    /// A rate is not a positive, finite number.
    InvalidRate,
    /// Continuous sweep mode is enabled and a frame rate is set.
    ContinuousSweepWithFrameRate,
    /// Continuous sweep mode is enabled and no sweep rate is set.
    ContinuousSweepWithoutSweepRate,
    /// Continuous sweep mode is enabled and the two idle states are not equal.
    ContinuousSweepIdleStatesDiffer,
}

impl fmt::Display for ConfigError {
    #[expect(
        clippy::too_many_lines,
        reason = "flat match with one message per variant; a split adds no clarity"
    )]
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::NoSubsweeps => f.write_str("the configuration has no subsweeps"),
            Self::NumPointsZero { subsweep } => {
                write!(f, "subsweep {subsweep}: number of points must be 1 or more")
            }
            Self::HwaasOutOfRange { subsweep } => {
                write!(f, "subsweep {subsweep}: HWAAS must be 1 to 511")
            }
            Self::ReceiverGainOutOfRange { subsweep } => {
                write!(f, "subsweep {subsweep}: receiver gain must be 0 to 23")
            }
            Self::InvalidStepLength { subsweep } => write!(
                f,
                "subsweep {subsweep}: step length must be a divisor or multiple of 24"
            ),
            Self::StartPointTooLow { subsweep } => {
                write!(f, "subsweep {subsweep}: start point must be -275 or more")
            }
            Self::LoopbackWithProfile2 { subsweep } => {
                write!(
                    f,
                    "subsweep {subsweep}: loopback is incompatible with profile 2"
                )
            }
            Self::Prf19_5RequiresProfile1 { subsweep } => {
                write!(f, "subsweep {subsweep}: 19.5 MHz PRF needs profile 1")
            }
            Self::RangeExceedsMmd {
                subsweep,
                end_point_m,
                mmd_m,
            } => write!(
                f,
                "subsweep {subsweep}: end point {end_point_m:.3} m is farther than the PRF limit {mmd_m:.2} m"
            ),
            Self::PrfNotDescending { subsweep } => write!(
                f,
                "subsweep {subsweep}: PRF must not be higher than the PRF of the previous subsweep"
            ),
            Self::BufferTooLarge {
                required,
                available,
            } => write!(f, "frame needs {required} points, buffer has {available}"),
            Self::SweepsPerFrameZero => f.write_str("sweeps per frame must be 1 or more"),
            Self::IdleStateOrder => f.write_str(
                "inter frame idle state must be deeper than or equal to inter sweep idle state",
            ),
            Self::FrameRateTooHigh => {
                f.write_str("frame rate is higher than sweep rate / sweeps per frame")
            }
            Self::InvalidRate => f.write_str("rates must be positive and finite"),
            Self::ContinuousSweepWithFrameRate => {
                f.write_str("continuous sweep mode needs an unset frame rate")
            }
            Self::ContinuousSweepWithoutSweepRate => {
                f.write_str("continuous sweep mode needs a sweep rate")
            }
            Self::ContinuousSweepIdleStatesDiffer => {
                f.write_str("continuous sweep mode needs equal idle states")
            }
        }
    }
}

impl core::error::Error for ConfigError {}
