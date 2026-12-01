//! Enumerations of the A121 configuration: profile, PRF and idle state.

/// Pulse profile. A higher profile sends longer pulses.
///
/// Longer pulses give more energy (better SNR, longer range) but worse distance
/// resolution. Profile 1 has the shortest pulse.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Profile {
    /// Shortest pulse. Best resolution, highest direct leakage close to the sensor.
    Profile1 = 1,
    /// Short pulse.
    Profile2 = 2,
    /// Medium pulse. Default.
    #[default]
    Profile3 = 3,
    /// Long pulse.
    Profile4 = 4,
    /// Longest pulse. Most energy, worst resolution.
    Profile5 = 5,
}

impl Profile {
    /// All profiles, in ascending order.
    pub const ALL: [Self; 5] = [
        Self::Profile1,
        Self::Profile2,
        Self::Profile3,
        Self::Profile4,
        Self::Profile5,
    ];

    /// Returns the profile number (1 to 5).
    #[must_use]
    pub const fn number(self) -> u8 {
        self as u8
    }

    /// Returns the profile for a profile number, or `None` if the number is not 1 to 5.
    #[must_use]
    pub const fn from_number(number: u8) -> Option<Self> {
        match number {
            1 => Some(Self::Profile1),
            2 => Some(Self::Profile2),
            3 => Some(Self::Profile3),
            4 => Some(Self::Profile4),
            5 => Some(Self::Profile5),
            _ => None,
        }
    }
}

/// Pulse repetition frequency (PRF).
///
/// The PRF sets the maximum measurable distance (MMD): the end point of a subsweep must
/// not be farther away. It also sets the maximum unambiguous range (MUR): objects farther
/// away can fold back into the measured range.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Prf {
    /// 19.5 MHz. Only valid with [`Profile::Profile1`].
    Prf19_5MHz,
    /// 15.6 MHz. Default.
    #[default]
    Prf15_6MHz,
    /// 13.0 MHz.
    Prf13_0MHz,
    /// 8.7 MHz.
    Prf8_7MHz,
    /// 6.5 MHz.
    Prf6_5MHz,
    /// 5.2 MHz.
    Prf5_2MHz,
}

impl Prf {
    /// All PRFs, from the highest to the lowest frequency.
    pub const ALL: [Self; 6] = [
        Self::Prf19_5MHz,
        Self::Prf15_6MHz,
        Self::Prf13_0MHz,
        Self::Prf8_7MHz,
        Self::Prf6_5MHz,
        Self::Prf5_2MHz,
    ];

    /// Returns the frequency in hertz.
    #[must_use]
    pub const fn frequency_hz(self) -> u32 {
        match self {
            Self::Prf19_5MHz => 19_500_000,
            Self::Prf15_6MHz => 15_600_000,
            Self::Prf13_0MHz => 13_000_000,
            Self::Prf8_7MHz => 8_700_000,
            Self::Prf6_5MHz => 6_500_000,
            Self::Prf5_2MHz => 5_200_000,
        }
    }

    /// Returns the maximum measurable distance (MMD) in meters.
    #[must_use]
    pub const fn max_measurable_distance_m(self) -> f32 {
        match self {
            Self::Prf19_5MHz => 3.1,
            Self::Prf15_6MHz => 5.1,
            Self::Prf13_0MHz => 7.0,
            Self::Prf8_7MHz => 12.7,
            Self::Prf6_5MHz => 18.5,
            Self::Prf5_2MHz => 24.3,
        }
    }

    /// Returns the maximum unambiguous range (MUR) in meters.
    #[must_use]
    pub const fn max_unambiguous_range_m(self) -> f32 {
        match self {
            Self::Prf19_5MHz => 7.7,
            Self::Prf15_6MHz => 9.6,
            Self::Prf13_0MHz => 11.5,
            Self::Prf8_7MHz => 17.3,
            Self::Prf6_5MHz => 23.1,
            Self::Prf5_2MHz => 28.8,
        }
    }
}

/// Power state of the sensor between sweeps or frames.
///
/// A deeper state uses less power but needs more time to wake up. The declaration order
/// is from deepest to lightest, so `a < b` means "`a` is deeper than `b`".
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum IdleState {
    /// Deepest state. Lowest power, longest wake-up time.
    DeepSleep,
    /// Middle state.
    Sleep,
    /// Lightest state. Highest power, no wake-up time.
    Ready,
}
