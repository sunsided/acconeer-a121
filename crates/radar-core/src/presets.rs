//! Ready-made sensor configurations for the radar views.

use a121::{Prf, Profile, SensorConfig, SubsweepConfig};

/// A named sensor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Preset {
    /// 0.15 m to 1.35 m, 32 sweeps at 1 kHz: velocity range ±1.25 m/s at 8 cm/s resolution.
    RangeDoppler,
    /// 0.3 m to 2.5 m with coarse steps and long pulses, tuned for presence detection.
    Presence,
    /// 0.2 m to 3.2 m with fine steps, for the range profile and waterfall.
    Distance,
}

impl Preset {
    /// All presets.
    pub const ALL: [Self; 3] = [Self::RangeDoppler, Self::Presence, Self::Distance];

    /// Returns a short display name.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::RangeDoppler => "range-Doppler",
            Self::Presence => "presence",
            Self::Distance => "distance",
        }
    }

    /// Returns the sensor configuration. It always passes [`SensorConfig::validate`].
    #[must_use]
    pub fn config(self) -> SensorConfig {
        match self {
            Self::RangeDoppler => single(
                SubsweepConfig {
                    start_point: 60,
                    num_points: 80,
                    step_length: 6,
                    profile: Profile::Profile2,
                    // HWAAS 8 limits this range to 972 Hz; 4 allows 1682 Hz (measured on an XM125).
                    hwaas: 4,
                    ..SubsweepConfig::default()
                },
                32,
                Some(1000.0),
                10.0,
            ),
            Self::Presence => single(
                SubsweepConfig {
                    start_point: 120,
                    num_points: 37,
                    step_length: 24,
                    profile: Profile::Profile4,
                    hwaas: 32,
                    prf: Prf::Prf13_0MHz,
                    ..SubsweepConfig::default()
                },
                16,
                None,
                10.0,
            ),
            Self::Distance => single(
                SubsweepConfig {
                    start_point: 80,
                    num_points: 200,
                    step_length: 6,
                    profile: Profile::Profile3,
                    hwaas: 16,
                    ..SubsweepConfig::default()
                },
                8,
                None,
                20.0,
            ),
        }
    }
}

/// Builds a config with one subsweep.
fn single(
    subsweep: SubsweepConfig,
    sweeps_per_frame: u16,
    sweep_rate: Option<f32>,
    frame_rate: f32,
) -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame,
        sweep_rate,
        frame_rate: Some(frame_rate),
        ..SensorConfig::default()
    };
    config.subsweeps[0] = subsweep;
    config
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_valid() {
        for preset in Preset::ALL {
            assert_eq!(preset.config().validate(), Ok(()), "{}", preset.name());
        }
    }
}
