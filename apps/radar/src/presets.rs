//! Ready-made sensor configurations and detectors for the radar views.

use a121::{Prf, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::{distance, speed};

use crate::detector::Mode;

/// A named sensor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Preset {
    /// 0.15 m to 1.35 m, 32 sweeps at 1 kHz: velocity range ±1.25 m/s at 8 cm/s resolution.
    RangeDoppler,
    /// 0.3 m to 2.5 m with coarse steps and long pulses, tuned for presence detection.
    Presence,
    /// 0.2 m to 3.2 m with fine steps, for the range profile and waterfall.
    Distance,
    /// The distance detector from 0.25 m to 3 m at 10 Hz. It calibrates before it starts.
    DistanceDetector,
    /// The speed detector from 0.3 m to about 1.6 m, up to 3 m/s, at 10 Hz.
    Speed,
    /// The close range group of the distance detector at 5 Hz, for the compensation bench
    /// checks: subsweep 0 is a loopback point, subsweep 1 measures from about 0 m to
    /// 0.2 m, and subsweep 2 repeats subsweep 1 with the transmitter off as a noise
    /// reference.
    Loopback,
}

impl Preset {
    /// All presets.
    pub const ALL: [Self; 6] = [
        Self::RangeDoppler,
        Self::Presence,
        Self::Distance,
        Self::DistanceDetector,
        Self::Speed,
        Self::Loopback,
    ];

    /// Returns a short display name.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::RangeDoppler => "range-Doppler",
            Self::Presence => "presence",
            Self::Distance => "distance",
            Self::DistanceDetector => "distance detector",
            Self::Speed => "speed",
            Self::Loopback => "loopback",
        }
    }

    /// Returns what a live source sets up for this preset.
    #[must_use]
    pub fn mode(self) -> Mode {
        match self {
            Self::DistanceDetector => Mode::Distance(distance::DetectorConfig {
                // The 50 Hz default of the detector is more than a serial link carries.
                update_rate: Some(10.0),
                ..distance::DetectorConfig::default()
            }),
            Self::Speed => Mode::Speed(speed::DetectorConfig {
                start_point: 120,
                num_points: 8,
                max_speed: 3.0,
                frame_rate: Some(10.0),
                ..speed::DetectorConfig::default()
            }),
            Self::RangeDoppler | Self::Presence | Self::Distance | Self::Loopback => {
                Mode::Sensor(self.sensor_config().unwrap_or_default())
            }
        }
    }

    /// Returns the sensor configuration of a range-Doppler preset, or `None` for a
    /// detector preset. A returned config always passes [`SensorConfig::validate`].
    #[must_use]
    pub fn sensor_config(self) -> Option<SensorConfig> {
        let config = match self {
            Self::DistanceDetector | Self::Speed => return None,
            Self::Loopback => return loopback(),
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
        };

        Some(config)
    }
}

/// Returns the config of [`Preset::Loopback`]: the close range group of the distance
/// detector with leakage cancellation (loopback subsweep, then profile 1 from about 0 m),
/// plus the profile 1 subsweep again with the transmitter off.
fn loopback() -> Option<SensorConfig> {
    let detector = distance::DetectorConfig {
        start_m: 0.0,
        end_m: 0.2,
        close_range_leakage_cancellation: true,
        update_rate: None,
        ..distance::DetectorConfig::default()
    };
    let session = distance::translation::session_config(&detector, &[1]).ok()?;
    let mut config = session.first()?.config.clone();
    let mut tx_off = *config.subsweeps.get(1)?;
    tx_off.enable_tx = false;
    config.subsweeps.push(tx_off).ok()?;
    // 5 Hz keeps a 30 min temperature run under the frame limit of radar-characterize.
    config.frame_rate = Some(5.0);
    Some(config)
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
            let name = preset.name();

            match preset.mode() {
                Mode::Sensor(config) => assert_eq!(config.validate(), Ok(()), "{name}"),
                Mode::Distance(config) => {
                    let detector = distance::Detector::new(config, &[1]).unwrap();
                    assert_eq!(detector.session_config().validate(), Ok(()), "{name}");
                    assert_eq!(detector.noise_session_config().validate(), Ok(()), "{name}");
                }
                Mode::Speed(config) => {
                    let sensor = config.sensor_config().unwrap();
                    assert_eq!(sensor.validate(), Ok(()), "{name}");
                }
            }
        }
    }

    #[test]
    fn loopback_preset_has_the_close_range_layout() {
        let config = Preset::Loopback.sensor_config().unwrap();
        let [loopback, close, tx_off] = config.subsweeps.as_slice() else {
            panic!("3 subsweeps: {:?}", config.subsweeps);
        };
        assert!(loopback.enable_loopback && loopback.num_points == 1);
        assert!(!close.enable_loopback && close.enable_tx);
        assert_eq!(close.profile, Profile::Profile1);
        assert_eq!(
            *tx_off,
            SubsweepConfig {
                enable_tx: false,
                ..*close
            }
        );
        assert!(config.frame_points() <= 4095, "{}", config.frame_points());
    }
}
