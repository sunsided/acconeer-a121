//! Deterministic generator of the synthetic replay recordings.
//!
//! The echoes are Gaussian envelopes with the phase of the round trip, and the noise
//! comes from the `SplitMix64` hash of the sample index, so every run generates the
//! same bytes. No sensor and no Acconeer software is involved.

use std::f64::consts::TAU;

use a121::exploration::XM125_SENSOR_ID;
use a121::metadata::SubsweepValues;
use a121::{Frame, Iq, Metadata, ResultInfo, SensorConfig, SessionConfig};
use a121_dsp::algo::PERCEIVED_WAVELENGTH_M;
use a121_dsp::distance::{self, DetectorContext, GroupFrame};
use radar::Setup;
use radar::detector::{DetectorSetup, Mode};
use radar::presets::Preset;

/// One measurement of a session: one frame per sensor, in group order.
pub type Measurement = Vec<Vec<(ResultInfo, Vec<Iq>)>>;

/// Ticks per second of the synthetic recordings.
const TICKS_PER_SECOND: u32 = 1000;

/// Ticks between two frames: 10 Hz, the frame rate of the presets.
const FRAME_TICKS: u32 = 100;

/// A point reflector of a synthetic scene.
#[derive(Debug, Clone, Copy)]
struct Reflector {
    /// Distance at time 0, in meters.
    distance_m: f64,
    /// Radial speed, in meters per second. Positive values move away.
    speed_mps: f64,
    /// Peak amplitude of the echo.
    amplitude: f64,
    /// Amplitude of a sinusoidal sway around the moving distance, in meters.
    sway_m: f64,
    /// Frequency of the sway, in hertz.
    sway_hz: f64,
}

impl Reflector {
    /// A reflector that does not move.
    const fn fixed(distance_m: f64, amplitude: f64) -> Self {
        Self::moving(distance_m, 0.0, amplitude)
    }

    /// A reflector that moves at a constant speed.
    const fn moving(distance_m: f64, speed_mps: f64, amplitude: f64) -> Self {
        Self {
            distance_m,
            speed_mps,
            amplitude,
            sway_m: 0.0,
            sway_hz: 0.0,
        }
    }

    /// The complex echo at a point `point_m` away, at time `t_s`.
    fn echo(&self, point_m: f64, t_s: f64) -> (f64, f64) {
        let distance =
            self.distance_m + self.speed_mps * t_s + self.sway_m * (TAU * self.sway_hz * t_s).sin();
        let envelope = self.amplitude * (-((point_m - distance) / 0.06).powi(2)).exp();
        let phase = TAU * distance / PERCEIVED_WAVELENGTH_M;

        (envelope * phase.cos(), envelope * phase.sin())
    }
}

/// Returns deterministic noise in `-amplitude..=amplitude` for sample `index`. Uses the
/// `SplitMix64` hash.
fn noise(index: u64, amplitude: f64) -> f64 {
    let mut z = index.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^= z >> 31;
    let unit = f64::from(u32::try_from(z >> 32).expect("32 bits fit")) / f64::from(u32::MAX);

    amplitude * (2.0 * unit - 1.0)
}

/// Rounds a complex value to one IQ point, saturated to the `i16` range.
#[expect(
    clippy::cast_possible_truncation,
    reason = "the values are rounded and clamped to the i16 range first"
)]
fn iq(re: f64, im: f64) -> Iq {
    let point = |v: f64| v.round().clamp(-32_768.0, 32_767.0) as i16;
    Iq::new(point(re), point(im))
}

/// Builds frame `frame` of `config`: the echoes of `scene` plus noise of amplitude
/// `noise_amplitude`. `seed` separates the noise of the groups of a session.
fn synthetic_frame(
    config: &SensorConfig,
    frame: u32,
    scene: &[Reflector],
    noise_amplitude: f64,
    seed: u64,
) -> Vec<Iq> {
    // Without a sweep rate, the sweeps follow each other at about 1 kHz.
    let sweep_rate = f64::from(config.sweep_rate.unwrap_or(1000.0));
    let frame_s = f64::from(frame * FRAME_TICKS) / f64::from(TICKS_PER_SECOND);
    let base_step_m = f64::from(a121::APPROX_BASE_STEP_LENGTH_M);
    let mut data = Vec::with_capacity(usize::try_from(config.frame_points()).expect("fits"));
    let mut index = (seed << 48) | (u64::from(frame) << 24);

    for sweep in 0..config.sweeps_per_frame {
        let t_s = frame_s + f64::from(sweep) / sweep_rate;
        for subsweep in &config.subsweeps {
            for i in 0..subsweep.num_points {
                let point = subsweep.start_point + i32::from(i) * i32::from(subsweep.step_length);
                let point_m = f64::from(point) * base_step_m;
                let mut re = noise(index, noise_amplitude);
                let mut im = noise(index + 1, noise_amplitude);
                for reflector in scene {
                    let (echo_re, echo_im) = reflector.echo(point_m, t_s);
                    re += echo_re;
                    im += echo_im;
                }
                data.push(iq(re, im));
                index += 2;
            }
        }
    }

    data
}

/// Returns the frame status of frame `frame`, with a temperature that drifts slowly.
fn frame_info(frame: u32) -> ResultInfo {
    ResultInfo {
        tick: frame * FRAME_TICKS,
        temperature: 25 + i16::try_from(frame / 4).expect("few frames"),
        ..ResultInfo::default()
    }
}

/// Returns the measurements of `session` for `frames` frames. `scene` gives the
/// reflectors of each frame.
fn measurements(
    session: &SessionConfig,
    frames: u32,
    noise_amplitude: f64,
    scene: impl Fn(u32) -> Vec<Reflector>,
) -> Vec<Measurement> {
    (0..frames)
        .map(|frame| {
            let reflectors = scene(frame);
            session
                .groups
                .iter()
                .zip(0_u64..)
                .map(|(group, seed)| {
                    let config = &group.first().expect("groups are not empty").config;
                    vec![(
                        frame_info(frame),
                        synthetic_frame(config, frame, &reflectors, noise_amplitude, seed),
                    )]
                })
                .collect()
        })
        .collect()
}

/// Builds a single-sensor setup with the metadata the sensor would report for `config`.
fn setup(config: SensorConfig) -> Setup {
    let mut offsets = SubsweepValues::new();
    let mut lengths = SubsweepValues::new();
    let mut offset = 0;
    for subsweep in &config.subsweeps {
        offsets.push(offset).expect("at most 4 subsweeps");
        lengths
            .push(u32::from(subsweep.num_points))
            .expect("at most 4 subsweeps");
        offset += u32::from(subsweep.num_points);
    }

    Setup {
        metadata: Metadata {
            frame_data_length: config.frame_points(),
            sweep_data_length: config.sweep_points(),
            subsweep_data_offset: offsets,
            subsweep_data_length: lengths,
            calibration_temperature: 25,
            base_step_length_m: a121::APPROX_BASE_STEP_LENGTH_M,
            max_sweep_rate: 1000.0,
            high_speed_mode: None,
            tick_period_us: 0,
        },
        session: SessionConfig::single(XM125_SENSOR_ID, config),
        ticks_per_second: TICKS_PER_SECOND,
        detector: None,
    }
}

/// Returns the sensor config of a pipeline preset.
fn preset_config(preset: Preset) -> SensorConfig {
    preset.sensor_config().expect("a pipeline preset")
}

/// Range-Doppler preset: static clutter, a person walking toward the sensor and a
/// slower one walking away.
pub fn range_doppler() -> (Setup, Vec<Measurement>) {
    let setup = setup(preset_config(Preset::RangeDoppler));
    let frames = measurements(&setup.session, 6, 40.0, |_| {
        vec![
            Reflector::fixed(0.2, 1500.0),
            Reflector::moving(1.1, -0.5, 800.0),
            Reflector::moving(0.5, 0.3, 500.0),
        ]
    });

    (setup, frames)
}

/// Presence preset: a wall, and from frame 6 on a person who breathes and sways.
pub fn presence() -> (Setup, Vec<Measurement>) {
    let setup = setup(preset_config(Preset::Presence));
    let frames = measurements(&setup.session, 16, 30.0, |frame| {
        let mut scene = vec![Reflector::fixed(2.3, 1200.0)];
        if frame >= 6 {
            scene.push(Reflector {
                sway_m: 0.01,
                sway_hz: 0.3,
                ..Reflector::fixed(1.2, 600.0)
            });
        }
        scene
    });

    (setup, frames)
}

/// Distance preset: a fixed reflector and a slowly moving one.
pub fn distance() -> (Setup, Vec<Measurement>) {
    let setup = setup(preset_config(Preset::Distance));
    let frames = measurements(&setup.session, 3, 30.0, |_| {
        vec![
            Reflector::fixed(0.8, 2000.0),
            Reflector::moving(2.0, 0.2, 900.0),
        ]
    });

    (setup, frames)
}

/// Speed detector preset: a target that moves away, then comes back.
pub fn speed_detector() -> (Setup, Vec<Measurement>) {
    let Mode::Speed(config) = Preset::Speed.mode() else {
        panic!("the speed preset runs the speed detector");
    };
    let sensor = config.sensor_config().expect("speed sensor config");
    let subsweep = &sensor.subsweeps[0];
    let target_m = f64::from(subsweep.start_point + 3 * i32::from(subsweep.step_length))
        * f64::from(a121::APPROX_BASE_STEP_LENGTH_M);
    let setup = Setup {
        detector: Some(DetectorSetup::Speed { config }),
        ..setup(sensor)
    };
    let frames = measurements(&setup.session, 5, 10.0, |frame| {
        let speed = if frame < 3 { 1.2 } else { -0.7 };
        vec![Reflector::moving(target_m, speed, 1000.0)]
    });

    (setup, frames)
}

/// Distance detector preset: calibrated on synthetic loopback and noise frames, then a
/// strong reflector at 1.5 m and a weaker one at 2.4 m.
pub fn distance_detector() -> (Setup, Vec<Measurement>) {
    let Mode::Distance(config) = Preset::DistanceDetector.mode() else {
        panic!("the distance detector preset runs the distance detector");
    };
    let detector =
        distance::Detector::new(config.clone(), &[XM125_SENSOR_ID]).expect("distance detector");
    let mut context = DetectorContext::default();

    // A loopback peak at point 0 of the offset subsweep (index 30) means no offset.
    let offset: Vec<Iq> = (0..50_i32)
        .map(|i| iq(4000.0 * (-(f64::from(i - 30) / 4.0).powi(2)).exp(), 0.0))
        .collect();
    detector
        .calibrate_offset(
            &mut context,
            XM125_SENSOR_ID,
            &Frame::new(&offset, 50).expect("offset frame"),
        )
        .expect("offset calibration");

    let noise_session = detector.noise_session_config();
    let noise_frames = measurements(&noise_session, 1, 20.0, |_| Vec::new());
    let group_frames: Vec<GroupFrame<'_>> = noise_frames[0]
        .iter()
        .zip(&noise_session.groups)
        .map(|(group, sensors)| {
            let (info, data) = &group[0];
            let len = usize::try_from(sensors[0].config.sweep_points()).expect("fits");
            GroupFrame {
                frame: Frame::new(data, len).expect("noise frame"),
                info: *info,
            }
        })
        .collect();
    detector
        .calibrate_noise(&mut context, XM125_SENSOR_ID, &group_frames)
        .expect("noise calibration");

    let session = detector.session_config().clone();
    let first = session.first().expect("one sensor").config.clone();
    let setup = Setup {
        session,
        detector: Some(DetectorSetup::Distance {
            config,
            context: Box::new(context),
        }),
        ..setup(first)
    };
    let frames = measurements(&setup.session, 4, 20.0, |_| {
        vec![Reflector::fixed(1.5, 3000.0), Reflector::fixed(2.4, 1500.0)]
    });

    (setup, frames)
}
