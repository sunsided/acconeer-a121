//! The distance and speed detectors of `a121-dsp`, as an alternative to the
//! range-Doppler [`Pipeline`](crate::Pipeline).
//!
//! A [`Mode`] tells a live source what to set up. For a detector mode, the source writes
//! a [`DetectorSetup`] into the [`Setup`]. The session then runs a [`DetectorRunner`]
//! instead of the pipeline, and sends one [`DetectorView`] per measurement.
//!
//! ```mermaid
//! flowchart LR
//!     Mode --> Live[LiveSource: calibrate, set up, start]
//!     Live --> Setup[Setup with DetectorSetup]
//!     Recording[recording header] --> Setup
//!     Setup --> Runner[DetectorRunner]
//!     Frames[frames of all groups] --> Runner
//!     Runner --> View[DetectorView]
//! ```

use std::sync::Arc;

use a121::{Frame, Iq, ResultInfo, SensorConfig};
use a121_dsp::axes::distances_m;
use a121_dsp::distance::{self, DetectorContext, DetectorResult, GroupFrame, ProcessorOutput};
use a121_dsp::speed::{self, SpeedResult};
use serde::{Deserialize, Serialize};

use crate::pipeline::FrameClock;
use crate::{Error, Setup};

/// What a live source sets up.
#[derive(Debug, Clone, PartialEq)]
pub enum Mode {
    /// One sensor config for the range-Doppler pipeline.
    Sensor(SensorConfig),
    /// The distance detector. The source runs its calibration steps first.
    Distance(distance::DetectorConfig),
    /// The speed detector.
    Speed(speed::DetectorConfig),
}

/// The detector of a session and the data it needs to process the frames.
///
/// The recording header stores it, so that a replay runs the same detector.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "kebab-case")]
pub enum DetectorSetup {
    /// The distance detector.
    Distance {
        /// The detector configuration. It gives the session config of the setup.
        config: distance::DetectorConfig,
        /// The calibration of the live sensor, made before the session started.
        context: Box<DetectorContext>,
    },
    /// The speed detector.
    Speed {
        /// The detector configuration. It gives the sensor config of the setup.
        config: speed::DetectorConfig,
    },
}

/// Everything the detector views show for one measurement.
#[derive(Debug, Clone)]
pub struct DetectorView {
    /// Number of measurements since the session (re)started.
    pub frame_index: u64,
    /// Status of the frame of the first group.
    pub info: ResultInfo,
    /// Measured frame rate, in hertz. 0 until the second measurement.
    pub frame_rate_hz: f32,
    /// The detector output.
    pub output: DetectorOutput,
}

/// The output of one detector for one measurement.
#[derive(Debug, Clone)]
pub enum DetectorOutput {
    /// Distance detector result.
    Distance(DetectorResult),
    /// Speed detector result.
    Speed(SpeedOutput),
}

/// The speed detector result with its distance axis.
#[derive(Debug, Clone)]
pub struct SpeedOutput {
    /// Distance of each point, in meters. Same length as
    /// [`SpeedResult::speed_per_depth`].
    pub distances_m: Arc<[f32]>,
    /// The result of this measurement.
    pub result: SpeedResult,
    /// The speed of largest magnitude since the session (re)started, in meters per second.
    ///
    /// It is a hold value: measurements without a peak (speed 0) do not reset it. A new
    /// session or a preset change resets it to 0.
    pub max_speed_mps: f64,
}

/// Returns the envelope and threshold of all distance processors, near to far.
///
/// Each entry is `[distance in m, envelope, threshold]`. Calibration outputs have no
/// envelope and give no entries.
#[must_use]
pub fn distance_profile(result: &DetectorResult) -> Vec<[f64; 3]> {
    result
        .processor_results
        .iter()
        .filter_map(|output| match output {
            ProcessorOutput::Distances(r) => Some(r),
            ProcessorOutput::Leakage { .. } | ProcessorOutput::RecordedThreshold { .. } => None,
        })
        .flat_map(|r| {
            r.distances_m
                .iter()
                .zip(&r.abs_sweep)
                .zip(&r.used_threshold)
                .map(|((&d, &a), &t)| [d, a, t])
        })
        .collect()
}

/// Runs the detector of a setup on its measurements.
pub struct DetectorRunner {
    /// The detector state.
    detector: Runner,
    /// Measurements since the start.
    frame_index: u64,
    /// Measures the frame rate.
    clock: FrameClock,
}

/// The state of one detector.
enum Runner {
    /// The started distance detector.
    Distance {
        /// The detector, started with the calibration context.
        detector: Box<distance::Detector>,
        /// The sensor of the detector.
        sensor_id: u8,
        /// Points per sweep of each group, in group order.
        sweep_lens: Vec<usize>,
    },
    /// The speed processor.
    Speed {
        /// The processor.
        processor: speed::Processor,
        /// Distance of each point, in meters.
        distances_m: Arc<[f32]>,
        /// Points per sweep.
        sweep_len: usize,
        /// The speed of largest magnitude so far, in meters per second.
        max_speed_mps: f64,
    },
}

impl DetectorRunner {
    /// Creates the detector of `detector` for frames of `setup`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if the session of the setup is not the session of the
    /// detector config, and the errors of the detector constructors. For the distance
    /// detector, [`Error::Distance`] also reports a context of another session. Returns
    /// [`Error::Unsupported`] for the speed detector on a group of more than one sensor.
    pub fn new(setup: &Setup, detector: &DetectorSetup) -> Result<Self, Error> {
        let detector = match detector {
            DetectorSetup::Distance { config, context } => distance_runner(setup, config, context)?,
            DetectorSetup::Speed { config } => speed_runner(setup, config)?,
        };

        Ok(Self {
            detector,
            frame_index: 0,
            clock: FrameClock::new(setup.ticks_per_second),
        })
    }

    /// Processes one measurement: one frame per group of the session.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if a frame is missing or does not match the setup, and
    /// the processing errors of the detector.
    pub fn process(&mut self, frames: &[(ResultInfo, Vec<Iq>)]) -> Result<DetectorView, Error> {
        let (info, first) = frames
            .first()
            .ok_or_else(|| Error::Format("measurement without frames".into()))?;
        let info = *info;
        self.clock.update(info.tick);

        let output = match &mut self.detector {
            Runner::Distance {
                detector,
                sensor_id,
                sweep_lens,
            } => DetectorOutput::Distance(
                detector.process(*sensor_id, &group_frames(frames, sweep_lens)?)?,
            ),
            Runner::Speed {
                processor,
                distances_m,
                sweep_len,
                max_speed_mps,
            } => {
                let result = processor.process(&frame(first, *sweep_len)?)?;
                if result.max_speed.abs() > max_speed_mps.abs() {
                    *max_speed_mps = result.max_speed;
                }

                DetectorOutput::Speed(SpeedOutput {
                    distances_m: Arc::clone(distances_m),
                    result,
                    max_speed_mps: *max_speed_mps,
                })
            }
        };

        let view = DetectorView {
            frame_index: self.frame_index,
            info,
            frame_rate_hz: self.clock.rate_hz(),
            output,
        };
        self.frame_index += 1;

        Ok(view)
    }
}

/// Creates the distance detector and starts it with the calibration context.
fn distance_runner(
    setup: &Setup,
    config: &distance::DetectorConfig,
    context: &DetectorContext,
) -> Result<Runner, Error> {
    let sensor_id = setup
        .session
        .first()
        .ok_or_else(|| Error::Format("session without sensors".into()))?
        .sensor_id;
    let mut detector = distance::Detector::new(config.clone(), &[sensor_id])?;

    if detector.session_config() != &setup.session {
        return Err(Error::Format(
            "session does not match the distance detector config".into(),
        ));
    }

    detector.start(context, f64::from(setup.metadata.base_step_length_m))?;
    let sweep_lens = setup
        .session
        .groups
        .iter()
        .map(|group| {
            group
                .first()
                .ok_or_else(|| Error::Format("session group without sensors".into()))
                .and_then(|e| sweep_len(&e.config))
        })
        .collect::<Result<_, _>>()?;

    Ok(Runner::Distance {
        detector: Box::new(detector),
        sensor_id,
        sweep_lens,
    })
}

/// Creates the speed processor and its distance axis.
///
/// The speed detector processes one sensor. A group with more than one sensor, as in a
/// dual source, is rejected so the plot does not silently show sensor 1 only.
fn speed_runner(setup: &Setup, config: &speed::DetectorConfig) -> Result<Runner, Error> {
    if setup.session.groups.iter().any(|group| group.len() > 1) {
        return Err(Error::Unsupported(
            "the speed detector on a group of more than one sensor",
        ));
    }

    if setup.session.groups.len() != 1 || setup.config() != &config.sensor_config()? {
        return Err(Error::Format(
            "session does not match the speed detector config".into(),
        ));
    }

    Ok(Runner::Speed {
        processor: speed::Processor::from_detector(config)?,
        distances_m: distances_m(setup.config(), &setup.metadata).into(),
        sweep_len: sweep_len(setup.config())?,
        max_speed_mps: 0.0,
    })
}

/// Returns the points per sweep of a sensor config.
fn sweep_len(config: &SensorConfig) -> Result<usize, Error> {
    usize::try_from(config.sweep_points())
        .map_err(|_| Error::Format("sweep length does not fit".into()))
}

/// Returns a frame view of `data` with sweeps of `sweep_len` points.
fn frame(data: &[Iq], sweep_len: usize) -> Result<Frame<'_>, Error> {
    Frame::new(data, sweep_len)
        .ok_or_else(|| Error::Format("frame does not match the setup".into()))
}

/// Returns the group frames of a measurement for the distance detector.
fn group_frames<'a>(
    frames: &'a [(ResultInfo, Vec<Iq>)],
    sweep_lens: &[usize],
) -> Result<Vec<GroupFrame<'a>>, Error> {
    if frames.len() != sweep_lens.len() {
        return Err(Error::Format(
            "measurement has another number of groups than the session".into(),
        ));
    }

    frames
        .iter()
        .zip(sweep_lens)
        .map(|((info, data), &len)| {
            Ok(GroupFrame {
                frame: frame(data, len)?,
                info: *info,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use a121::exploration::XM125_SENSOR_ID;
    use a121_dsp::algo::PERCEIVED_WAVELENGTH_M;

    use super::*;
    use crate::Frames;
    use crate::presets::Preset;

    /// Distance between two base points in the synthetic frames, in meters.
    const BASE_STEP_M: f64 = 2.5e-3;

    /// Returns deterministic noise in `-amplitude..=amplitude` for sample `index`.
    fn noise(index: usize, amplitude: i16) -> i16 {
        let hash = index.wrapping_mul(2_654_435_761) % 65_521;
        let span = usize::try_from(2 * amplitude + 1).expect("amplitude is positive");
        i16::try_from(hash % span).expect("span fits in i16") - amplitude
    }

    /// Returns one IQ point from a complex value, rounded toward zero.
    #[expect(
        clippy::cast_possible_truncation,
        reason = "test signals stay far inside the i16 range"
    )]
    fn iq(re: f64, im: f64) -> Iq {
        Iq::new(re as i16, im as i16)
    }

    /// Builds one frame of `config` with noise and, if set, a reflector at `target_m`.
    fn reflector_frame(config: &SensorConfig, target_m: Option<f64>) -> Vec<Iq> {
        let mut data = Vec::new();

        for _ in 0..config.sweeps_per_frame {
            for subsweep in &config.subsweeps {
                for i in 0..subsweep.num_points {
                    let point =
                        subsweep.start_point + i32::from(i) * i32::from(subsweep.step_length);
                    let distance = f64::from(point) * BASE_STEP_M;
                    let echo =
                        target_m.map_or(0.0, |t| 3000.0 * (-((distance - t) / 0.08).powi(2)).exp());
                    let index = data.len();
                    data.push(iq(
                        echo + f64::from(noise(index, 20)),
                        f64::from(noise(index + 7_919, 20)),
                    ));
                }
            }
        }

        data
    }

    /// Returns the frames of one measurement of `session`, all with tick `tick`.
    fn measurement(session: &a121::SessionConfig, target_m: Option<f64>, tick: u32) -> Frames {
        session
            .groups
            .iter()
            .map(|group| {
                let config = &group.first().expect("groups are not empty").config;
                let info = ResultInfo {
                    tick,
                    ..ResultInfo::default()
                };
                (info, reflector_frame(config, target_m))
            })
            .collect()
    }

    /// Returns the distance detector config of the preset.
    fn distance_config() -> distance::DetectorConfig {
        match Preset::DistanceDetector.mode() {
            Mode::Distance(config) => config,
            other => panic!("not a distance detector: {other:?}"),
        }
    }

    /// Returns the speed detector config of the preset.
    fn speed_config() -> speed::DetectorConfig {
        match Preset::Speed.mode() {
            Mode::Speed(config) => config,
            other => panic!("not a speed detector: {other:?}"),
        }
    }

    /// Returns the points per sweep of each group of a session.
    fn sweep_lens(session: &a121::SessionConfig) -> Vec<usize> {
        session
            .groups
            .iter()
            .map(|g| sweep_len(&g[0].config).unwrap())
            .collect()
    }

    /// Runs the offset and noise calibration on synthetic frames, as the live source does,
    /// and returns the setup of the detector session.
    fn calibrated_setup(config: &distance::DetectorConfig) -> Setup {
        let detector = distance::Detector::new(config.clone(), &[XM125_SENSOR_ID]).unwrap();
        assert!(!detector.needs_close_range_calibration());
        assert!(!detector.needs_recorded_threshold_calibration());
        let mut context = DetectorContext::default();

        // A loopback peak at point 0 of the offset subsweep (index 30) means no offset.
        let offset: Vec<Iq> = (0..50_i32)
            .map(|i| iq(4000.0 * (-(f64::from(i - 30) / 4.0).powi(2)).exp(), 0.0))
            .collect();
        detector
            .calibrate_offset(
                &mut context,
                XM125_SENSOR_ID,
                &Frame::new(&offset, 50).unwrap(),
            )
            .unwrap();

        let noise_session = detector.noise_session_config();
        let noise = measurement(&noise_session, None, 0);
        let frames = group_frames(&noise, &sweep_lens(&noise_session)).unwrap();
        detector
            .calibrate_noise(&mut context, XM125_SENSOR_ID, &frames)
            .unwrap();

        let session = detector.session_config().clone();
        let first = session.first().unwrap().config.clone();

        Setup {
            session,
            detector: Some(DetectorSetup::Distance {
                config: config.clone(),
                context: Box::new(context),
            }),
            ..Setup::offline(first, 1000)
        }
    }

    #[test]
    fn distance_detector_finds_reflector() {
        let setup = calibrated_setup(&distance_config());
        let mut runner = DetectorRunner::new(&setup, setup.detector.as_ref().unwrap()).unwrap();

        let mut view = None;
        for tick in 0..3 {
            let frames = measurement(&setup.session, Some(1.5), tick * 100);
            view = Some(runner.process(&frames).unwrap());
        }
        let view = view.unwrap();

        let DetectorOutput::Distance(result) = &view.output else {
            panic!("not a distance result");
        };
        let nearest = result.distances.first().expect("one distance");
        assert!((nearest - 1.5).abs() < 0.05, "{:?}", result.distances);
        assert_eq!(result.distances.len(), result.strengths.len());
        assert_ne!(distance_profile(result), Vec::<[f64; 3]>::new());
        assert_eq!(view.frame_index, 2);
        assert!((view.frame_rate_hz - 10.0).abs() < 0.01);
    }

    /// A replay restores the detector from the JSON recording header.
    #[test]
    fn distance_setup_survives_the_recording_header() {
        let setup = calibrated_setup(&distance_config());
        let json = serde_json::to_string(&setup).unwrap();
        let restored: Setup = serde_json::from_str(&json).unwrap();
        let mut runner =
            DetectorRunner::new(&restored, restored.detector.as_ref().unwrap()).unwrap();

        let view = runner
            .process(&measurement(&restored.session, Some(1.5), 0))
            .unwrap();

        let DetectorOutput::Distance(result) = &view.output else {
            panic!("not a distance result");
        };
        assert!((result.distances[0] - 1.5).abs() < 0.05, "{result:?}");
    }

    #[test]
    fn distance_detector_rejects_other_session_and_missing_groups() {
        let setup = calibrated_setup(&distance_config());
        let detector = setup.detector.clone().unwrap();

        let mut other = setup.clone();
        other.session.update_rate = Some(1.0);
        assert!(matches!(
            DetectorRunner::new(&other, &detector),
            Err(Error::Format(_))
        ));

        let mut runner = DetectorRunner::new(&setup, &detector).unwrap();
        let mut frames = measurement(&setup.session, Some(1.5), 0);
        frames.push(frames[0].clone());
        assert!(matches!(runner.process(&frames), Err(Error::Format(_))));
    }

    /// Builds one frame of `config` with a target at point `point` that moves at
    /// `speed_mps`. Positive speeds move away.
    #[expect(
        clippy::cast_precision_loss,
        reason = "sweep indexes stay far below 2^52"
    )]
    fn moving_frame(config: &SensorConfig, point: usize, speed_mps: f64) -> Vec<Iq> {
        let points = usize::from(config.subsweeps[0].num_points);
        let sweep_rate = f64::from(config.sweep_rate.unwrap());
        let cycles_per_sweep = speed_mps / PERCEIVED_WAVELENGTH_M / sweep_rate;
        let mut data = Vec::new();

        for sweep in 0..usize::from(config.sweeps_per_frame) {
            for p in 0..points {
                let index = sweep * points + p;
                let mut re = f64::from(noise(index, 10));
                let mut im = f64::from(noise(index + 31, 10));
                if p == point {
                    let phase = TAU * cycles_per_sweep * sweep as f64;
                    re += 1000.0 * phase.cos();
                    im += 1000.0 * phase.sin();
                }
                data.push(iq(re, im));
            }
        }

        data
    }

    #[test]
    fn speed_detector_finds_speed_and_holds_max() {
        let config = speed_config();
        let sensor = config.sensor_config().unwrap();
        let setup = Setup {
            detector: Some(DetectorSetup::Speed { config }),
            ..Setup::offline(sensor.clone(), 1000)
        };
        let mut runner = DetectorRunner::new(&setup, setup.detector.as_ref().unwrap()).unwrap();

        let fast = vec![(ResultInfo::default(), moving_frame(&sensor, 3, 1.0))];
        let slow = vec![(ResultInfo::default(), moving_frame(&sensor, 3, -0.5))];
        let first = runner.process(&fast).unwrap();
        let second = runner.process(&slow).unwrap();

        let DetectorOutput::Speed(first) = first.output else {
            panic!("not a speed result");
        };
        assert!((first.result.max_speed - 1.0).abs() < 0.05, "{first:?}");
        assert_eq!(first.distances_m.len(), first.result.speed_per_depth.len());
        assert!((first.result.speed_per_depth[3] - 1.0).abs() < 0.05);
        assert!(first.result.speed_per_depth[0].abs() < f64::EPSILON);

        let DetectorOutput::Speed(second) = second.output else {
            panic!("not a speed result");
        };
        assert!((second.result.max_speed + 0.5).abs() < 0.05, "{second:?}");
        assert!((second.max_speed_mps - first.result.max_speed).abs() < f64::EPSILON);
    }

    #[test]
    fn speed_detector_rejects_multi_sensor_groups() {
        let config = speed_config();
        let sensor = config.sensor_config().unwrap();
        let mut setup = Setup::offline(sensor.clone(), 1000);
        setup.session.groups[0]
            .push(a121::SensorEntry {
                sensor_id: 2,
                config: sensor,
            })
            .unwrap();

        assert!(matches!(
            DetectorRunner::new(&setup, &DetectorSetup::Speed { config }),
            Err(Error::Unsupported(_))
        ));
    }

    #[test]
    fn speed_detector_rejects_other_sensor_config() {
        let config = speed_config();
        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);

        assert!(matches!(
            DetectorRunner::new(&setup, &DetectorSetup::Speed { config }),
            Err(Error::Format(_))
        ));
    }
}
