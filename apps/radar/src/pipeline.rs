//! Processing of frames into what the views show.
//!
//! A [`Pipeline`] processes the frames of one sensor. A [`DualPipeline`] runs one pipeline
//! per sensor of a two-sensor session and adds the bilateration of their targets.

use std::collections::VecDeque;
use std::sync::Arc;

use a121::{Frame, Iq, ResultInfo};
use a121_dsp::Grid;
use a121_dsp::axes::{VelocityAxis, distances_m, velocity_axis};
use a121_dsp::bilateration::ProcessorConfig;
use a121_dsp::cfar::{CfarConfig, os_cfar_2d};
use a121_dsp::integrate::NoncoherentIntegrator;
use a121_dsp::presence::{Presence, PresenceConfig, PresenceResult};
use a121_dsp::sparse_iq::{AmplitudeMethod, SparseIq};

use crate::cluster::{ClusterConfig, cluster_targets};
use crate::tracking::{Track, Tracker, TrackerConfig};
use crate::{Error, Setup};

mod dual;

pub use dual::{Bilateration, DualPipeline};

/// Parameters of the [`Pipeline`].
#[derive(Debug, Clone, PartialEq)]
pub struct PipelineConfig {
    /// Amplitude method of the range profile.
    pub amplitude: AmplitudeMethod,
    /// Time constant of the non-coherent integration of the range-Doppler map, in frames.
    /// 0 disables it.
    pub integration_frames: f32,
    /// CFAR parameters.
    pub cfar: CfarConfig,
    /// Drop detections slower than this, in meters per second. Removes static clutter.
    pub min_speed_mps: f32,
    /// Grouping of the targets of one object before the tracker.
    pub cluster: ClusterConfig,
    /// Number of range profiles in the waterfall.
    pub waterfall_rows: usize,
    /// Presence detector parameters.
    pub presence: PresenceConfig,
    /// Tracker parameters.
    pub tracker: TrackerConfig,
    /// Bilateration parameters of a two-sensor session, see [`DualPipeline`].
    pub bilateration: ProcessorConfig,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        Self {
            amplitude: AmplitudeMethod::Coherent,
            integration_frames: 3.0,
            cfar: CfarConfig::default(),
            min_speed_mps: 0.05,
            cluster: ClusterConfig::default(),
            waterfall_rows: 200,
            presence: PresenceConfig {
                // The default of the exptool presence detector. Without it, the inter score
                // reports presence for about 8 s after a person leaves the scene.
                inter_frame_presence_timeout_s: Some(3),
                ..PresenceConfig::default()
            },
            tracker: TrackerConfig::default(),
            bilateration: ProcessorConfig::default(),
        }
    }
}

/// A CFAR detection in physical units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    /// Distance from the sensor, in meters.
    pub distance_m: f32,
    /// Radial velocity, in meters per second. Positive values move away.
    pub velocity_mps: f32,
    /// Power above the median power of the range-Doppler map, in dB.
    pub snr_db: f32,
    /// Row of the range-Doppler map.
    pub row: usize,
    /// Column of the range-Doppler map.
    pub col: usize,
}

/// Everything the views show for one frame.
#[derive(Debug, Clone)]
pub struct View {
    /// Number of frames since the session (re)started.
    pub frame_index: u64,
    /// Status of the frame.
    pub info: ResultInfo,
    /// Measured frame rate, in hertz. 0 until the second frame.
    pub frame_rate_hz: f32,
    /// Distance of each point (map column), in meters.
    pub distances_m: Arc<[f32]>,
    /// Velocity of each map row.
    pub velocities: Arc<VelocityAxis>,
    /// Range profile: amplitude per point.
    pub amplitudes: Vec<f32>,
    /// Range-Doppler map after non-coherent integration. Rows: velocity, columns: distance.
    pub range_doppler: Grid,
    /// Range profiles over time. Row 0 is the newest frame.
    pub waterfall: Grid,
    /// CFAR detections, strongest first.
    pub targets: Vec<Target>,
    /// Presence detector output. `None` without a configured frame rate.
    pub presence: Option<PresenceResult>,
    /// Kalman-filtered tracks of the target clusters, confirmed ones first.
    pub tracks: Vec<Track>,
    /// Objects in the plane of a two-sensor session. `None` for one sensor.
    pub bilateration: Option<Bilateration>,
}

/// Turns frames into [`View`]s. Holds the filter state between frames.
pub struct Pipeline {
    /// Parameters.
    config: PipelineConfig,
    /// Sweeps per frame of the setup.
    sweeps_per_frame: usize,
    /// Points per sweep of the setup.
    sweep_len: usize,
    /// Distance of each point.
    distances_m: Arc<[f32]>,
    /// Velocity of each map row.
    velocities: Arc<VelocityAxis>,
    /// Sparse IQ processor.
    sparse_iq: SparseIq,
    /// Map integrator.
    integrator: NoncoherentIntegrator,
    /// Presence detector, if the setup has a frame rate.
    presence: Option<Presence>,
    /// Range profiles, newest first. At most `config.waterfall_rows` entries.
    waterfall: VecDeque<Vec<f32>>,
    /// Frames since the start.
    frame_index: u64,
    /// Tracks the clustered CFAR targets over frames.
    tracker: Tracker,
    /// Measures the frame rate.
    clock: FrameClock,
}

impl Pipeline {
    /// Creates a pipeline for frames of `setup`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if the setup has no sweeps or an invalid sweep length.
    pub fn new(setup: &Setup, config: PipelineConfig) -> Result<Self, Error> {
        let sweeps_per_frame = usize::from(setup.config().sweeps_per_frame);
        let sweep_len = usize::try_from(setup.metadata.sweep_data_length)
            .map_err(|_| Error::Format("sweep length does not fit".into()))?;
        let distances: Arc<[f32]> = distances_m(setup.config(), &setup.metadata).into();
        if distances.len() != sweep_len {
            return Err(Error::Format(
                "config and metadata disagree on the sweep length".into(),
            ));
        }

        let sparse_iq = SparseIq::new(sweeps_per_frame, config.amplitude)
            .ok_or_else(|| Error::Format("zero sweeps per frame".into()))?;
        let presence = setup
            .config()
            .frame_rate
            .filter(|_| sweeps_per_frame > 3)
            .and_then(|rate| Presence::new(config.presence, rate, distances.to_vec()).ok());

        let tracker = Tracker::new(config.tracker.clone());

        Ok(Self {
            integrator: NoncoherentIntegrator::new(config.integration_frames),
            sweeps_per_frame,
            sweep_len,
            velocities: Arc::new(velocity_axis(setup.config(), &setup.metadata)),
            distances_m: distances,
            sparse_iq,
            presence,
            waterfall: VecDeque::with_capacity(config.waterfall_rows),
            config,
            frame_index: 0,
            tracker,
            clock: FrameClock::new(setup.ticks_per_second),
        })
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if the frame does not match the setup.
    pub fn process(&mut self, info: ResultInfo, data: &[Iq]) -> Result<View, Error> {
        let frame = Frame::new(data, self.sweep_len)
            .filter(|f| f.num_sweeps() == self.sweeps_per_frame)
            .ok_or_else(|| Error::Format("frame does not match the setup".into()))?;

        let dt_s = self.clock.update(info.tick);
        let processed = self
            .sparse_iq
            .process(&frame, 0..self.sweep_len)
            .map_err(|e| Error::Format(e.to_string()))?;
        let range_doppler = self.integrator.update(&processed.distance_velocity_map);
        let targets = self.targets(&range_doppler);
        let clusters = cluster_targets(&targets, &self.config.cluster);
        let tracks = self.tracker.update(dt_s, &clusters);
        let presence = self.presence.as_mut().and_then(|p| p.process(&frame).ok());
        self.push_waterfall(processed.amplitudes.clone());

        let view = View {
            frame_index: self.frame_index,
            info,
            frame_rate_hz: self.clock.rate_hz(),
            distances_m: Arc::clone(&self.distances_m),
            velocities: Arc::clone(&self.velocities),
            amplitudes: processed.amplitudes,
            range_doppler,
            waterfall: self.waterfall_grid(),
            targets,
            presence,
            tracks,
            bilateration: None,
        };
        self.frame_index += 1;

        Ok(view)
    }

    /// Runs CFAR and converts the detections to physical units.
    fn targets(&self, map: &Grid) -> Vec<Target> {
        os_cfar_2d(map, &self.config.cfar)
            .into_iter()
            .filter_map(|d| {
                Some(Target {
                    distance_m: *self.distances_m.get(d.col)?,
                    velocity_mps: *self.velocities.velocities_mps.get(d.row)?,
                    snr_db: d.snr_db,
                    row: d.row,
                    col: d.col,
                })
            })
            .filter(|t| t.velocity_mps.abs() >= self.config.min_speed_mps)
            .collect()
    }

    /// Adds a range profile to the waterfall and drops the oldest beyond the limit.
    fn push_waterfall(&mut self, amplitudes: Vec<f32>) {
        self.waterfall.push_front(amplitudes);
        self.waterfall.truncate(self.config.waterfall_rows);
    }

    /// Returns the waterfall as a grid, newest row first.
    fn waterfall_grid(&self) -> Grid {
        let mut grid = Grid::zeros(self.waterfall.len(), self.sweep_len);
        for (row, profile) in self.waterfall.iter().enumerate() {
            for (col, &value) in profile.iter().enumerate() {
                grid.set(row, col, value);
            }
        }

        grid
    }
}

/// Measures the frame rate from the ticks of the frames.
#[derive(Debug, Clone)]
pub(crate) struct FrameClock {
    /// Ticks per second of the setup. Never zero.
    ticks_per_second: u32,
    /// Tick of the previous frame. `None` before the first frame.
    previous_tick: Option<u32>,
    /// Smoothed frame rate, in hertz. 0 until the second frame.
    rate_hz: f32,
}

impl FrameClock {
    /// Creates a clock for `ticks_per_second` ticks per second. 0 counts as 1.
    pub(crate) fn new(ticks_per_second: u32) -> Self {
        Self {
            ticks_per_second: ticks_per_second.max(1),
            previous_tick: None,
            rate_hz: 0.0,
        }
    }

    /// Returns the smoothed frame rate, in hertz. 0 until the second frame.
    pub(crate) fn rate_hz(&self) -> f32 {
        self.rate_hz
    }

    /// Updates the smoothed frame rate from the tick difference to the previous frame.
    /// Returns the time since the previous frame in seconds, or 0 for the first frame.
    pub(crate) fn update(&mut self, tick: u32) -> f32 {
        let mut dt_s = 0.0;

        if let Some(previous) = self.previous_tick {
            let ticks = tick.wrapping_sub(previous);
            if ticks > 0 {
                #[expect(
                    clippy::cast_precision_loss,
                    reason = "ticks per second and tick deltas are small; f32 rounding only affects the display"
                )]
                let rate = self.ticks_per_second as f32 / ticks as f32;
                dt_s = 1.0 / rate;
                self.rate_hz = if self.rate_hz > 0.0 {
                    0.9 * self.rate_hz + 0.1 * rate
                } else {
                    rate
                };
            }
        }

        self.previous_tick = Some(tick);

        dt_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::presets::Preset;

    /// Builds one frame with a target at point `col` that moves `cycles` phase turns
    /// per frame.
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "test signal values stay far inside the i16 range"
    )]
    fn moving_target_frame(setup: &Setup, col: usize, cycles_per_sweep: f32) -> Vec<Iq> {
        let sweeps = usize::from(setup.config().sweeps_per_frame);
        let points = usize::try_from(setup.metadata.sweep_data_length).unwrap();
        let mut data = vec![Iq::new(0, 0); sweeps * points];

        for s in 0..sweeps {
            let phase = std::f32::consts::TAU * cycles_per_sweep * s as f32;
            data[s * points + col] =
                Iq::new((1000.0 * phase.cos()) as i16, (1000.0 * phase.sin()) as i16);
            for p in 0..points {
                // Small deterministic noise floor, so CFAR has a non-zero noise estimate.
                let n = i16::try_from((s * 31 + p * 17) % 7).unwrap() - 3;
                data[s * points + p].re += n;
            }
        }

        data
    }

    #[test]
    fn finds_moving_target() {
        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let mut pipeline = Pipeline::new(&setup, PipelineConfig::default()).unwrap();
        // 0.25 cycles per sweep at 1 kHz sweep rate: 250 Hz Doppler = 0.625 m/s.
        let data = moving_target_frame(&setup, 40, 0.25);

        let mut view = None;
        for tick in 0..5 {
            view = Some(
                pipeline
                    .process(
                        ResultInfo {
                            tick: tick * 100,
                            ..ResultInfo::default()
                        },
                        &data,
                    )
                    .unwrap(),
            );
        }
        let view = view.unwrap();

        let target = view.targets.first().expect("one target");
        assert_eq!(target.col, 40);
        assert!((target.velocity_mps - 0.625).abs() < 0.01, "{target:?}");
        assert!((view.frame_rate_hz - 10.0).abs() < 0.01);
        assert_eq!(view.waterfall.rows(), 5);
    }

    /// Returns deterministic white noise in `-amplitude..amplitude` for sample `index`.
    /// Uses the `SplitMix64` hash.
    pub(super) fn noise(index: usize, amplitude: i16) -> i16 {
        let mut z = u64::try_from(index)
            .expect("test indexes fit in u64")
            .wrapping_add(0x9e37_79b9_7f4a_7c15);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        i16::try_from(z >> 49).expect("15 bits fit in i16") % (2 * amplitude) - amplitude
    }

    /// Builds one frame with noise, a static reflector at points 0 to 4 and, if
    /// `person` is set, a person at points 30 to 50.
    ///
    /// The person is an extended target: each point has three velocity components
    /// (body parts) between 0.375 and 0.625 m/s. It covers the training cells of a
    /// small local CFAR window. A slow sway changes the mean sweep from frame to frame,
    /// which the inter-frame presence score sees.
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "test signal values stay far inside the i16 range"
    )]
    fn scene_frame(setup: &Setup, frame: usize, person: bool) -> Vec<Iq> {
        let sweeps = usize::from(setup.config().sweeps_per_frame);
        let points = usize::try_from(setup.metadata.sweep_data_length).unwrap();
        let mut data = Vec::with_capacity(sweeps * points);

        for s in 0..sweeps {
            for p in 0..points {
                let index = (frame * sweeps + s) * points + p;
                let mut re = f32::from(noise(index, 60));
                let mut im = f32::from(noise(index + 7_919, 60));
                if p < 5 {
                    re += 1500.0;
                }
                if person && (30..=50).contains(&p) {
                    re += 300.0 + 150.0 * (0.9 * frame as f32).sin();
                    for (k, cycles) in [0.15_f32, 0.2, 0.25].into_iter().enumerate() {
                        let phase =
                            std::f32::consts::TAU * (cycles * s as f32 + 0.37 * (p + k) as f32);
                        re += 300.0 * phase.cos();
                        im += 300.0 * phase.sin();
                    }
                }
                data.push(Iq::new(re as i16, im as i16));
            }
        }

        data
    }

    /// Runs the pipeline over `frames` frames of [`scene_frame`] and returns the last view.
    /// The person is in the scene for the frames where `person` returns `true`.
    fn run_scene(frames: u32, person: impl Fn(u32) -> bool) -> View {
        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let mut pipeline = Pipeline::new(&setup, PipelineConfig::default()).unwrap();
        let mut view = None;

        for frame in 0..frames {
            let data = scene_frame(&setup, usize::try_from(frame).unwrap(), person(frame));
            let info = ResultInfo {
                tick: frame * 100,
                ..ResultInfo::default()
            };
            view = Some(pipeline.process(info, &data).unwrap());
        }

        view.expect("frames is not zero")
    }

    #[test]
    fn finds_extended_moving_target() {
        let view = run_scene(10, |_| true);

        assert_ne!(view.targets, Vec::new());
        for target in &view.targets {
            assert!((30..=50).contains(&target.col), "{target:?}");
            assert!(target.velocity_mps > 0.3, "{target:?}");
        }
        assert!(view.tracks.iter().any(|t| t.confirmed));
    }

    /// The synthetic person has Doppler but a fixed distance, which the constant-velocity
    /// tracker cannot follow for long. So the test checks the confirmed tracks only.
    #[test]
    fn extended_target_gives_one_cluster_and_one_track() {
        let view = run_scene(10, |_| true);
        let clusters = cluster_targets(&view.targets, &ClusterConfig::default());

        assert!(view.targets.len() > 1, "{:?}", view.targets);
        assert_eq!(clusters.len(), 1, "{clusters:?}");
        assert_eq!(
            view.tracks.iter().filter(|t| t.confirmed).count(),
            1,
            "{:?}",
            view.tracks
        );
    }

    #[test]
    fn static_scene_has_no_targets() {
        let view = run_scene(10, |_| false);

        assert_eq!(view.targets, Vec::new());
        assert_eq!(view.tracks, Vec::new());
    }

    #[test]
    fn presence_ends_after_person_leaves() {
        // 3 s with the person, then 6 s without.
        let present = run_scene(30, |_| true).presence;
        let left = run_scene(90, |frame| frame < 30).presence;

        assert!(present.is_some_and(|p| p.presence_detected));
        let left = left.expect("the setup has a frame rate");
        assert!(!left.presence_detected, "{left:?}");
    }
}
