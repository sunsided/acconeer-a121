//! Processing of frames into what the views show.

use std::collections::VecDeque;
use std::sync::Arc;

use a121::{Frame, Iq, ResultInfo};
use a121_dsp::Grid;
use a121_dsp::axes::{VelocityAxis, distances_m, velocity_axis};
use a121_dsp::cfar::{CfarConfig, ca_cfar_2d};
use a121_dsp::integrate::NoncoherentIntegrator;
use a121_dsp::presence::{Presence, PresenceConfig, PresenceResult};
use a121_dsp::sparse_iq::{AmplitudeMethod, SparseIq};

use crate::tracking::{Track, Tracker, TrackerConfig};
use crate::{Error, Setup};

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
    /// Number of range profiles in the waterfall.
    pub waterfall_rows: usize,
    /// Presence detector parameters.
    pub presence: PresenceConfig,
    /// Tracker parameters.
    pub tracker: TrackerConfig,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        Self {
            amplitude: AmplitudeMethod::Coherent,
            integration_frames: 3.0,
            cfar: CfarConfig::default(),
            min_speed_mps: 0.05,
            waterfall_rows: 200,
            presence: PresenceConfig::default(),
            tracker: TrackerConfig::default(),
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
    /// Power above the local noise, in dB.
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
    /// Kalman-filtered target tracks, confirmed ones first.
    pub tracks: Vec<Track>,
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
    /// Tick of the previous frame.
    previous_tick: Option<u32>,
    /// Tracks the CFAR targets over frames.
    tracker: Tracker,
    /// Ticks per second of the setup.
    ticks_per_second: u32,
    /// Smoothed frame rate.
    frame_rate_hz: f32,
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
            previous_tick: None,
            tracker,
            ticks_per_second: setup.ticks_per_second.max(1),
            frame_rate_hz: 0.0,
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

        let dt_s = self.update_frame_rate(info.tick);
        let processed = self
            .sparse_iq
            .process(&frame, 0..self.sweep_len)
            .map_err(|e| Error::Format(e.to_string()))?;
        let range_doppler = self.integrator.update(&processed.distance_velocity_map);
        let targets = self.targets(&range_doppler);
        let tracks = self.tracker.update(dt_s, &targets);
        let presence = self.presence.as_mut().and_then(|p| p.process(&frame).ok());
        self.push_waterfall(processed.amplitudes.clone());

        let view = View {
            frame_index: self.frame_index,
            info,
            frame_rate_hz: self.frame_rate_hz,
            distances_m: Arc::clone(&self.distances_m),
            velocities: Arc::clone(&self.velocities),
            amplitudes: processed.amplitudes,
            range_doppler,
            waterfall: self.waterfall_grid(),
            targets,
            presence,
            tracks,
        };
        self.frame_index += 1;

        Ok(view)
    }

    /// Updates the smoothed frame rate from the tick difference to the previous frame.
    /// Returns the time since the previous frame in seconds, or 0 for the first frame.
    fn update_frame_rate(&mut self, tick: u32) -> f32 {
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
                self.frame_rate_hz = if self.frame_rate_hz > 0.0 {
                    0.9 * self.frame_rate_hz + 0.1 * rate
                } else {
                    rate
                };
            }
        }

        self.previous_tick = Some(tick);

        dt_s
    }

    /// Runs CFAR and converts the detections to physical units.
    fn targets(&self, map: &Grid) -> Vec<Target> {
        ca_cfar_2d(map, &self.config.cfar)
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
        let setup = Setup::offline(Preset::RangeDoppler.config(), 1000);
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
}
