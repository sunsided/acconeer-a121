//! Phase tracking: relative motion of the strongest reflector from its phase over the
//! sweeps.
//!
//! Port of `acconeer.exptool.a121.algo.phase_tracking` (Clear BSD, Copyright Acconeer AB).
//!
//! The processor low-pass filters the mean amplitude per point. If the peak is above the
//! threshold, it unwraps the phase of the peak point over the sweeps (and the last sweep
//! of the previous frame) and adds the phase steps to a distance history in millimeters.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Amp[mean amplitude per point]
//!     Amp --> Lp[low-pass over frames]
//!     Lp --> Peak{peak above threshold?}
//!     Peak -- yes --> Phase[unwrap phase of peak point]
//!     Phase --> History[distance history, mm]
//!     Peak -- no --> Reset[reset history]
//! ```

use core::f64::consts::TAU;
use core::fmt;

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::{PERCEIVED_WAVELENGTH_M, count_to_f64, trunc_to_i64, unwrap};
use crate::prelude::*;

/// Millimeters per meter.
const M_TO_MM: f64 = 1000.0;

/// Length of the distance history, in seconds.
const TIME_HORIZON_S: f64 = 10.0;

/// Coefficient of the amplitude low-pass filter.
const LP_COEFF: f64 = 0.75;

/// Number of mean IQ values of the peak point in the history.
const NUM_POINTS_IN_IQ_HISTORY: usize = 50;

/// Largest peak move, in meters, that keeps the distance history.
const MAX_PEAK_MOVE_M: f64 = 0.1;

/// A sensor config that the phase tracking processor cannot use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhaseTrackingError {
    /// The sweep rate is not set, or less than 0.1 Hz.
    SweepRate,
    /// Double buffering is off.
    DoubleBuffering,
    /// Continuous sweep mode is off.
    ContinuousSweepMode,
    /// The frame has no sweeps or another number of points than the config.
    FrameLayout,
}

impl fmt::Display for PhaseTrackingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::SweepRate => "sweep rate must be set to 0.1 Hz or more",
            Self::DoubleBuffering => "double buffering must be enabled",
            Self::ContinuousSweepMode => "continuous sweep mode must be enabled",
            Self::FrameLayout => "frame has no sweeps or another number of points",
        })
    }
}

impl core::error::Error for PhaseTrackingError {}

/// Configuration of the phase tracking processor.
///
/// The default is the default of the Acconeer processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Low-pass amplitude above which the processor tracks the peak.
    pub threshold: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self { threshold: 25.0 }
    }
}

/// Returns the sensor config of the Acconeer phase tracking application.
///
/// Profile 3, points 120 to 396 with step 4, 5 sweeps per frame at 500 Hz, continuous
/// sweep mode with double buffering.
#[must_use]
pub fn sensor_config() -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: 5,
        sweep_rate: Some(500.0),
        continuous_sweep_mode: true,
        double_buffering: true,
        inter_frame_idle_state: IdleState::Ready,
        inter_sweep_idle_state: IdleState::Ready,
        ..SensorConfig::default()
    };
    config.subsweeps[0] = SubsweepConfig {
        profile: Profile::Profile3,
        start_point: 120,
        num_points: 70,
        step_length: 4,
        receiver_gain: 10,
        hwaas: 4,
        phase_enhancement: true,
        ..SubsweepConfig::default()
    };

    config
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
pub struct PhaseTrackingResult {
    /// Low-pass filtered mean amplitude per point.
    pub lp_abs_sweep: Vec<f64>,
    /// Phase of the mean sweep per point, in radians.
    pub angle_sweep: Vec<f64>,
    /// The detection threshold of the config.
    pub threshold: f64,
    /// Time of each history value relative to now, in seconds. Ascending, ends at 0.
    pub rel_time_stamps: Vec<f64>,
    /// Relative distance of the peak, in millimeters. At most 10 s of sweeps.
    /// Empty without a peak.
    pub distance_history: Vec<f64>,
    /// Distance of the peak, in meters. `None` without a peak.
    pub peak_loc_m: Option<f64>,
    /// Mean IQ value of the peak point per frame, newest first. The real part is NaN
    /// where unknown.
    pub iq_history: Vec<Complex64>,
}

/// The phase tracking processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// First point, in base points.
    start_point: i32,
    /// Step length, in base points.
    step_length: u16,
    /// Number of points per sweep.
    num_points: usize,
    /// Distance between base points, in meters.
    base_step_length_m: f64,
    /// Detection threshold.
    threshold: f64,
    /// Largest length of the distance history: 10 s of sweeps. Never 0.
    max_history: usize,
    /// Low-pass mean amplitude per point. Empty before the first frame.
    lp_abs_sweep: Vec<f64>,
    /// Peak distance of the previous frame, in meters.
    prev_peak_loc_m: Option<f64>,
    /// Distance history in millimeters. At most `max_history` values.
    distance_history: Vec<f64>,
    /// Mean IQ value of the peak point per frame, newest first.
    iq_history: Vec<Complex64>,
    /// Last sweep value of the peak point of the previous frame.
    last_sweep_prev_frame: Option<Complex64>,
}

impl Processor {
    /// Creates a processor for a sensor config with one subsweep.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns [`PhaseTrackingError::SweepRate`], [`PhaseTrackingError::DoubleBuffering`]
    /// or [`PhaseTrackingError::ContinuousSweepMode`] for the config rules of the Python
    /// tool.
    pub fn new(
        sensor_config: &SensorConfig,
        base_step_length_m: f64,
        config: ProcessorConfig,
    ) -> Result<Self, PhaseTrackingError> {
        let sweep_rate = sensor_config
            .sweep_rate
            .ok_or(PhaseTrackingError::SweepRate)?;
        let max_history = trunc_to_i64(f64::from(sweep_rate) * TIME_HORIZON_S);
        let max_history = usize::try_from(max_history)
            .ok()
            .filter(|&n| n > 0)
            .ok_or(PhaseTrackingError::SweepRate)?;

        if !sensor_config.double_buffering {
            return Err(PhaseTrackingError::DoubleBuffering);
        }

        if !sensor_config.continuous_sweep_mode {
            return Err(PhaseTrackingError::ContinuousSweepMode);
        }

        let subsweep = &sensor_config.subsweeps[0];

        Ok(Self {
            start_point: subsweep.start_point,
            step_length: subsweep.step_length,
            num_points: usize::from(subsweep.num_points),
            base_step_length_m,
            threshold: config.threshold,
            max_history,
            lp_abs_sweep: Vec::new(),
            prev_peak_loc_m: None,
            distance_history: Vec::new(),
            iq_history: nan_history(),
            last_sweep_prev_frame: None,
        })
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`PhaseTrackingError::FrameLayout`] if the frame has no sweeps or another
    /// number of points than the config.
    pub fn process(
        &mut self,
        frame: &Frame<'_>,
    ) -> Result<PhaseTrackingResult, PhaseTrackingError> {
        if frame.num_sweeps() == 0 || frame.sweep_len() != self.num_points {
            return Err(PhaseTrackingError::FrameLayout);
        }

        self.update_lp_abs_sweep(frame);
        self.iq_history.rotate_right(1);

        let peak = self.peak();
        let peak_loc_m = peak.map(|point| self.track(frame, point));

        if peak.is_none() {
            self.reset();
        }

        self.prev_peak_loc_m = peak_loc_m;

        Ok(PhaseTrackingResult {
            lp_abs_sweep: self.lp_abs_sweep.clone(),
            angle_sweep: mean_sweep(frame).iter().map(|z| z.arg()).collect(),
            threshold: self.threshold,
            rel_time_stamps: self.rel_time_stamps(),
            distance_history: self.distance_history.clone(),
            peak_loc_m,
            iq_history: self.iq_history.clone(),
        })
    }

    /// Updates the low-pass mean amplitude. The first frame starts the filter.
    fn update_lp_abs_sweep(&mut self, frame: &Frame<'_>) {
        let abs_sweep = mean_abs_sweep(frame);

        if self.lp_abs_sweep.is_empty() {
            self.lp_abs_sweep.clone_from(&abs_sweep);
        }

        for (lp, abs) in self.lp_abs_sweep.iter_mut().zip(abs_sweep) {
            *lp = *lp * LP_COEFF + abs * (1.0 - LP_COEFF);
        }
    }

    /// Returns the point of the first largest amplitude, if it is above the threshold.
    fn peak(&self) -> Option<usize> {
        let (point, max) =
            self.lp_abs_sweep
                .iter()
                .enumerate()
                .fold((0, f64::NEG_INFINITY), |best, (i, &v)| {
                    if v > best.1 { (i, v) } else { best }
                });

        (self.threshold < max).then_some(point)
    }

    /// Adds the motion of the peak point to the distance history.
    ///
    /// Returns the distance of the peak, in meters.
    fn track(&mut self, frame: &Frame<'_>, point: usize) -> f64 {
        let peak_point = i64::from(self.start_point)
            + i64::try_from(point).expect("point index fits into i64")
                * i64::from(self.step_length);
        #[expect(
            clippy::cast_precision_loss,
            reason = "point numbers stay far below 2^53, which is exact in f64"
        )]
        let peak_loc_m = peak_point as f64 * self.base_step_length_m;
        let prev = *self.prev_peak_loc_m.get_or_insert(peak_loc_m);

        if self.distance_history.is_empty() || (peak_loc_m - prev).abs() > MAX_PEAK_MOVE_M {
            self.distance_history = vec![0.0];
        }

        let column: Vec<Complex64> = frame
            .sweeps()
            .map(|sweep| to_complex(sweep[point]))
            .collect();
        self.append_motion(&column);
        self.last_sweep_prev_frame = column.last().copied();
        self.iq_history[0] = column.iter().sum::<Complex64>() / count_to_f64(column.len());

        peak_loc_m
    }

    /// Adds the phase steps of the peak column to the distance history and keeps the
    /// newest [`Processor::max_history`] values.
    fn append_motion(&mut self, column: &[Complex64]) {
        let mut phases: Vec<f64> = self
            .last_sweep_prev_frame
            .into_iter()
            .chain(column.iter().copied())
            .map(Complex64::arg)
            .collect();
        unwrap(&mut phases);

        let last = self.distance_history.last().copied().unwrap_or_default();
        let mut motion = 0.0;

        for step in phases.windows(2).map(|w| w[1] - w[0]) {
            motion += PERCEIVED_WAVELENGTH_M * step / TAU * M_TO_MM;
            self.distance_history.push(last + motion);
        }

        let excess = self.distance_history.len().saturating_sub(self.max_history);
        self.distance_history.drain(..excess);
    }

    /// Clears the tracking state when no peak is above the threshold.
    fn reset(&mut self) {
        self.distance_history.clear();
        self.last_sweep_prev_frame = None;
        self.iq_history = nan_history();
    }

    /// Returns the time stamps of the distance history, as `numpy.linspace`.
    fn rel_time_stamps(&self) -> Vec<f64> {
        let n = self.distance_history.len();
        let start = -TIME_HORIZON_S * count_to_f64(n) / count_to_f64(self.max_history);

        match n {
            0 => Vec::new(),
            1 => vec![start],
            _ => {
                let step = -start / count_to_f64(n - 1);
                (0..n)
                    .map(|i| {
                        if i == n - 1 {
                            0.0
                        } else {
                            start + count_to_f64(i) * step
                        }
                    })
                    .collect()
            }
        }
    }
}

/// Returns an IQ history of unknown values: NaN real parts and zero imaginary parts, as
/// `numpy.full(n, nan, dtype=complex128)`.
fn nan_history() -> Vec<Complex64> {
    vec![Complex64::new(f64::NAN, 0.0); NUM_POINTS_IN_IQ_HISTORY]
}

/// Converts an IQ point to `Complex64`.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

/// Returns the mean amplitude over the sweeps, per point. The frame has 1 or more sweeps.
fn mean_abs_sweep(frame: &Frame<'_>) -> Vec<f64> {
    let mut sums = vec![0.0; frame.sweep_len()];

    for sweep in frame.sweeps() {
        for (sum, &iq) in sums.iter_mut().zip(sweep) {
            *sum += to_complex(iq).norm();
        }
    }

    let n = count_to_f64(frame.num_sweeps());

    sums.iter().map(|s| s / n).collect()
}

/// Returns the mean IQ value over the sweeps, per point. The frame has 1 or more sweeps.
fn mean_sweep(frame: &Frame<'_>) -> Vec<Complex64> {
    let mut sums = vec![Complex64::default(); frame.sweep_len()];

    for sweep in frame.sweeps() {
        for (sum, &iq) in sums.iter_mut().zip(sweep) {
            *sum += to_complex(iq);
        }
    }

    let n = count_to_f64(frame.num_sweeps());

    sums.iter().map(|s| s / n).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_sensor_config_is_valid() {
        assert_eq!(sensor_config().validate(), Ok(()));
    }

    #[test]
    fn rejects_frame_mode() {
        let mut config = sensor_config();
        config.continuous_sweep_mode = false;
        assert_eq!(
            Processor::new(&config, 0.0025, ProcessorConfig::default()).err(),
            Some(PhaseTrackingError::ContinuousSweepMode)
        );
    }
}
