//! Amplitude, phase and distance-velocity map of a sparse IQ frame.
//!
//! Port of `acconeer.exptool.a121.algo.sparse_iq` (Clear BSD, Copyright Acconeer AB).

use std::f32::consts::PI;
use std::fmt;
use std::ops::Range;
use std::sync::Arc;

use a121::Frame;
use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};

use crate::Grid;

/// How [`SubsweepResult::amplitudes`] combines the sweeps of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AmplitudeMethod {
    /// Magnitude of the mean sweep. Moving targets cancel out.
    #[default]
    Coherent,
    /// Mean of the magnitudes. Keeps moving targets.
    Noncoherent,
    /// Largest value of the distance-velocity map per distance.
    FftMax,
}

/// Processed values of one subsweep.
#[derive(Debug, Clone, PartialEq)]
pub struct SubsweepResult {
    /// Amplitude per distance point.
    pub amplitudes: Vec<f32>,
    /// Phase of the mean sweep per distance point, in radians (`-π..=π`).
    pub phases: Vec<f32>,
    /// FFT magnitude per velocity bin (rows) and distance point (columns).
    ///
    /// Row 0 is the most negative velocity; see [`velocity_axis`](crate::axes::velocity_axis).
    pub distance_velocity_map: Grid,
}

/// A frame that does not fit the processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProcessError {
    /// The frame has another number of sweeps than the processor.
    SweepCount {
        /// Sweeps the processor expects.
        expected: usize,
        /// Sweeps the frame has.
        actual: usize,
    },
    /// The point range is empty or outside a sweep.
    PointRange,
}

impl fmt::Display for ProcessError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::SweepCount { expected, actual } => {
                write!(f, "frame has {actual} sweeps, processor expects {expected}")
            }
            Self::PointRange => f.write_str("point range is empty or outside the sweep"),
        }
    }
}

impl std::error::Error for ProcessError {}

/// Sparse IQ processor for frames with a fixed number of sweeps.
///
/// The distance-velocity map is the magnitude of a Hann-windowed FFT over the sweeps,
/// shifted so that zero velocity is in the middle row. This is a coherent integration
/// over one frame.
pub struct SparseIq {
    /// How to compute amplitudes.
    method: AmplitudeMethod,
    /// Hann window, normalized to a sum of 1. One value per sweep.
    window: Vec<f32>,
    /// FFT over the sweeps.
    fft: Arc<dyn Fft<f32>>,
    /// FFT buffer. One value per sweep.
    buffer: Vec<Complex32>,
    /// FFT scratch space.
    scratch: Vec<Complex32>,
}

impl SparseIq {
    /// Creates a processor for frames with `sweeps_per_frame` sweeps.
    ///
    /// Returns `None` if `sweeps_per_frame` is zero.
    #[must_use]
    pub fn new(sweeps_per_frame: usize, method: AmplitudeMethod) -> Option<Self> {
        if sweeps_per_frame == 0 {
            return None;
        }

        let fft = FftPlanner::new().plan_fft_forward(sweeps_per_frame);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];

        Some(Self {
            method,
            window: normalized_hann(sweeps_per_frame),
            fft,
            buffer: vec![Complex32::default(); sweeps_per_frame],
            scratch,
        })
    }

    /// Processes the points `points` of each sweep, normally one subsweep.
    ///
    /// # Errors
    ///
    /// Returns [`ProcessError::SweepCount`] if the frame has another number of sweeps,
    /// and [`ProcessError::PointRange`] if `points` is empty or outside a sweep.
    pub fn process(
        &mut self,
        frame: &Frame<'_>,
        points: Range<usize>,
    ) -> Result<SubsweepResult, ProcessError> {
        self.check_frame(frame, &points)?;

        let sweeps = self.window.len();
        let mut result = SubsweepResult {
            amplitudes: Vec::with_capacity(points.len()),
            phases: Vec::with_capacity(points.len()),
            distance_velocity_map: Grid::zeros(sweeps, points.len()),
        };

        for (column, point) in points.enumerate() {
            self.load_column(frame, point);
            let (amplitude, phase) = self.mean_statistics();
            let fft_max = self.transform_into(&mut result.distance_velocity_map, column);

            result.amplitudes.push(match self.method {
                AmplitudeMethod::Coherent => amplitude.coherent,
                AmplitudeMethod::Noncoherent => amplitude.noncoherent,
                AmplitudeMethod::FftMax => fft_max,
            });
            result.phases.push(phase);
        }

        Ok(result)
    }

    /// Checks the sweep count and the point range.
    fn check_frame(&self, frame: &Frame<'_>, points: &Range<usize>) -> Result<(), ProcessError> {
        if frame.num_sweeps() != self.window.len() {
            return Err(ProcessError::SweepCount {
                expected: self.window.len(),
                actual: frame.num_sweeps(),
            });
        }

        if points.is_empty() || points.end > frame.sweep_len() {
            return Err(ProcessError::PointRange);
        }

        Ok(())
    }

    /// Copies point `point` of every sweep into the buffer.
    fn load_column(&mut self, frame: &Frame<'_>, point: usize) {
        for (slot, sweep) in self.buffer.iter_mut().zip(frame.sweeps()) {
            let iq = sweep[point];
            *slot = Complex32::new(f32::from(iq.re), f32::from(iq.im));
        }
    }

    /// Returns the amplitudes and the phase of the mean of the buffer.
    #[expect(
        clippy::cast_precision_loss,
        reason = "sweep count is at most 4095, which is exact in f32"
    )]
    fn mean_statistics(&self) -> (Amplitudes, f32) {
        let n = self.buffer.len() as f32;
        let mean = self.buffer.iter().sum::<Complex32>() / n;
        let noncoherent = self.buffer.iter().map(|z| z.norm()).sum::<f32>() / n;

        let amplitudes = Amplitudes {
            coherent: mean.norm(),
            noncoherent,
        };

        (amplitudes, mean.arg())
    }

    /// Windows and transforms the buffer, then writes the shifted magnitudes into
    /// column `column` of `map`. Returns the largest magnitude.
    fn transform_into(&mut self, map: &mut Grid, column: usize) -> f32 {
        for (z, w) in self.buffer.iter_mut().zip(&self.window) {
            *z *= *w;
        }

        self.fft
            .process_with_scratch(&mut self.buffer, &mut self.scratch);

        let n = self.buffer.len();
        let mut max = 0.0_f32;
        for row in 0..n {
            let magnitude = self.buffer[fftshift_source(row, n)].norm();
            map.set(row, column, magnitude);
            max = max.max(magnitude);
        }

        max
    }
}

/// Coherent and non-coherent amplitude of one point.
struct Amplitudes {
    /// Magnitude of the mean.
    coherent: f32,
    /// Mean of the magnitudes.
    noncoherent: f32,
}

/// Returns the FFT bin that `fftshift` moves to output index `row`.
fn fftshift_source(row: usize, n: usize) -> usize {
    (row + n - n / 2) % n
}

/// Returns a symmetric Hann window (`numpy.hanning`) normalized to a sum of 1.
#[expect(
    clippy::cast_precision_loss,
    reason = "window length is at most 4095, which is exact in f32"
)]
fn normalized_hann(len: usize) -> Vec<f32> {
    let window: Vec<f32> = if len == 1 {
        vec![1.0]
    } else {
        let denominator = (len - 1) as f32;
        (0..len)
            .map(|n| 0.5 - 0.5 * (2.0 * PI * n as f32 / denominator).cos())
            .collect()
    };

    let sum: f32 = window.iter().sum();
    window.into_iter().map(|w| w / sum).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fftshift_moves_dc_to_middle() {
        let shifted: Vec<usize> = (0..4).map(|i| fftshift_source(i, 4)).collect();
        assert_eq!(shifted, vec![2, 3, 0, 1]);
        let shifted: Vec<usize> = (0..5).map(|i| fftshift_source(i, 5)).collect();
        assert_eq!(shifted, vec![3, 4, 0, 1, 2]);
    }

    #[test]
    fn hann_matches_numpy() {
        // numpy.hanning(5) = [0, 0.5, 1, 0.5, 0], sum 2.
        let window = normalized_hann(5);
        let expected = [0.0, 0.25, 0.5, 0.25, 0.0];
        for (w, e) in window.iter().zip(expected) {
            assert!((w - e).abs() < 1e-6, "{window:?}");
        }
    }

    #[test]
    fn static_target_is_at_zero_velocity() {
        let data = vec![a121::Iq::new(100, 0); 8 * 3];
        let frame = Frame::new(&data, 3).unwrap();
        let mut processor = SparseIq::new(8, AmplitudeMethod::Coherent).unwrap();
        let result = processor.process(&frame, 0..3).unwrap();

        assert!((result.amplitudes[0] - 100.0).abs() < 1e-3);
        let map = &result.distance_velocity_map;
        let zero_row = 4;
        assert!(map.get(zero_row, 0).unwrap() > 99.0);
        assert!(map.get(zero_row + 1, 0).unwrap() < 60.0);
    }
}
