//! The breathing rate estimator: the `BreathingProcessor` of the Python tool.

use core::f64::consts::{PI, TAU};
use core::ops::{Add, Mul, Neg};

use a121::Frame;
use num_complex::Complex64;

use super::BreathingError;
use super::butter::{self, Coefficients};
use crate::algo::spectrum::{RealSpectrum, rfft_frequencies};
use crate::algo::{count_to_f64, exponential_smoothing_coefficient, trunc_to_i64};
use crate::prelude::*;

/// Seconds per minute.
const SECONDS_IN_MINUTE: f64 = 60.0;

/// Length of the breathing rate history, in seconds.
const HISTORY_S: f64 = SECONDS_IN_MINUTE * 2.0;

/// Order of the Butterworth filters.
const FILTER_ORDER: u8 = 2;

/// Output of the rate estimator for one frame.
#[derive(Debug, Clone, PartialEq)]
pub struct BreathingResult {
    /// Breathing rate in breaths per minute. `None` until a full time series is
    /// available, or when the spectrum peaks at 0 Hz.
    pub breathing_rate: Option<f64>,
    /// Spectrum of the breathing motion, weighted by the amplitude of each point. One
    /// value per [`super::Processor::frequencies`] bin.
    pub psd: Vec<f64>,
    /// Filtered phase of the center point over the time series, in radians, oldest first.
    pub breathing_motion: Vec<f64>,
    /// Rates reported every half time series, in breaths per minute, oldest first.
    /// NaN where none is reported. Covers 2 minutes.
    pub breathing_rate_history: Vec<f64>,
    /// Rates of all frames, in breaths per minute, oldest first. NaN without an
    /// estimate. Covers 2 minutes.
    pub all_breathing_rate_history: Vec<f64>,
}

/// IIR filter state of one point range: the last inputs and outputs, newest first.
#[derive(Debug, Clone)]
struct IirState<T> {
    /// The last `b.len()` inputs per point.
    inputs: Vec<Vec<T>>,
    /// The last `a.len() - 1` outputs per point.
    outputs: Vec<Vec<T>>,
}

impl<T> IirState<T>
where
    T: Copy + Default + Add<Output = T> + Mul<f64, Output = T> + Neg<Output = T>,
{
    /// Creates a zero state for `points` points.
    ///
    /// # Panics
    ///
    /// Panics if `a[0]` is not 1. [`Self::step`] uses the normalized direct form.
    fn new(filter: &Coefficients, points: usize) -> Self {
        // butter builds a monic denominator, so a[0] is 1.0 exactly.
        let normalized = filter.a.first() == Some(&1.0);
        assert!(normalized, "a[0] is 1: butter builds a monic polynomial");

        Self {
            inputs: vec![vec![T::default(); points]; filter.b.len()],
            outputs: vec![vec![T::default(); points]; filter.a.len() - 1],
        }
    }

    /// Filters one new input per point and returns the outputs, as the direct form of
    /// the Python tool.
    fn step(&mut self, filter: &Coefficients, input: Vec<T>) -> Vec<T> {
        self.inputs.rotate_right(1);
        self.inputs[0] = input;

        let output: Vec<T> = (0..self.inputs[0].len())
            .map(|p| {
                let feedback = weighted_sum(&filter.a[1..], &self.outputs, p);
                let feedforward = weighted_sum(&filter.b, &self.inputs, p);
                -feedback + feedforward
            })
            .collect();

        self.outputs.rotate_right(1);
        self.outputs[0].clone_from(&output);

        output
    }
}

/// Returns `sum(coefficients[i] * rows[i][point])`.
fn weighted_sum<T>(coefficients: &[f64], rows: &[Vec<T>], point: usize) -> T
where
    T: Copy + Default + Add<Output = T> + Mul<f64, Output = T>,
{
    coefficients
        .iter()
        .zip(rows)
        .fold(T::default(), |sum, (&c, row)| sum + row[point] * c)
}

/// The breathing rate estimator. It analyzes the points `start..end` of each frame.
#[derive(Debug, Clone)]
pub(super) struct RateEstimator {
    /// Number of frames in the time series. 1 or more.
    time_series_length: usize,
    /// Frames between two reported rates.
    report_interval: usize,
    /// Low-pass filter that estimates the static part.
    static_filter: Coefficients,
    /// Band-pass filter of the breathing band.
    angle_filter: Coefficients,
    /// Smoothing coefficient of the amplitude.
    sf: f64,
    /// Frequency of each spectrum bin, in hertz.
    frequencies: Vec<f64>,
    /// Hamming window of the time series.
    window: Vec<f64>,
    /// FFT of the padded time series.
    spectrum: RealSpectrum,
    /// Length of the rate histories.
    history_length: usize,
    /// First analyzed point.
    start: usize,
    /// End of the analyzed points, exclusive.
    end: usize,
    /// State of the analysis. Reset by [`RateEstimator::reinitialize`].
    state: State,
}

/// The state of the rate estimator that a new point range resets.
#[derive(Debug, Clone)]
struct State {
    /// Static part filter.
    static_iir: IirState<Complex64>,
    /// Breathing band filter.
    angle_iir: IirState<f64>,
    /// Filtered phase per frame (rows, oldest first) and point (columns).
    motion: Vec<Vec<f64>>,
    /// Frames without a rate estimate.
    init_counter: usize,
    /// Phase of the previous frame per point.
    prev_angle: Option<Vec<f64>>,
    /// Low-pass amplitude per point.
    lp_filt_ampl: Option<Vec<f64>>,
    /// Frames since the last reported rate.
    point_counter: usize,
    /// Unwrapped phase per point.
    angle_unwrapped: Vec<f64>,
    /// Reported rates, oldest first.
    breathing_rate_history: Vec<f64>,
    /// All rates, oldest first.
    all_breathing_rate_history: Vec<f64>,
}

impl RateEstimator {
    /// Creates an estimator for frames at `fs` hertz that analyzes `points` points.
    pub(super) fn new(
        config: &super::BreathingConfig,
        fs: f64,
        points: usize,
    ) -> Result<Self, BreathingError> {
        let low = config.lowest_breathing_rate / SECONDS_IN_MINUTE;
        let high = config.highest_breathing_rate / SECONDS_IN_MINUTE;
        let time_series_length = frames(config.time_series_length_s, fs);

        if !(low > 0.0 && low < high && high < fs / 2.0) || time_series_length == 0 {
            return Err(BreathingError::BreathingBand);
        }

        let padded = 1_usize << (time_series_length.ilog2() + 1);
        let n = count_to_f64(time_series_length);
        let window = (0..time_series_length)
            .map(|i| 0.54 - 0.46 * (TAU * count_to_f64(i) / (n - 1.0)).cos())
            .collect();
        let static_filter = butter::lowpass(FILTER_ORDER, low, fs);
        let angle_filter = butter::bandpass(FILTER_ORDER, low, high, fs);
        let history_length = frames(HISTORY_S, fs);

        Ok(Self {
            report_interval: time_series_length - time_series_length / 2,
            state: State::new(
                &static_filter,
                &angle_filter,
                time_series_length,
                points,
                history_length,
            ),
            time_series_length,
            static_filter,
            angle_filter,
            sf: exponential_smoothing_coefficient(fs, config.time_series_length_s),
            frequencies: rfft_frequencies(padded, fs),
            window: if time_series_length == 1 {
                vec![1.0]
            } else {
                window
            },
            spectrum: RealSpectrum::new(padded),
            history_length,
            start: 0,
            end: points,
        })
    }

    /// Returns the frequency of each spectrum bin, in hertz.
    pub(super) fn frequencies(&self) -> &[f64] {
        &self.frequencies
    }

    /// Returns the analyzed point range.
    pub(super) fn range(&self) -> (usize, usize) {
        (self.start, self.end)
    }

    /// Resets the state and analyzes the points `start..end` from now on.
    pub(super) fn reinitialize(&mut self, start: usize, end: usize) {
        self.start = start;
        self.end = end;
        self.state = State::new(
            &self.static_filter,
            &self.angle_filter,
            self.time_series_length,
            end - start,
            self.history_length,
        );
    }

    /// Processes one frame. The frame has 1 or more sweeps and at least `end` points.
    pub(super) fn process(&mut self, frame: &Frame<'_>) -> BreathingResult {
        let mean_sweep = self.mean_sweep(frame);
        let static_part = self
            .state
            .static_iir
            .step(&self.static_filter, mean_sweep.clone());
        let zero_mean: Vec<Complex64> = mean_sweep
            .iter()
            .zip(&static_part)
            .map(|(m, s)| m - s)
            .collect();

        self.update_amplitude(&zero_mean);
        let unwrapped = self.unwrap_angles(&zero_mean);
        let motion = self.state.angle_iir.step(&self.angle_filter, unwrapped);
        self.state.motion.rotate_left(1);
        let last = self.state.motion.len() - 1;
        self.state.motion[last] = motion;

        let psd = self.weighted_spectrum();
        let breathing_rate = self.estimate_rate(&psd);
        self.update_histories(breathing_rate);

        let center = (self.end - self.start) / 2;

        BreathingResult {
            breathing_rate,
            psd,
            breathing_motion: self.state.motion.iter().map(|row| row[center]).collect(),
            breathing_rate_history: self.state.breathing_rate_history.clone(),
            all_breathing_rate_history: self.state.all_breathing_rate_history.clone(),
        }
    }

    /// Returns the mean IQ value over the sweeps of the analyzed points.
    fn mean_sweep(&self, frame: &Frame<'_>) -> Vec<Complex64> {
        let mut sums = vec![Complex64::default(); self.end - self.start];

        for sweep in frame.sweeps() {
            for (sum, iq) in sums.iter_mut().zip(&sweep[self.start..self.end]) {
                *sum += Complex64::new(f64::from(iq.re), f64::from(iq.im));
            }
        }

        let n = count_to_f64(frame.num_sweeps());

        sums.iter().map(|s| s / n).collect()
    }

    /// Updates the low-pass amplitude per point. The first frame starts the filter.
    fn update_amplitude(&mut self, zero_mean: &[Complex64]) {
        let sf = self.sf;
        let amplitude = self
            .state
            .lp_filt_ampl
            .get_or_insert_with(|| zero_mean.iter().map(|z| z.norm()).collect());

        for (lp, z) in amplitude.iter_mut().zip(zero_mean) {
            *lp = sf * *lp + (1.0 - sf) * z.norm();
        }
    }

    /// Adds the wrapped phase step of each point to the unwrapped phase and returns it.
    fn unwrap_angles(&mut self, zero_mean: &[Complex64]) -> Vec<f64> {
        let angle: Vec<f64> = zero_mean.iter().map(|z| z.arg()).collect();
        let prev = self.state.prev_angle.get_or_insert_with(|| angle.clone());

        for ((unwrapped, &a), &p) in self
            .state
            .angle_unwrapped
            .iter_mut()
            .zip(&angle)
            .zip(&*prev)
        {
            let mut diff = a - p;

            if PI < diff {
                diff -= TAU;
            }

            if diff < -PI {
                diff += TAU;
            }

            *unwrapped += diff;
        }

        *prev = angle;

        self.state.angle_unwrapped.clone()
    }

    /// Returns the spectrum of the windowed motion, weighted by the amplitude per point.
    fn weighted_spectrum(&self) -> Vec<f64> {
        let amplitude = self
            .state
            .lp_filt_ampl
            .as_deref()
            .expect("amplitude is set: update_amplitude runs first");
        let mut weighted = vec![0.0; self.frequencies.len()];

        for (point, &weight) in amplitude.iter().enumerate() {
            let column = self
                .state
                .motion
                .iter()
                .zip(&self.window)
                .map(|(row, w)| row[point] * w);

            for (sum, magnitude) in weighted.iter_mut().zip(self.spectrum.magnitudes(column)) {
                *sum += magnitude * weight;
            }
        }

        let total: f64 = amplitude.iter().sum();

        weighted.iter().map(|w| w / total).collect()
    }

    /// Returns the rate in breaths per minute from the spectrum peak, once a full time
    /// series is available.
    fn estimate_rate(&mut self, psd: &[f64]) -> Option<f64> {
        let peak = first_argmax(psd);
        let ready = peak != 0 && self.time_series_length < self.state.init_counter;
        // The Python tool fails on a peak in the last bin; here it gives no estimate.
        let neighbors = (
            psd.get(peak.wrapping_sub(1)..=peak + 1),
            self.frequencies.get(peak.wrapping_sub(1)..=peak + 1),
        );

        if let (true, (Some(y), Some(x))) = (ready, neighbors) {
            return Some(peak_interpolation(y, x) * SECONDS_IN_MINUTE);
        }

        self.state.init_counter += 1;

        None
    }

    /// Adds the rate of this frame to the histories.
    fn update_histories(&mut self, rate: Option<f64>) {
        let state = &mut self.state;
        let value = rate.unwrap_or(f64::NAN);

        push_back(&mut state.all_breathing_rate_history, value);

        if self.report_interval <= state.point_counter {
            push_back(&mut state.breathing_rate_history, value);
            state.point_counter = 0;
        } else {
            push_back(&mut state.breathing_rate_history, f64::NAN);
            state.point_counter += 1;
        }
    }
}

impl State {
    /// Creates the start state for `points` points.
    fn new(
        static_filter: &Coefficients,
        angle_filter: &Coefficients,
        time_series_length: usize,
        points: usize,
        history_length: usize,
    ) -> Self {
        Self {
            static_iir: IirState::new(static_filter, points),
            angle_iir: IirState::new(angle_filter, points),
            motion: vec![vec![0.0; points]; time_series_length],
            init_counter: 0,
            prev_angle: None,
            lp_filt_ampl: None,
            point_counter: 0,
            angle_unwrapped: vec![0.0; points],
            breathing_rate_history: vec![f64::NAN; history_length],
            all_breathing_rate_history: vec![f64::NAN; history_length],
        }
    }
}

/// Drops the oldest value and appends `value`, as `numpy.roll(-1)` and a write to the end.
fn push_back(history: &mut [f64], value: f64) {
    history.rotate_left(1);

    if let Some(last) = history.last_mut() {
        *last = value;
    }
}

/// Returns the number of frames in `seconds` at `fs` hertz, truncated like Python `int()`.
fn frames(seconds: f64, fs: f64) -> usize {
    usize::try_from(trunc_to_i64(seconds * fs)).unwrap_or(0)
}

/// Returns the index of the first largest value, or 0 for an empty slice.
fn first_argmax(values: &[f64]) -> usize {
    values
        .iter()
        .enumerate()
        .fold((0, f64::NEG_INFINITY), |best, (i, &v)| {
            if v > best.1 { (i, v) } else { best }
        })
        .0
}

/// Returns the location of the vertex of the parabola through three points.
fn peak_interpolation(y: &[f64], x: &[f64]) -> f64 {
    let a = (x[0] * (y[2] - y[1]) + x[1] * (y[0] - y[2]) + x[2] * (y[1] - y[0]))
        / ((x[0] - x[1]) * (x[0] - x[2]) * (x[1] - x[2]));
    let b = (y[1] - y[0]) / (x[1] - x[0]) - a * (x[0] + x[1]);

    -b / (2.0 * a)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parabola_vertex() {
        // y = -(x - 2.5)^2 at x = 1, 2, 3.
        let x = [1.0, 2.0, 3.0];
        let y = x.map(|v: f64| -(v - 2.5) * (v - 2.5));
        assert!((peak_interpolation(&y, &x) - 2.5).abs() < 1e-12);
    }

    #[test]
    fn padded_length_is_next_power_of_two() {
        let config = super::super::BreathingConfig::default();
        let estimator = RateEstimator::new(&config, 20.0, 3).unwrap();
        // 400 frames pad to 512: 257 bins.
        assert_eq!(estimator.frequencies().len(), 257);
        assert_eq!(estimator.report_interval, 200);
    }
}
