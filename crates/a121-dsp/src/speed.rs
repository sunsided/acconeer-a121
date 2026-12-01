//! Speed detector: radial speed per distance from a Welch power spectrum over the sweeps.
//!
//! Port of `acconeer.exptool.a121.algo.speed` (Clear BSD, Copyright Acconeer AB).
//!
//! The Welch spectrum splits the sweeps of each point into segments without overlap,
//! removes the mean of each segment, applies a periodic Hann window, and averages the
//! power of the segment FFTs. A frequency `f` is the speed `f · λ / 2`. The peak of the
//! spectrum is a speed if it is a factor above the median of the spectrum.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Columns[sweeps per point]
//!     Columns --> Welch[Welch PSD: detrend, Hann, FFT, mean]
//!     Welch --> Peak[argmax above median x threshold]
//!     Peak --> Interp[parabolic, then linear interpolation]
//!     Interp --> Speed[speed per point, max speed]
//! ```

use std::f64::consts::PI;
use std::fmt;
use std::sync::Arc;

use a121::{Frame, IdleState, Prf, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;
use rustfft::{Fft, FftPlanner};

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, PERCEIVED_WAVELENGTH_M, count_to_f64, envelope_fwhm_m, select_prf,
    trunc_to_i64,
};

/// Number of Welch segments of the detector. The sweeps per frame are `4 * num_bins`.
pub const NUM_SEGMENTS: usize = 4;

/// Overhead per sweep that the RSS library adds, in seconds.
const SWEEP_OVERHEAD_S: f64 = 2e-6;

/// Share of the sweep period that the RSS library uses for samples.
const SWEEP_DUTY: f64 = 0.98;

/// Largest overhead per sweep, in samples.
const MAX_SAMPLE_OVERHEAD: f64 = 4.0;

/// Share of the largest HWAAS that the detector uses.
const HWAAS_MARGIN: f64 = 0.9;

/// Largest HWAAS value.
const MAX_HWAAS: i64 = 511;

/// Largest number of points in the sensor buffer.
const MAX_BUFFER_POINTS: u32 = 4095;

/// Oversampling of the minimum sweep rate.
const SWEEP_RATE_OVERSAMPLING: f64 = 1.1;

/// An error of the speed detector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpeedError {
    /// The profile is 1 or 2. Only profiles 3, 4 and 5 are supported.
    Profile,
    /// The sweep rate is too low for the max speed.
    SweepRate,
    /// The frame rate is higher than the sweep rate allows.
    FrameRate,
    /// The frame does not fit into the sensor buffer.
    BufferSize,
    /// No PRF reaches the end of the range.
    NoPrf,
    /// The max speed, sweep rate or threshold is not positive and finite.
    Value,
    /// The frame has fewer sweeps than one segment or another number of points.
    FrameLayout,
}

impl fmt::Display for SpeedError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Profile => "only profiles 3, 4 and 5 are supported",
            Self::SweepRate => "sweep rate is too low for the max speed",
            Self::FrameRate => "frame rate is too high for the sweep rate",
            Self::BufferSize => "frame does not fit into the sensor buffer",
            Self::NoPrf => "no PRF reaches the end of the range",
            Self::Value => "max speed, sweep rate and threshold must be positive and finite",
            Self::FrameLayout => "frame has too few sweeps or another number of points",
        })
    }
}

impl std::error::Error for SpeedError {}

/// Configuration of the speed detector.
///
/// The defaults are the defaults of the Acconeer speed detector.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorConfig {
    /// First measured point, in base points.
    pub start_point: i32,
    /// Number of measured points.
    pub num_points: u16,
    /// Step length in base points. `None` uses a step that gives independent points.
    pub step_length: Option<u16>,
    /// Profile 3, 4 or 5. `None` uses the highest profile without direct leakage.
    pub profile: Option<Profile>,
    /// Frame rate in hertz. `None` measures frames as fast as the host reads them.
    pub frame_rate: Option<f32>,
    /// Number of frequency bins. The speed resolution is about `max_speed / num_bins`.
    pub num_bins: u16,
    /// Sweep rate in hertz. `None` uses the lowest rate for `max_speed`.
    pub sweep_rate: Option<u32>,
    /// HWAAS. `None` uses 90 % of the largest HWAAS for the sweep rate.
    pub hwaas: Option<u16>,
    /// Largest speed to measure, in meters per second.
    pub max_speed: f64,
    /// Factor above the median of the spectrum that a peak needs.
    pub threshold: f64,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            start_point: 200,
            num_points: 1,
            step_length: None,
            profile: None,
            frame_rate: None,
            num_bins: 50,
            sweep_rate: None,
            hwaas: None,
            max_speed: 10.0,
            threshold: 100.0,
        }
    }
}

impl DetectorConfig {
    /// Returns the lowest sweep rate, in hertz, that measures `max_speed` with 10 % margin.
    ///
    /// # Errors
    ///
    /// Returns [`SpeedError::Value`] if the max speed is not positive and finite, or too
    /// large for a sweep rate.
    pub fn min_sweep_rate(&self) -> Result<u32, SpeedError> {
        if !(self.max_speed.is_finite() && self.max_speed > 0.0) {
            return Err(SpeedError::Value);
        }

        let rate = (SWEEP_RATE_OVERSAMPLING * 2.0 * self.max_speed / PERCEIVED_WAVELENGTH_M).ceil();

        u32::try_from(trunc_to_i64(rate)).map_err(|_| SpeedError::Value)
    }

    /// Returns the sensor config of the detector, as the Python detector derives it.
    ///
    /// # Errors
    ///
    /// Returns [`SpeedError::Profile`], [`SpeedError::SweepRate`],
    /// [`SpeedError::FrameRate`], [`SpeedError::BufferSize`], [`SpeedError::NoPrf`] and
    /// [`SpeedError::Value`] for the config rules of the Python tool.
    pub fn sensor_config(&self) -> Result<SensorConfig, SpeedError> {
        let min_sweep_rate = self.min_sweep_rate()?;
        let sweep_rate = self.sweep_rate.unwrap_or(min_sweep_rate);
        // Zero bins or more than u16::MAX sweeps per frame cannot make a valid config.
        let sweeps_per_frame = self
            .num_bins
            .checked_mul(4)
            .filter(|&spf| spf > 0)
            .ok_or(SpeedError::Value)?;
        self.validate(sweep_rate, min_sweep_rate, sweeps_per_frame)?;

        let profile = self
            .profile
            .unwrap_or_else(|| auto_profile(self.start_point));
        let step_length = self
            .step_length
            .unwrap_or_else(|| default_step_length(profile));
        let span = i64::from(self.num_points.saturating_sub(1)) * i64::from(step_length);
        let end_point =
            i32::try_from(i64::from(self.start_point) + span).map_err(|_| SpeedError::NoPrf)?;
        let end_m = f64::from(end_point) * APPROX_BASE_STEP_LENGTH_M;
        let prf = select_prf(end_m, profile).ok_or(SpeedError::NoPrf)?;
        let hwaas = self
            .hwaas
            .unwrap_or_else(|| auto_hwaas(sweep_rate, self.num_points, prf));

        let mut config = SensorConfig {
            sweeps_per_frame,
            sweep_rate: Some(sweep_rate_f32(sweep_rate)),
            frame_rate: self.frame_rate,
            inter_frame_idle_state: IdleState::Ready,
            ..SensorConfig::default()
        };
        config.subsweeps[0] = SubsweepConfig {
            start_point: self.start_point,
            num_points: self.num_points,
            step_length,
            profile,
            hwaas,
            prf,
            ..SubsweepConfig::default()
        };

        Ok(config)
    }

    /// Checks the profile, sweep rate, frame rate and buffer size.
    fn validate(&self, sweep_rate: u32, min_sweep_rate: u32, spf: u16) -> Result<(), SpeedError> {
        if matches!(self.profile, Some(Profile::Profile1 | Profile::Profile2)) {
            return Err(SpeedError::Profile);
        }

        if !(self.threshold.is_finite() && self.threshold > 0.0) || sweep_rate == 0 {
            return Err(SpeedError::Value);
        }

        if self.sweep_rate.is_some_and(|rate| rate < min_sweep_rate) {
            return Err(SpeedError::SweepRate);
        }

        let max_frame_rate = f64::from(sweep_rate) / f64::from(spf.max(1));

        if self.sweep_rate.is_some()
            && self
                .frame_rate
                .is_some_and(|rate| f64::from(rate) > max_frame_rate)
        {
            return Err(SpeedError::FrameRate);
        }

        if u32::from(self.num_points) * u32::from(spf) > MAX_BUFFER_POINTS {
            return Err(SpeedError::BufferSize);
        }

        Ok(())
    }
}

/// Converts a sweep rate in hertz to `f32`.
#[expect(
    clippy::cast_precision_loss,
    reason = "sweep rates stay far below 2^24 hertz, which is exact in f32"
)]
fn sweep_rate_f32(rate: u32) -> f32 {
    rate as f32
}

/// Returns the highest of profiles 3, 4 and 5 whose direct leakage ends before the start.
fn auto_profile(start_point: i32) -> Profile {
    let start_m = f64::from(start_point) * APPROX_BASE_STEP_LENGTH_M;

    [Profile::Profile5, Profile::Profile4]
        .into_iter()
        .find(|&p| 2.0 * envelope_fwhm_m(p) <= start_m)
        .unwrap_or(Profile::Profile3)
}

/// Returns the step length that gives independent points for a profile.
const fn default_step_length(profile: Profile) -> u16 {
    match profile {
        Profile::Profile1 => 12,
        Profile::Profile2 => 24,
        Profile::Profile3 => 48,
        Profile::Profile4 => 72,
        Profile::Profile5 => 120,
    }
}

/// Returns the duration of one sample of profiles 3 to 5, in nanoseconds.
const fn sample_duration_ns(prf: Prf) -> f64 {
    match prf {
        // 19.5 MHz needs profile 1, which the detector rejects. Profile 1 takes 1487 ns.
        Prf::Prf19_5MHz => 1487.0,
        Prf::Prf15_6MHz => 1026.0,
        Prf::Prf13_0MHz => 1231.0,
        Prf::Prf8_7MHz => 1846.0,
        Prf::Prf6_5MHz => 2462.0,
        Prf::Prf5_2MHz => 3077.0,
    }
}

/// Returns 90 % of the largest HWAAS that fits into one sweep period, at least 1.
fn auto_hwaas(sweep_rate: u32, num_points: u16, prf: Prf) -> u16 {
    let sample_s = sample_duration_ns(prf) * 1e-9;
    let sample_count = (1.0 / f64::from(sweep_rate) - SWEEP_OVERHEAD_S) * SWEEP_DUTY
        / (f64::from(num_points) * sample_s);
    let max_hwaas = trunc_to_i64((sample_count - MAX_SAMPLE_OVERHEAD).floor()).min(MAX_HWAAS);
    #[expect(
        clippy::cast_precision_loss,
        reason = "max_hwaas is at most 511 in magnitude here or saturated, exact in f64"
    )]
    let scaled = trunc_to_i64(max_hwaas as f64 * HWAAS_MARGIN);

    u16::try_from(scaled.max(1)).unwrap_or(1)
}

/// Speeds of one frame.
#[derive(Debug, Clone, PartialEq)]
pub struct SpeedResult {
    /// Speed per point in meters per second. 0 where no peak passes the threshold.
    pub speed_per_depth: Vec<f64>,
    /// The speed of largest magnitude. The negative one wins a tie.
    pub max_speed: f64,
    /// Power spectral density, row-major: one row per speed, one column per point.
    pub psd: Vec<f64>,
    /// Speed of each PSD row, in meters per second, ascending.
    pub velocities: Vec<f64>,
    /// Threshold per point: median PSD times the threshold factor.
    pub thresholds: Vec<f64>,
}

/// The speed processor.
pub struct Processor {
    /// Factor above the median PSD that a peak needs.
    threshold: f64,
    /// Sweeps per Welch segment.
    segment_length: usize,
    /// Periodic Hann window of one segment.
    window: Vec<f64>,
    /// `1 / (fs * sum(window²))`: the density scale of the PSD.
    scale: f64,
    /// Speed of each FFT bin after the shift, in meters per second.
    velocities: Vec<f64>,
    /// FFT over one segment.
    fft: Arc<dyn Fft<f64>>,
}

impl Processor {
    /// Creates a processor for frames at `sweep_rate` hertz with `num_segments` Welch
    /// segments per frame.
    ///
    /// A segment holds `sweeps_per_frame / num_segments` sweeps, at least 2.
    ///
    /// # Errors
    ///
    /// Returns [`SpeedError::Value`] for a sweep rate or threshold that is not positive and
    /// finite, or no segments.
    pub fn new(
        sweeps_per_frame: usize,
        sweep_rate: f64,
        num_segments: usize,
        threshold: f64,
    ) -> Result<Self, SpeedError> {
        let valid = sweep_rate.is_finite()
            && sweep_rate > 0.0
            && threshold.is_finite()
            && threshold > 0.0
            && num_segments > 0
            && sweeps_per_frame > 0;

        if !valid {
            return Err(SpeedError::Value);
        }

        let segment_length = (sweeps_per_frame / num_segments).max(2);
        if sweeps_per_frame < segment_length {
            // A frame of this config could never fill one segment.
            return Err(SpeedError::Value);
        }
        let n = count_to_f64(segment_length);
        let window: Vec<f64> = (0..segment_length)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * count_to_f64(i) / n).cos())
            .collect();
        let scale = 1.0 / (sweep_rate * window.iter().map(|w| w * w).sum::<f64>());

        Ok(Self {
            threshold,
            velocities: fftshift(&fft_frequencies(segment_length, sweep_rate))
                .iter()
                .map(|f| f * PERCEIVED_WAVELENGTH_M)
                .collect(),
            fft: FftPlanner::new().plan_fft_forward(segment_length),
            segment_length,
            window,
            scale,
        })
    }

    /// Creates the processor of a detector config, with [`NUM_SEGMENTS`] segments.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`] and [`Processor::new`].
    pub fn from_detector(config: &DetectorConfig) -> Result<Self, SpeedError> {
        let sensor = config.sensor_config()?;
        let sweep_rate = f64::from(sensor.sweep_rate.unwrap_or_default());

        Self::new(
            usize::from(sensor.sweeps_per_frame),
            sweep_rate,
            NUM_SEGMENTS,
            config.threshold,
        )
    }

    /// Returns the speed of each PSD row, in meters per second.
    #[must_use]
    pub fn velocities(&self) -> &[f64] {
        &self.velocities
    }

    /// Processes one frame. All points of each sweep are used.
    ///
    /// # Errors
    ///
    /// Returns [`SpeedError::FrameLayout`] if the frame has fewer sweeps than one segment.
    pub fn process(&self, frame: &Frame<'_>) -> Result<SpeedResult, SpeedError> {
        if frame.num_sweeps() < self.segment_length {
            return Err(SpeedError::FrameLayout);
        }

        let points = frame.sweep_len();
        let rows = self.segment_length;
        let mut psd = vec![0.0; rows * points];
        let mut speed_per_depth = Vec::with_capacity(points);
        let mut thresholds = Vec::with_capacity(points);

        for point in 0..points {
            let column = self.welch(&column(frame, point));
            let (speed, threshold) = self.speed(&column);

            for (row, value) in column.iter().enumerate() {
                psd[row * points + point] = *value;
            }

            speed_per_depth.push(speed);
            thresholds.push(threshold);
        }

        Ok(SpeedResult {
            max_speed: max_magnitude(&speed_per_depth),
            speed_per_depth,
            psd,
            velocities: self.velocities.clone(),
            thresholds,
        })
    }

    /// Returns the shifted Welch PSD of one point: mean over segments without overlap.
    fn welch(&self, samples: &[Complex64]) -> Vec<f64> {
        let n = self.segment_length;
        let segments = samples.len() / n;
        let mut power = vec![0.0; n];
        let mut buffer = vec![Complex64::default(); n];

        for segment in samples.chunks_exact(n) {
            let mean = segment.iter().sum::<Complex64>() / count_to_f64(n);

            for ((b, &s), &w) in buffer.iter_mut().zip(segment).zip(&self.window) {
                *b = (s - mean) * w;
            }

            self.fft.process(&mut buffer);

            for (p, b) in power.iter_mut().zip(&buffer) {
                *p += b.norm_sqr() * self.scale;
            }
        }

        let segments = count_to_f64(segments);

        fftshift(&power).iter().map(|p| p / segments).collect()
    }

    /// Returns the speed and the absolute threshold of one PSD column.
    fn speed(&self, psd: &[f64]) -> (f64, f64) {
        let median = median(psd);
        let peak = first_argmax(psd);
        let normalized: Vec<f64> = psd.iter().map(|p| p / median).collect();

        if normalized[peak] <= self.threshold || normalized[peak].is_nan() {
            return (0.0, median * self.threshold);
        }

        let location = interpolate_peak(&normalized, peak);

        (
            interpolate_linear(&self.velocities, location),
            median * self.threshold,
        )
    }
}

/// Returns the sweeps of one point as complex values.
fn column(frame: &Frame<'_>, point: usize) -> Vec<Complex64> {
    frame
        .sweeps()
        .map(|sweep| Complex64::new(f64::from(sweep[point].re), f64::from(sweep[point].im)))
        .collect()
}

/// Returns the FFT bin frequencies for `n` bins at `fs` hertz, as `numpy.fft.fftfreq`.
fn fft_frequencies(n: usize, fs: f64) -> Vec<f64> {
    let step = 1.0 / (count_to_f64(n) * (1.0 / fs));
    let positive = n.div_ceil(2);

    (0..n)
        .map(|k| {
            if k < positive {
                count_to_f64(k) * step
            } else {
                -(count_to_f64(n - k)) * step
            }
        })
        .collect()
}

/// Moves the zero frequency to the middle, as `numpy.fft.fftshift`.
fn fftshift(values: &[f64]) -> Vec<f64> {
    let mut shifted = values.to_vec();
    shifted.rotate_right(values.len() / 2);
    shifted
}

/// Returns the median, as `numpy.median`: the mean of the two middle values for an even
/// count. NaN for an empty slice.
fn median(values: &[f64]) -> f64 {
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    let middle = sorted.len() / 2;

    match sorted.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => sorted[middle],
        _ => f64::midpoint(sorted[middle - 1], sorted[middle]),
    }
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

/// Returns the fractional location of the peak at `peak`, from a parabola through it and
/// its neighbors. A peak at an end, or on a flat top, keeps its index.
fn interpolate_peak(values: &[f64], peak: usize) -> f64 {
    let (Some(&y1), Some(&y2), Some(&y3)) = (
        peak.checked_sub(1).and_then(|i| values.get(i)),
        values.get(peak),
        values.get(peak + 1),
    ) else {
        return count_to_f64(peak);
    };

    let a = 0.5 * y1 - y2 + 0.5 * y3;
    let b = -0.5 * y1 + 0.5 * y3;

    if a == 0.0 {
        return count_to_f64(peak);
    }

    count_to_f64(peak) + -b / (2.0 * a)
}

/// Returns the value at a fractional index by linear interpolation between neighbors.
fn interpolate_linear(values: &[f64], location: f64) -> f64 {
    let low = usize::try_from(trunc_to_i64(location.floor())).unwrap_or(0);
    let high = usize::try_from(trunc_to_i64(location.ceil())).unwrap_or(0);
    let (Some(&v1), Some(&v2)) = (values.get(low), values.get(high)) else {
        return 0.0;
    };

    v1 + (v2 - v1) * (location - count_to_f64(low))
}

/// Returns the value of largest magnitude: the minimum, unless the maximum is larger in
/// magnitude. 0 for an empty slice.
fn max_magnitude(values: &[f64]) -> f64 {
    let min = values.iter().copied().fold(f64::INFINITY, f64::min);
    let max = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    if values.is_empty() {
        0.0
    } else if max.abs() > min.abs() {
        max
    } else {
        min
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_frequencies_match_numpy() {
        // numpy.fft.fftfreq(5, 1 / 10) = [0, 2, 4, -4, -2]
        assert_eq!(fft_frequencies(5, 10.0), vec![0.0, 2.0, 4.0, -4.0, -2.0]);
        assert_eq!(
            fftshift(&[0.0, 1.0, 2.0, -2.0, -1.0]),
            vec![-2.0, -1.0, 0.0, 1.0, 2.0]
        );
    }

    #[test]
    fn median_of_even_count() {
        assert!((median(&[4.0, 1.0, 3.0, 2.0]) - 2.5).abs() < 1e-12);
    }

    #[test]
    fn max_magnitude_prefers_negative_on_tie() {
        assert!((max_magnitude(&[-2.0, 2.0]) + 2.0).abs() < 1e-12);
        assert!((max_magnitude(&[-1.0, 2.0]) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn processor_rejects_non_positive_threshold() {
        for threshold in [0.0, -1.0, f64::NAN] {
            assert_eq!(
                Processor::new(64, 1000.0, 4, threshold).err(),
                Some(SpeedError::Value)
            );
        }
    }

    #[test]
    fn rejects_zero_or_too_many_bins() {
        for num_bins in [0, u16::MAX / 4 + 1] {
            let config = DetectorConfig {
                num_bins,
                ..DetectorConfig::default()
            };
            assert_eq!(config.sensor_config().unwrap_err(), SpeedError::Value);
        }
        assert_eq!(
            Processor::new(0, 1000.0, 4, 2.0).err(),
            Some(SpeedError::Value)
        );
        assert_eq!(
            Processor::new(1, 1000.0, 4, 2.0).err(),
            Some(SpeedError::Value)
        );
    }

    #[test]
    fn default_sensor_config_is_valid() {
        let config = DetectorConfig::default().sensor_config().unwrap();
        assert_eq!(config.validate(), Ok(()));
        assert_eq!(config.sweeps_per_frame, 200);
        assert_eq!(config.subsweeps[0].profile, Profile::Profile4);
    }
}
