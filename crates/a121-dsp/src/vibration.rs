//! Vibration: displacement spectrum of one point from its phase over a time series.
//!
//! Port of `acconeer.exptool.a121.algo.vibration` (Clear BSD, Copyright Acconeer AB).
//!
//! The processor measures one point. In continuous sweep mode, it appends the phases of
//! each frame to a time series; in frame mode, the frame is the time series. The
//! spectrum of the unwrapped, zero-mean phase gives the displacement per frequency. A
//! CFAR threshold over the low-pass filtered spectrum gives the peaks. With low
//! frequency enhancement, a loopback subsweep removes the phase drift of the sensor.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Lfe[optional loopback phase correction]
//!     Lfe --> Amp{max amplitude above threshold?}
//!     Amp -- yes --> Db[double-buffering filter, continuous mode]
//!     Db --> Series[unwrapped phase time series]
//!     Series --> Fft[spectrum, displacement in um]
//!     Fft --> Lp[low-pass over frames]
//!     Lp --> Cfar[CFAR threshold, peaks]
//! ```

use core::f64::consts::TAU;
use core::fmt;

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::spectrum::{RealSpectrum, rfft_frequencies};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, PERCEIVED_WAVELENGTH_M, count_to_f64, double_buffering_frame_filter,
    select_prf, unwrap,
};
use crate::prelude::*;

/// Length of the CFAR averaging window, in bins.
const WINDOW_BASE_LENGTH: usize = 10;

/// Half length of the CFAR guard interval, in bins.
const HALF_GUARD_BASE_LENGTH: usize = 5;

/// Bins at each end of the spectrum without a CFAR value.
const CFAR_MARGIN: usize = WINDOW_BASE_LENGTH + HALF_GUARD_BASE_LENGTH;

/// Bins after the margin whose slope extends the threshold head.
const HEAD_SLOPE_CALCULATION_WIDTH: usize = 3;

/// Factor of the head slope.
const HEAD_SLOPE_MULTIPLIER: f64 = 2.0;

/// Bins before the margin whose mean extends the threshold tail.
const TAIL_MEAN_CALCULATION_WIDTH: usize = 10;

/// Smallest number of spectrum bins for the CFAR threshold and its extension.
const MIN_BINS: usize = 2 * CFAR_MARGIN + TAIL_MEAN_CALCULATION_WIDTH;

/// Largest number of reported peaks.
const MAX_REPORTED_PEAKS: usize = 30;

/// Micrometers per meter.
const M_TO_UM: f64 = 1e6;

/// An error of the vibration application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VibrationError {
    /// The sweep rate is not set, not positive or not finite.
    SweepRate,
    /// The time series is shorter than the sweeps per frame, or has fewer than 80 sweeps.
    TimeSeriesLength,
    /// A subsweep has more than 1 point, or the config has more than 2 subsweeps.
    Subsweeps,
    /// Low frequency enhancement needs a loopback subsweep first and a measured subsweep
    /// second. Two subsweeps need low frequency enhancement.
    LowFrequencyEnhancement,
    /// Continuous sweep mode needs double buffering.
    DoubleBuffering,
    /// No PRF reaches the measured point.
    NoPrf,
    /// The frame has no sweeps, or another number of points than the config.
    FrameLayout,
}

impl fmt::Display for VibrationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::SweepRate => "sweep rate must be set, positive and finite",
            Self::TimeSeriesLength => {
                "time series must be at least the sweeps per frame and at least 80"
            }
            Self::Subsweeps => "config must have 1 or 2 subsweeps of 1 point",
            Self::LowFrequencyEnhancement => {
                "low frequency enhancement needs a loopback subsweep, then a measured subsweep"
            }
            Self::DoubleBuffering => "continuous sweep mode needs double buffering",
            Self::NoPrf => "no PRF reaches the measured point",
            Self::FrameLayout => "frame has no sweeps or another number of points",
        })
    }
}

impl core::error::Error for VibrationError {}

/// How the processor reports a displacement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ReportedDisplacement {
    /// The amplitude of the vibration.
    #[default]
    Amplitude,
    /// The peak-to-peak displacement: twice the amplitude.
    PeakToPeak,
}

/// Configuration of the vibration processor.
///
/// The defaults are the defaults of the Acconeer vibration processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Length of the time series and of the FFT, in sweeps. A power of 2 is fastest.
    pub time_series_length: usize,
    /// Coefficient of the low-pass filter of the spectrum. Higher values filter more.
    pub lp_coeff: f64,
    /// Margin of the CFAR threshold, in micrometers.
    pub threshold_margin: f64,
    /// Smallest amplitude for a vibration estimate.
    pub amplitude_threshold: f64,
    /// How the processor reports a displacement.
    pub reported_displacement_mode: ReportedDisplacement,
    /// Corrects the phase with a loopback subsweep. Improves low frequencies.
    pub low_frequency_enhancement: bool,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            time_series_length: 1024,
            lp_coeff: 0.95,
            threshold_margin: 10.0,
            amplitude_threshold: 100.0,
            reported_displacement_mode: ReportedDisplacement::Amplitude,
            low_frequency_enhancement: false,
        }
    }
}

/// Configuration of the vibration application: the measured point, the sensor settings
/// and the processor.
///
/// The defaults are the defaults of the Acconeer vibration example application. Its
/// frame rate setting is not here: the example application does not use it.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Measured point, in base points.
    pub measured_point: i32,
    /// Profile of the measured point.
    pub profile: Profile,
    /// Sweep rate, in hertz.
    pub sweep_rate: f32,
    /// Sweeps per frame.
    pub sweeps_per_frame: u16,
    /// HWAAS of the measured point.
    pub hwaas: u16,
    /// Enables double buffering.
    pub double_buffering: bool,
    /// Enables continuous sweep mode. Needs double buffering.
    pub continuous_sweep_mode: bool,
    /// Idle state between frames.
    pub inter_frame_idle_state: IdleState,
    /// Idle state between sweeps.
    pub inter_sweep_idle_state: IdleState,
    /// Configuration of the processor.
    pub processor: ProcessorConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            measured_point: 80,
            profile: Profile::Profile3,
            sweep_rate: 3000.0,
            sweeps_per_frame: 128,
            hwaas: 16,
            double_buffering: true,
            continuous_sweep_mode: true,
            inter_frame_idle_state: IdleState::Ready,
            inter_sweep_idle_state: IdleState::Ready,
            processor: ProcessorConfig::default(),
        }
    }
}

impl AppConfig {
    /// Returns the preset for low frequencies: continuous sweep mode at 200 Hz with low
    /// frequency enhancement.
    #[must_use]
    pub fn low_frequency() -> Self {
        Self {
            continuous_sweep_mode: true,
            double_buffering: true,
            sweeps_per_frame: 20,
            sweep_rate: 200.0,
            processor: ProcessorConfig {
                low_frequency_enhancement: true,
                lp_coeff: 0.8,
                ..ProcessorConfig::default()
            },
            ..Self::default()
        }
    }

    /// Returns the preset for high frequencies: frame mode with 1024 sweeps at 10 kHz.
    #[must_use]
    pub fn high_frequency() -> Self {
        Self {
            continuous_sweep_mode: false,
            double_buffering: false,
            sweeps_per_frame: 1024,
            sweep_rate: 10000.0,
            processor: ProcessorConfig {
                low_frequency_enhancement: false,
                lp_coeff: 0.5,
                ..ProcessorConfig::default()
            },
            ..Self::default()
        }
    }

    /// Returns the sensor config of the application.
    ///
    /// With low frequency enhancement, a loopback subsweep comes before the measured
    /// point.
    ///
    /// # Errors
    ///
    /// Returns [`VibrationError::NoPrf`] if no PRF reaches the measured point.
    pub fn sensor_config(&self) -> Result<SensorConfig, VibrationError> {
        let measured_m = f64::from(self.measured_point) * APPROX_BASE_STEP_LENGTH_M;
        let measure = SubsweepConfig {
            start_point: self.measured_point,
            num_points: 1,
            profile: self.profile,
            hwaas: self.hwaas,
            prf: select_prf(measured_m, self.profile).ok_or(VibrationError::NoPrf)?,
            receiver_gain: 10,
            ..SubsweepConfig::default()
        };
        let mut config = SensorConfig {
            sweeps_per_frame: self.sweeps_per_frame,
            sweep_rate: Some(self.sweep_rate),
            continuous_sweep_mode: self.continuous_sweep_mode,
            double_buffering: self.double_buffering,
            inter_frame_idle_state: self.inter_frame_idle_state,
            inter_sweep_idle_state: self.inter_sweep_idle_state,
            ..SensorConfig::default()
        };
        config.subsweeps.clear();

        if self.processor.low_frequency_enhancement {
            let loopback = SubsweepConfig {
                profile: Profile::Profile5,
                enable_loopback: true,
                hwaas: 8,
                start_point: 0,
                num_points: 1,
                prf: select_prf(0.0, self.profile).ok_or(VibrationError::NoPrf)?,
                receiver_gain: 10,
                ..SubsweepConfig::default()
            };
            push_subsweep(&mut config, loopback);
        }

        push_subsweep(&mut config, measure);

        Ok(config)
    }
}

/// Appends a subsweep. The config has room: it holds at most 2 subsweeps here.
fn push_subsweep(config: &mut SensorConfig, subsweep: SubsweepConfig) {
    config
        .subsweeps
        .push(subsweep)
        .expect("a sensor config holds 4 subsweeps, this one at most 2");
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
pub struct VibrationResult {
    /// Largest amplitude in the frame. Below the amplitude threshold, the processor
    /// skips the frame and the optional fields are `None`.
    pub max_sweep_amplitude: f64,
    /// Low-pass filtered displacement per [`Processor::frequencies`] bin, in
    /// micrometers.
    pub lp_displacements: Option<Vec<f64>>,
    /// Displacements of the peaks above the threshold, in micrometers, descending. At
    /// most 30.
    pub peak_displacements: Vec<f64>,
    /// Frequencies of the peaks, in hertz, in the order of the displacements.
    pub peak_frequencies: Vec<f64>,
    /// Root mean square of the zero-mean time series, in micrometers.
    pub time_series_std: Option<f64>,
    /// The zero-mean time series, in micrometers, oldest first.
    pub zm_time_series: Option<Vec<f64>>,
    /// The CFAR threshold per frequency bin, in micrometers.
    pub lp_displacements_threshold: Option<Vec<f64>>,
}

/// The vibration processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Configuration.
    config: ProcessorConfig,
    /// Continuous sweep mode with double buffering: the time series spans frames.
    continuous: bool,
    /// Sweeps per frame.
    sweeps_per_frame: usize,
    /// Points per sweep: 1, or 2 with low frequency enhancement.
    sweep_len: usize,
    /// Factor from spectrum magnitude to phase amplitude, in radians.
    psd_to_radians: f64,
    /// Frequency of each spectrum bin without 0 Hz, in hertz.
    frequencies: Vec<f64>,
    /// FFT of the time series.
    spectrum: RealSpectrum,
    /// The phase time series, in radians.
    time_series: Vec<f64>,
    /// Low-pass filtered displacements. `None` until the first frame above the
    /// amplitude threshold.
    lp_displacements: Option<Vec<f64>>,
}

impl Processor {
    /// Creates a processor for a sensor config.
    ///
    /// # Errors
    ///
    /// Returns [`VibrationError::SweepRate`], [`VibrationError::TimeSeriesLength`],
    /// [`VibrationError::Subsweeps`], [`VibrationError::LowFrequencyEnhancement`] and
    /// [`VibrationError::DoubleBuffering`] for the config rules of the Python tool.
    pub fn new(
        sensor_config: &SensorConfig,
        config: ProcessorConfig,
    ) -> Result<Self, VibrationError> {
        let sweep_rate = sensor_config
            .sweep_rate
            .filter(|rate| rate.is_finite() && *rate > 0.0)
            .ok_or(VibrationError::SweepRate)?;
        let sweeps_per_frame = usize::from(sensor_config.sweeps_per_frame);
        validate(sensor_config, &config)?;

        let continuous = sensor_config.double_buffering && sensor_config.continuous_sweep_mode;
        let length = config.time_series_length;
        let psd_to_radians = 2.0 / count_to_f64(if continuous { length } else { sweeps_per_frame });

        Ok(Self {
            config,
            continuous,
            sweeps_per_frame,
            sweep_len: sensor_config.subsweeps.len(),
            psd_to_radians,
            frequencies: rfft_frequencies(length, f64::from(sweep_rate)).split_off(1),
            spectrum: RealSpectrum::new(length),
            time_series: vec![0.0; length],
            lp_displacements: None,
        })
    }

    /// Returns the frequency of each displacement bin, in hertz. 0 Hz is not a bin.
    #[must_use]
    pub fn frequencies(&self) -> &[f64] {
        &self.frequencies
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`VibrationError::FrameLayout`] if the frame has another number of sweeps
    /// or points than the config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<VibrationResult, VibrationError> {
        if frame.num_sweeps() != self.sweeps_per_frame || frame.sweep_len() != self.sweep_len {
            return Err(VibrationError::FrameLayout);
        }

        let samples = self.samples(frame);
        let max_sweep_amplitude = samples
            .iter()
            .map(|z| z.norm())
            .fold(f64::NEG_INFINITY, f64::max);

        if max_sweep_amplitude < self.config.amplitude_threshold {
            self.lp_displacements = None;
            return Ok(VibrationResult {
                max_sweep_amplitude,
                lp_displacements: None,
                peak_displacements: Vec::new(),
                peak_frequencies: Vec::new(),
                time_series_std: None,
                zm_time_series: None,
                lp_displacements_threshold: None,
            });
        }

        self.update_time_series(&samples);
        let zm_time_series = zero_mean(&self.time_series);
        let lp = self.update_displacements(&zm_time_series);
        let threshold = extend_cfar_threshold(cfar_threshold(&lp, self.config.threshold_margin));
        let (peak_displacements, peak_frequencies) = self.peaks(&lp, &threshold);
        let zm_um: Vec<f64> = zm_time_series.iter().map(|v| v * radians_to_um()).collect();
        let rms = (zm_um.iter().map(|v| v * v).sum::<f64>() / count_to_f64(zm_um.len())).sqrt();

        Ok(VibrationResult {
            max_sweep_amplitude,
            lp_displacements: Some(lp),
            peak_displacements,
            peak_frequencies,
            time_series_std: Some(rms),
            zm_time_series: Some(zm_um),
            lp_displacements_threshold: Some(threshold),
        })
    }

    /// Returns the measured value of each sweep, phase corrected by the loopback with low
    /// frequency enhancement.
    fn samples(&self, frame: &Frame<'_>) -> Vec<Complex64> {
        frame
            .sweeps()
            .map(|sweep| {
                if self.config.low_frequency_enhancement {
                    let loopback = to_complex(sweep[0]);
                    to_complex(sweep[1]) * Complex64::from_polar(1.0, -loopback.arg())
                } else {
                    to_complex(sweep[0])
                }
            })
            .collect()
    }

    /// Adds the phases of a frame to the time series (continuous mode) or replaces it.
    fn update_time_series(&mut self, samples: &[Complex64]) {
        if !self.continuous {
            self.time_series = samples.iter().map(|z| z.arg()).collect();
            unwrap(&mut self.time_series);
            return;
        }

        let rounded: Vec<Iq> = samples.iter().map(|&z| round_to_iq(z)).collect();
        let frame = Frame::new(&rounded, 1).expect("a column of 1 point per sweep is a frame");
        let filtered = double_buffering_frame_filter(&frame);
        let phases = filtered.map_or_else(
            || samples.iter().map(|z| z.arg()).collect::<Vec<_>>(),
            |iq| iq.iter().map(|&v| to_complex(v).arg()).collect(),
        );

        self.time_series.rotate_left(phases.len());
        let start = self.time_series.len() - phases.len();
        self.time_series[start..].copy_from_slice(&phases);
        unwrap(&mut self.time_series);
    }

    /// Updates the low-pass displacements from the spectrum of the zero-mean time series
    /// and returns them.
    fn update_displacements(&mut self, zm_time_series: &[f64]) -> Vec<f64> {
        let factor = match self.config.reported_displacement_mode {
            ReportedDisplacement::Amplitude => 1.0,
            ReportedDisplacement::PeakToPeak => 2.0,
        };
        let displacements: Vec<f64> = self
            .spectrum
            .magnitudes(zm_time_series.iter().copied())
            .iter()
            .skip(1)
            .map(|m| m * self.psd_to_radians * radians_to_um() * factor)
            .collect();
        let c = self.config.lp_coeff;
        let lp = match self.lp_displacements.take() {
            None => displacements,
            Some(lp) => lp
                .iter()
                .zip(&displacements)
                .map(|(l, d)| l * c + d * (1.0 - c))
                .collect(),
        };
        self.lp_displacements = Some(lp.clone());

        lp
    }

    /// Returns the displacements and frequencies above the threshold, largest first.
    /// The first bin is never a peak.
    fn peaks(&self, lp: &[f64], threshold: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let mut peaks: Vec<(f64, f64)> = lp
            .iter()
            .zip(threshold)
            .zip(&self.frequencies)
            .skip(1)
            .filter(|((d, t), _)| *t < *d)
            .map(|((&d, _), &f)| (d, f))
            .collect();
        peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
        peaks.truncate(MAX_REPORTED_PEAKS);

        peaks.into_iter().unzip()
    }
}

/// Checks the sensor and processor config.
fn validate(sensor_config: &SensorConfig, config: &ProcessorConfig) -> Result<(), VibrationError> {
    let subsweeps = &sensor_config.subsweeps;
    let length = config.time_series_length;

    if length < usize::from(sensor_config.sweeps_per_frame) || length / 2 < MIN_BINS {
        return Err(VibrationError::TimeSeriesLength);
    }

    if subsweeps.len() > 2 || subsweeps.iter().any(|s| s.num_points != 1) {
        return Err(VibrationError::Subsweeps);
    }

    let lfe_layout =
        subsweeps.len() == 2 && subsweeps[0].enable_loopback && !subsweeps[1].enable_loopback;

    if (subsweeps.len() == 2 || config.low_frequency_enhancement)
        && !(config.low_frequency_enhancement && lfe_layout)
    {
        return Err(VibrationError::LowFrequencyEnhancement);
    }

    if sensor_config.continuous_sweep_mode && !sensor_config.double_buffering {
        return Err(VibrationError::DoubleBuffering);
    }

    Ok(())
}

/// Returns the factor from phase in radians to displacement in micrometers.
fn radians_to_um() -> f64 {
    PERCEIVED_WAVELENGTH_M * M_TO_UM / TAU
}

/// Converts an IQ point to `Complex64`.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

/// Rounds a complex value to an IQ point, half to even, as `numpy.round` and the cast to
/// `int16`. Values out of range saturate.
#[expect(
    clippy::cast_possible_truncation,
    reason = "the values are rounded; `as` saturates the rare values outside i16"
)]
fn round_to_iq(z: Complex64) -> Iq {
    Iq::new(z.re.round_ties_even() as i16, z.im.round_ties_even() as i16)
}

/// Returns the values minus their mean.
fn zero_mean(values: &[f64]) -> Vec<f64> {
    let mean = values.iter().sum::<f64>() / count_to_f64(values.len());

    values.iter().map(|v| v - mean).collect()
}

/// Returns the CFAR threshold: the mean of two windows on each side of a guard interval,
/// plus the margin. The [`CFAR_MARGIN`] bins at each end are NaN.
///
/// `psd` has [`MIN_BINS`] values or more.
fn cfar_threshold(psd: &[f64], margin: f64) -> Vec<f64> {
    let n = psd.len();
    let window = count_to_f64(WINDOW_BASE_LENGTH);
    let filtered: Vec<f64> = psd
        .windows(WINDOW_BASE_LENGTH)
        .map(|w| w.iter().sum::<f64>() / window)
        .collect();
    let valid = n - 2 * CFAR_MARGIN;
    let offset = filtered.len() - valid;
    let mut threshold = vec![f64::NAN; n];

    for (i, t) in threshold[CFAR_MARGIN..n - CFAR_MARGIN]
        .iter_mut()
        .enumerate()
    {
        *t = f64::midpoint(filtered[i], filtered[i + offset]) + margin;
    }

    threshold
}

/// Fills the ends of the CFAR threshold: the head by a linear extrapolation of the first
/// values, the tail by the mean of the last values.
fn extend_cfar_threshold(mut threshold: Vec<f64>) -> Vec<f64> {
    let n = threshold.len();
    let head = &threshold[CFAR_MARGIN..CFAR_MARGIN + HEAD_SLOPE_CALCULATION_WIDTH];
    let steps = count_to_f64(HEAD_SLOPE_CALCULATION_WIDTH - 1);
    let mean_slope =
        head.windows(2).map(|w| w[1] - w[0]).sum::<f64>() / steps * HEAD_SLOPE_MULTIPLIER;
    let base_offset = threshold[CFAR_MARGIN];

    for (i, t) in threshold[..CFAR_MARGIN].iter_mut().enumerate() {
        *t = base_offset + mean_slope * (count_to_f64(i) - count_to_f64(CFAR_MARGIN));
    }

    let tail = &threshold[n - CFAR_MARGIN - TAIL_MEAN_CALCULATION_WIDTH..n - CFAR_MARGIN];
    let tail_mean = tail.iter().sum::<f64>() / count_to_f64(TAIL_MEAN_CALCULATION_WIDTH);
    threshold[n - CFAR_MARGIN..].fill(tail_mean);

    threshold
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preset_sensor_configs_are_valid() {
        for app in [
            AppConfig::default(),
            AppConfig::low_frequency(),
            AppConfig::high_frequency(),
        ] {
            let sensor = app.sensor_config().unwrap();
            assert_eq!(sensor.validate(), Ok(()), "{app:?}");
            assert!(Processor::new(&sensor, app.processor).is_ok(), "{app:?}");
        }
    }

    #[test]
    fn cfar_threshold_of_a_constant() {
        let threshold = extend_cfar_threshold(cfar_threshold(&[2.0; 64], 1.0));
        assert!(threshold.iter().all(|t| (t - 3.0).abs() < 1e-12));
    }

    #[test]
    fn rejects_enhancement_with_one_subsweep() {
        let mut sensor = AppConfig::default().sensor_config().unwrap();
        sensor.subsweeps.truncate(1);
        assert_eq!(sensor.subsweeps.len(), 1);
        let config = ProcessorConfig {
            low_frequency_enhancement: true,
            ..ProcessorConfig::default()
        };
        assert_eq!(
            Processor::new(&sensor, config).err(),
            Some(VibrationError::LowFrequencyEnhancement)
        );
    }

    #[test]
    fn rejects_two_subsweeps_without_enhancement() {
        let mut app = AppConfig::low_frequency();
        let sensor = app.sensor_config().unwrap();
        app.processor.low_frequency_enhancement = false;
        assert_eq!(
            Processor::new(&sensor, app.processor).err(),
            Some(VibrationError::LowFrequencyEnhancement)
        );
    }
}
