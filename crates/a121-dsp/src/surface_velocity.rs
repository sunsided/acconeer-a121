//! Surface velocity: the speed of a water surface, seen at an angle.
//!
//! Port of `acconeer.exptool.a121.algo.surface_velocity` (Clear BSD, Copyright Acconeer
//! AB).
//!
//! The sensor looks at the surface at an angle, so the flow moves the surface toward or
//! away from it. The processor keeps a time series of the sweeps, and takes a Welch power
//! spectrum per point. The point with the strongest spectrum outside the slow zone is the
//! surface. A one-sided CFAR threshold finds the peaks of its spectrum. Close peaks merge,
//! and the strongest peak outside the slow zone is the velocity. The angle correction
//! turns the radial velocity into the surface velocity. A low-pass filter smooths it, and
//! holds the last velocity for a time when the peaks go away.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Filter[double-buffering filter]
//!     Filter --> Series[time series]
//!     Series --> Welch[Welch PSD per point, low-pass]
//!     Welch --> Point[strongest point]
//!     Point --> Cfar[one-sided CFAR peaks]
//!     Cfar --> Merge[merge close peaks]
//!     Merge --> Velocity[strongest peak, angle correction]
//!     Velocity --> Lp[hold and low-pass]
//! ```

use core::fmt;

use a121::{Frame, IdleState, Prf, Profile, SPARSE_IQ_PPC, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::spectrum::Welch;
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, PERCEIVED_WAVELENGTH_M, count_to_f64, double_buffering_frame_filter,
    find_peaks, max_measurable_distance_m, max_profile_without_direct_leakage, select_prf,
    trunc_to_i64,
};
use crate::prelude::*;

/// Largest velocity difference of peaks that merge, in meters per second.
const MIN_PEAK_VS: f64 = 0.1;

/// Ratio to the filtered velocity below which a new velocity is held back.
const MIN_VELOCITY_RATIO: f64 = 0.8;

/// An error of the surface velocity application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceVelocityError {
    /// The sensor angle is not between 0 and 90 degrees.
    SensorAngle,
    /// The range starts at or before the surface distance, or ends farther than the
    /// lowest PRF measures.
    Range,
    /// The step length is not a divisor or a multiple of 24.
    StepLength,
    /// The sensor config has more than one subsweep, or no sweep rate.
    SensorConfig,
    /// The CFAR sensitivity is not positive, the CFAR window is 0, or the CFAR margin or
    /// the slow zone do not fit into half a Welch segment.
    Cfar,
    /// The time series is shorter than one frame in continuous sweep mode.
    TimeSeriesLength,
    /// The frame has another number of points or sweeps than the config.
    FrameLayout,
}

impl fmt::Display for SurfaceVelocityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::SensorAngle => "sensor angle must be between 0 and 90 degrees",
            Self::Range => "range must start after the surface and end within the lowest PRF",
            Self::StepLength => "step length must be a divisor or multiple of 24",
            Self::SensorConfig => "sensor config needs one subsweep and a sweep rate",
            Self::Cfar => "CFAR sensitivity must be positive and the CFAR must fit the spectrum",
            Self::TimeSeriesLength => "time series must hold at least one frame",
            Self::FrameLayout => "frame has another number of points or sweeps",
        })
    }
}

impl core::error::Error for SurfaceVelocityError {}

/// Configuration of the surface velocity application.
///
/// The defaults are the defaults of the Acconeer surface velocity example app.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Perpendicular distance from the sensor to the water surface, in meters.
    pub surface_distance_m: f64,
    /// Sensor angle, in degrees. 0 is straight down to the surface. Must be between 0 and
    /// 90.
    pub sensor_angle_deg: f64,
    /// Number of points.
    pub num_points: u16,
    /// Step length, in base points. Must be a divisor or a multiple of 24.
    pub step_length: u16,
    /// Profile. `None` selects the highest profile free of direct leakage.
    pub profile: Option<Profile>,
    /// Frame rate, in hertz. `None` measures as fast as possible.
    pub frame_rate: Option<f32>,
    /// Sweep rate, in hertz.
    pub sweep_rate: f32,
    /// Sweeps per frame.
    pub sweeps_per_frame: u16,
    /// HWAAS.
    pub hwaas: u16,
    /// Enables double buffering.
    pub double_buffering: bool,
    /// Enables the continuous sweep mode.
    pub continuous_sweep_mode: bool,
    /// Idle state between frames.
    pub inter_frame_idle_state: IdleState,
    /// Idle state between sweeps.
    pub inter_sweep_idle_state: IdleState,
    /// Number of sweeps in the time series of the continuous sweep mode.
    pub time_series_length: usize,
    /// Coefficient of the low-pass filter of the PSD over frames.
    pub psd_lp_coeff: f64,
    /// Sensitivity of the CFAR threshold. Low values give a high threshold. Must be
    /// positive.
    pub cfar_sensitivity: f64,
    /// Bins next to a bin that the CFAR threshold skips.
    pub cfar_guard: usize,
    /// Bins next to the guard that the CFAR threshold averages. Must be 1 or more.
    pub cfar_win: usize,
    /// Half the number of bins around zero that are the slow zone.
    pub slow_zone: usize,
    /// Coefficient of the low-pass filter of the velocity.
    pub velocity_lp_coeff: f64,
    /// Time without peaks before the velocity falls, in seconds.
    pub max_peak_interval_s: f64,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            surface_distance_m: 1.0,
            sensor_angle_deg: 45.0,
            num_points: 4,
            step_length: 12,
            profile: None,
            frame_rate: None,
            sweep_rate: 3000.0,
            sweeps_per_frame: 128,
            hwaas: 16,
            double_buffering: true,
            continuous_sweep_mode: true,
            inter_frame_idle_state: IdleState::Ready,
            inter_sweep_idle_state: IdleState::Ready,
            time_series_length: 512,
            psd_lp_coeff: 0.75,
            cfar_sensitivity: 0.15,
            cfar_guard: 6,
            cfar_win: 6,
            slow_zone: 3,
            velocity_lp_coeff: 0.98,
            max_peak_interval_s: 4.0,
        }
    }
}

impl AppConfig {
    /// Returns the first and the last point: the points center on the distance along
    /// the sensor axis to the surface.
    fn points(&self) -> (i64, i64) {
        let optimal_distance = self.surface_distance_m / self.sensor_angle_deg.to_radians().cos();
        let optimal_point = (optimal_distance / APPROX_BASE_STEP_LENGTH_M).ceil();
        let offset = (f64::from(self.num_points.saturating_sub(1)) / 2.0).floor()
            * f64::from(self.step_length);
        let start_point = trunc_to_i64((optimal_point - offset).round_ties_even());
        let end_point =
            start_point + (i64::from(self.num_points) - 1) * i64::from(self.step_length);

        (start_point, end_point)
    }

    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`SurfaceVelocityError::SensorAngle`], [`SurfaceVelocityError::StepLength`]
    /// or [`SurfaceVelocityError::Range`].
    pub fn validate(&self) -> Result<(), SurfaceVelocityError> {
        if !(self.sensor_angle_deg > 0.0 && self.sensor_angle_deg < 90.0) {
            return Err(SurfaceVelocityError::SensorAngle);
        }

        let ppc = SPARSE_IQ_PPC;
        let step = self.step_length;

        if step == 0 || !(ppc.is_multiple_of(step) || step.is_multiple_of(ppc)) {
            return Err(SurfaceVelocityError::StepLength);
        }

        let (start_point, end_point) = self.points();
        let in_range = point_m(end_point) <= max_measurable_distance_m(Prf::Prf5_2MHz)
            && point_m(start_point) > self.surface_distance_m;

        if !in_range {
            return Err(SurfaceVelocityError::Range);
        }

        Ok(())
    }

    /// Returns the sensor config.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`], and [`SurfaceVelocityError::Range`]
    /// if no PRF reaches the end of the range.
    pub fn sensor_config(&self) -> Result<SensorConfig, SurfaceVelocityError> {
        self.validate()?;

        let (start_point, end_point) = self.points();
        let profile = self
            .profile
            .unwrap_or_else(|| max_profile_without_direct_leakage(point_m(start_point)));
        let prf = select_prf(point_m(end_point), profile).ok_or(SurfaceVelocityError::Range)?;
        let mut config = SensorConfig {
            sweeps_per_frame: self.sweeps_per_frame,
            frame_rate: self.frame_rate,
            sweep_rate: Some(self.sweep_rate),
            continuous_sweep_mode: self.continuous_sweep_mode,
            double_buffering: self.double_buffering,
            inter_frame_idle_state: self.inter_frame_idle_state,
            inter_sweep_idle_state: self.inter_sweep_idle_state,
            ..SensorConfig::default()
        };

        if let Some(subsweep) = config.subsweeps.first_mut() {
            *subsweep = SubsweepConfig {
                start_point: i32::try_from(start_point).map_err(|_| SurfaceVelocityError::Range)?,
                num_points: self.num_points,
                step_length: self.step_length,
                profile,
                prf,
                hwaas: self.hwaas,
                ..*subsweep
            };
        }

        Ok(config)
    }

    /// Returns the parameters of the processor.
    #[must_use]
    pub fn processor_config(&self) -> ProcessorConfig {
        ProcessorConfig {
            surface_distance_m: self.surface_distance_m,
            time_series_length: self.time_series_length,
            slow_zone: self.slow_zone,
            psd_lp_coeff: self.psd_lp_coeff,
            cfar_guard: self.cfar_guard,
            cfar_win: self.cfar_win,
            cfar_sensitivity: self.cfar_sensitivity,
            velocity_lp_coeff: self.velocity_lp_coeff,
            max_peak_interval_s: self.max_peak_interval_s,
        }
    }
}

/// Returns the distance of a base point, in meters.
fn point_m(point: i64) -> f64 {
    #[expect(
        clippy::cast_precision_loss,
        reason = "point numbers of a sensor config stay far below 2^53, which is exact in f64"
    )]
    let point = point as f64;

    point * APPROX_BASE_STEP_LENGTH_M
}

/// Parameters of the surface velocity processor.
///
/// The defaults are the defaults of the Acconeer processor. The example app filters the
/// velocity harder: [`AppConfig::velocity_lp_coeff`] is 0.98.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Perpendicular distance from the sensor to the water surface, in meters.
    pub surface_distance_m: f64,
    /// Number of sweeps in the time series of the continuous sweep mode. Without it, the
    /// time series is one frame.
    pub time_series_length: usize,
    /// Half the number of bins around zero that are the slow zone.
    pub slow_zone: usize,
    /// Coefficient of the low-pass filter of the PSD over frames.
    pub psd_lp_coeff: f64,
    /// Bins next to a bin that the CFAR threshold skips.
    pub cfar_guard: usize,
    /// Bins next to the guard that the CFAR threshold averages.
    pub cfar_win: usize,
    /// Sensitivity of the CFAR threshold. Must be positive.
    pub cfar_sensitivity: f64,
    /// Coefficient of the low-pass filter of the velocity.
    pub velocity_lp_coeff: f64,
    /// Time without peaks before the velocity falls, in seconds.
    pub max_peak_interval_s: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            surface_distance_m: 1.0,
            time_series_length: 512,
            slow_zone: 3,
            psd_lp_coeff: 0.75,
            cfar_guard: 6,
            cfar_win: 6,
            cfar_sensitivity: 0.15,
            velocity_lp_coeff: 0.95,
            max_peak_interval_s: 4.0,
        }
    }
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// Filtered surface velocity, in meters per second.
    pub estimated_v: f64,
    /// Distance of the point that gives the velocity, in meters.
    pub distance_m: f64,
    /// Velocity spread of the merged peak, in meters per second. 0 in the slow zone or
    /// without a peak.
    pub peak_width: f64,
    /// Surface velocity of each PSD bin, in meters per second, ascending.
    pub vertical_velocities: Vec<f64>,
    /// Filtered PSD of the point.
    pub psd: Vec<f64>,
    /// Bin closest to the velocity of the frame. `None` without a peak.
    pub peak_index: Option<usize>,
    /// CFAR threshold of the PSD.
    pub psd_threshold: Vec<f64>,
}

/// The surface velocity processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Parameters.
    config: ProcessorConfig,
    /// Distance of each point, in meters.
    distances: Vec<f64>,
    /// Sweeps per frame.
    sweeps_per_frame: usize,
    /// Sweeps in the time series.
    time_series_length: usize,
    /// Time series per point, oldest sweep first.
    time_series: Vec<Vec<Complex64>>,
    /// Welch PSD over the time series.
    welch: Welch,
    /// Index of the zero frequency bin.
    middle: usize,
    /// Radial velocity of each bin, in meters per second.
    bin_rad_vs: Vec<f64>,
    /// Frames without a peak that hold the velocity.
    max_peak_interval_n: f64,
    /// Low-pass PSD per point.
    lp_psds: Vec<Vec<f64>>,
    /// Low-pass velocity, in meters per second.
    lp_velocity: f64,
    /// Frames that held the velocity.
    wait_n: u32,
    /// Number of processed frames.
    update_index: usize,
}

impl Processor {
    /// Creates a processor for frames of `sensor_config`.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns [`SurfaceVelocityError::SensorConfig`] for several subsweeps or no sweep
    /// rate, [`SurfaceVelocityError::Range`] for a start at or before the surface,
    /// [`SurfaceVelocityError::TimeSeriesLength`] for a short time series, and
    /// [`SurfaceVelocityError::Cfar`] for an invalid CFAR or slow zone.
    pub fn new(
        sensor_config: &SensorConfig,
        base_step_length_m: f64,
        config: ProcessorConfig,
    ) -> Result<Self, SurfaceVelocityError> {
        let (subsweep, sweep_rate) =
            match (sensor_config.subsweeps.as_slice(), sensor_config.sweep_rate) {
                ([subsweep], Some(rate)) => (subsweep, f64::from(rate)),
                _ => return Err(SurfaceVelocityError::SensorConfig),
            };

        if point_m(i64::from(subsweep.start_point)) <= config.surface_distance_m {
            return Err(SurfaceVelocityError::Range);
        }

        let sweeps_per_frame = usize::from(sensor_config.sweeps_per_frame);
        let time_series_length = time_series_length(sensor_config, &config)?;
        let segment_length = (time_series_length / 4).next_multiple_of(2);
        let middle = segment_length / 2;

        validate_cfar(&config, middle)?;

        let distances = crate::algo::distances_m(sensor_config, base_step_length_m);
        let welch = Welch::new(segment_length, sweep_rate);
        let frame_rate = sensor_config
            .frame_rate
            .map_or(sweep_rate / count_to_f64(sweeps_per_frame), f64::from);

        Ok(Self {
            bin_rad_vs: welch
                .frequencies()
                .iter()
                .map(|f| f * PERCEIVED_WAVELENGTH_M)
                .collect(),
            max_peak_interval_n: config.max_peak_interval_s * frame_rate,
            time_series: vec![vec![Complex64::default(); time_series_length]; distances.len()],
            lp_psds: vec![vec![0.0; segment_length]; distances.len()],
            config,
            distances,
            sweeps_per_frame,
            time_series_length,
            welch,
            middle,
            lp_velocity: 0.0,
            wait_n: 0,
            update_index: 0,
        })
    }

    /// Returns the surface velocity of each bin at the first point, in meters per
    /// second.
    #[must_use]
    pub fn max_bin_vertical_vs(&self) -> Vec<f64> {
        let correction = self.angle_correction(self.distances.first().copied().unwrap_or(1.0));

        self.bin_rad_vs.iter().map(|v| v * correction).collect()
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`SurfaceVelocityError::FrameLayout`] if the frame has another number of
    /// points or sweeps than the config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<ProcessorResult, SurfaceVelocityError> {
        if frame.num_sweeps() != self.sweeps_per_frame || frame.sweep_len() != self.distances.len()
        {
            return Err(SurfaceVelocityError::FrameLayout);
        }

        self.append(frame);
        self.update_psds();

        let point = self.surface_point();
        let distance_m = self.distances[point];
        let psd = self.lp_psds[point].clone();
        let correction = self.angle_correction(distance_m);
        let bin_vs: Vec<f64> = self.bin_rad_vs.iter().map(|v| v * correction).collect();
        let threshold = self.cfar_threshold(&psd);
        let peaks = find_peaks(&psd, &threshold);
        let (velocity, peak_index, peak_width) = self.frame_velocity(&bin_vs, &peaks, &psd);

        self.update_velocity(velocity);

        Ok(ProcessorResult {
            estimated_v: self.lp_velocity,
            distance_m,
            peak_width,
            vertical_velocities: bin_vs,
            psd,
            peak_index,
            psd_threshold: threshold,
        })
    }

    /// Appends the sweeps of a frame to the time series, after the double-buffering
    /// filter.
    ///
    /// The Python tool fails on frames with fewer than 32 sweeps, where the filter does
    /// not apply. This port uses them unfiltered.
    fn append(&mut self, frame: &Frame<'_>) {
        let data = double_buffering_frame_filter(frame).unwrap_or_else(|| frame.data().to_vec());
        let points = self.distances.len();
        let spf = self.sweeps_per_frame;

        for (point, series) in self.time_series.iter_mut().enumerate() {
            series.rotate_left(spf);
            let start = self.time_series_length - spf;

            for (sweep, value) in series[start..].iter_mut().enumerate() {
                let iq = data[sweep * points + point];
                *value = Complex64::new(f64::from(iq.re), f64::from(iq.im));
            }
        }
    }

    /// Updates the low-pass PSD of each point. The first frames that fill the time series
    /// replace it.
    fn update_psds(&mut self) {
        let filling = self.update_index * self.sweeps_per_frame < self.time_series_length;
        let c = self.config.psd_lp_coeff;

        for (series, lp) in self.time_series.iter().zip(&mut self.lp_psds) {
            let psd = self.welch.psd(series);

            if filling {
                lp.clone_from(&psd);
            }

            for (l, p) in lp.iter_mut().zip(psd) {
                *l = *l * c + p * (1.0 - c);
            }
        }
    }

    /// Returns the point with the largest PSD outside the slow zone: the surface.
    fn surface_point(&self) -> usize {
        let slow = self.config.slow_zone;
        let (mut best, mut best_value) = (0, f64::NEG_INFINITY);

        for (point, psd) in self.lp_psds.iter().enumerate() {
            let outside = psd[self.middle + slow..]
                .iter()
                .chain(&psd[..self.middle - slow])
                .copied()
                .fold(f64::NEG_INFINITY, f64::max);

            if outside > best_value {
                (best, best_value) = (point, outside);
            }
        }

        best
    }

    /// Returns the factor from the radial velocity to the surface velocity at a distance.
    fn angle_correction(&self, distance_m: f64) -> f64 {
        1.0 / (self.config.surface_distance_m / distance_m).asin().cos()
    }

    /// Returns the one-sided CFAR threshold of a PSD: the mean of a window on the side
    /// away from zero, plus the smallest PSD value, over the sensitivity.
    fn cfar_threshold(&self, psd: &[f64]) -> Vec<f64> {
        let window = self.config.cfar_win;
        let margin = window + self.config.cfar_guard;
        let len = psd.len();
        let half = self.middle - margin;
        let min = psd.iter().copied().fold(f64::INFINITY, f64::min);
        let filtered: Vec<f64> = psd
            .windows(window)
            .map(|w| w.iter().sum::<f64>() / count_to_f64(window))
            .collect();
        let mut threshold = vec![f64::NAN; len];

        threshold[margin..self.middle].copy_from_slice(&filtered[..half]);
        threshold[self.middle..len - margin].copy_from_slice(&filtered[filtered.len() - half..]);

        let (first, last) = (threshold[margin], threshold[len - margin - 1]);
        threshold[..margin].fill(first);
        threshold[len - margin..].fill(last);

        threshold
            .iter()
            .map(|t| (t + min) / self.config.cfar_sensitivity)
            .collect()
    }

    /// Returns the velocity of the frame, the bin closest to it and the peak width.
    ///
    /// Without a useful peak, the last filtered velocity holds for a time.
    fn frame_velocity(
        &mut self,
        bin_vs: &[f64],
        peaks: &[usize],
        psd: &[f64],
    ) -> (f64, Option<usize>, f64) {
        if peaks.is_empty() {
            let velocity = if self.may_hold() {
                self.wait_n += 1;
                self.lp_velocity
            } else {
                0.0
            };

            return (velocity, None, 0.0);
        }

        let slow_limit = bin_vs[self.middle + self.config.slow_zone];
        let velocities: Vec<f64> = peaks.iter().map(|&i| bin_vs[i]).collect();
        let energies: Vec<f64> = peaks.iter().map(|&i| psd[i]).collect();
        // Only peaks outside the slow zone merge; in the slow zone, each bin counts alone.
        let candidates = if velocities.iter().any(|v| v.abs() > slow_limit) {
            merge_peaks(&velocities, &energies)
        } else {
            velocities
                .iter()
                .zip(&energies)
                .map(|(&velocity, &energy)| Peak {
                    velocity,
                    width: 0.0,
                    energy,
                })
                .collect()
        };
        let Peak {
            mut velocity,
            width,
            ..
        } = strongest_peak(&candidates, slow_limit);
        let peak_index = closest_index(bin_vs, velocity);

        if self.lp_velocity.abs() > 0.0 && velocity / self.lp_velocity < MIN_VELOCITY_RATIO {
            if self.may_hold() {
                velocity = self.lp_velocity;
                self.wait_n += 1;
            }
        } else {
            self.wait_n = 0;
        }

        (velocity, Some(peak_index), width)
    }

    /// Returns `true` while the velocity may still hold without a useful peak.
    fn may_hold(&self) -> bool {
        f64::from(self.wait_n) < self.max_peak_interval_n
    }

    /// Updates the low-pass velocity once more sweeps than the time series holds were
    /// measured, which is one frame after it first fills (exptool's condition).
    fn update_velocity(&mut self, velocity: f64) {
        let sf = self
            .config
            .velocity_lp_coeff
            .min(1.0 - 1.0 / (1.0 + count_to_f64(self.update_index)));

        if self.update_index * self.sweeps_per_frame > self.time_series_length {
            self.lp_velocity = sf * self.lp_velocity + (1.0 - sf) * velocity;
        }

        self.update_index += 1;
    }
}

/// Returns the length of the time series: one frame, or the configured length in the
/// continuous sweep mode.
fn time_series_length(
    sensor_config: &SensorConfig,
    config: &ProcessorConfig,
) -> Result<usize, SurfaceVelocityError> {
    let sweeps_per_frame = usize::from(sensor_config.sweeps_per_frame);

    if !sensor_config.continuous_sweep_mode {
        return Ok(sweeps_per_frame);
    }

    if sweeps_per_frame > config.time_series_length {
        return Err(SurfaceVelocityError::TimeSeriesLength);
    }

    Ok(config.time_series_length)
}

/// Checks that the CFAR and the slow zone fit into half a Welch segment.
fn validate_cfar(config: &ProcessorConfig, middle: usize) -> Result<(), SurfaceVelocityError> {
    let margin = config.cfar_win + config.cfar_guard;
    let valid = config.cfar_sensitivity > 0.0
        && config.cfar_win > 0
        && margin < middle
        && config.slow_zone < middle;

    if valid {
        Ok(())
    } else {
        Err(SurfaceVelocityError::Cfar)
    }
}

/// A spectrum peak, or a group of merged peaks.
#[derive(Debug, Clone, Copy)]
struct Peak {
    /// Mean velocity, in meters per second.
    velocity: f64,
    /// Difference of the largest and the smallest velocity, in meters per second.
    width: f64,
    /// Mean PSD.
    energy: f64,
}

/// Merges the peaks closer than [`MIN_PEAK_VS`] after sorting them by velocity.
fn merge_peaks(velocities: &[f64], energies: &[f64]) -> Vec<Peak> {
    let mut peaks: Vec<(f64, f64)> = velocities
        .iter()
        .copied()
        .zip(energies.iter().copied())
        .collect();
    peaks.sort_by(|a, b| a.0.total_cmp(&b.0));

    let mut groups: Vec<Vec<(f64, f64)>> = Vec::new();

    for peak in peaks {
        match groups.last_mut() {
            Some(group)
                if group
                    .last()
                    .is_some_and(|last| peak.0 - last.0 <= MIN_PEAK_VS) =>
            {
                group.push(peak);
            }
            _ => groups.push(vec![peak]),
        }
    }

    groups
        .iter()
        .map(|group| {
            let n = count_to_f64(group.len());
            let min = group.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max = group.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);

            Peak {
                velocity: group.iter().map(|p| p.0).sum::<f64>() / n,
                width: (max - min).abs(),
                energy: group.iter().map(|p| p.1).sum::<f64>() / n,
            }
        })
        .collect()
}

/// Returns the strongest peak outside the slow zone, else the
/// strongest peak. A zero peak without peaks.
fn strongest_peak(peaks: &[Peak], slow_limit: f64) -> Peak {
    let mut sorted = peaks.to_vec();
    sorted.sort_by(|a, b| a.energy.total_cmp(&b.energy));

    sorted
        .iter()
        .rev()
        .find(|p| p.velocity.abs() >= slow_limit)
        .or_else(|| sorted.last())
        .copied()
        .unwrap_or(Peak {
            velocity: 0.0,
            width: 0.0,
            energy: 0.0,
        })
}

/// Returns the index of the first value closest to `target`.
fn closest_index(values: &[f64], target: f64) -> usize {
    values
        .iter()
        .enumerate()
        .fold((0, f64::INFINITY), |best, (i, v)| {
            let distance = (v - target).abs();
            if distance < best.1 {
                (i, distance)
            } else {
                best
            }
        })
        .0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_is_valid() {
        let config = AppConfig::default();
        let sensor = config.sensor_config().unwrap();
        assert_eq!(sensor.validate(), Ok(()));
        assert!(Processor::new(&sensor, 0.0025, config.processor_config()).is_ok());
    }

    #[test]
    fn close_peaks_merge() {
        let merged = merge_peaks(&[0.5, 0.3, 0.35, 1.0], &[1.0, 2.0, 4.0, 0.5]);
        let velocities: Vec<f64> = merged.iter().map(|p| p.velocity).collect();
        assert_eq!(velocities.len(), 3);
        assert!((velocities[0] - 0.325).abs() < 1e-12);
        assert!((merged[0].energy - 3.0).abs() < 1e-12);
        assert!((strongest_peak(&merged, 0.2).velocity - 0.325).abs() < 1e-12);
    }

    #[test]
    fn rejects_a_range_that_starts_before_the_surface() {
        let config = AppConfig {
            surface_distance_m: 0.5,
            sensor_angle_deg: 30.0,
            num_points: 5,
            step_length: 24,
            ..AppConfig::default()
        };
        assert_eq!(config.validate(), Err(SurfaceVelocityError::Range));
    }

    #[test]
    fn rejects_a_cfar_wider_than_the_spectrum() {
        let config = AppConfig {
            cfar_guard: 200,
            ..AppConfig::default()
        };
        let sensor = config.sensor_config().unwrap();
        assert_eq!(
            Processor::new(&sensor, 0.0025, config.processor_config()).err(),
            Some(SurfaceVelocityError::Cfar)
        );
    }
}
