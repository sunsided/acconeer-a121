//! The obstacle processor: range-Doppler maps per subsweep, peaks above the threshold,
//! merging, sorting and Kalman tracking.
//!
//! Port of `acconeer.exptool.a121.algo.obstacle._processors` (Clear BSD, Copyright
//! Acconeer AB).

use core::cmp::Ordering;
use core::fmt;
use core::ops::Range;

use a121::{Frame, Iq, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use super::kalman::Tracker;
use super::{ObstacleError, SensorContext};
use crate::algo::strength::StrengthParams;
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, DistanceFilter, PERCEIVED_WAVELENGTH_M, PeakSortingMethod,
    ReflectorShape, amplitude_to_strength, count_to_f64, distance_filter_edge_margin,
    distance_offset_m, envelope_fwhm_m, temperature_adjustment_factors, trunc_to_i64,
};
use crate::fft::Fft;
use crate::prelude::*;

/// Factor of the temperature low-pass filter: `1 - exp(-0.95)` is the weight of the old
/// value.
const TEMPERATURE_FILTER_CONSTANT: f64 = 0.95;

/// Distance, in meters, within which targets of two subsweeps merge.
const MERGE_DISTANCE_M: f64 = 0.05;

/// Speed, in meters per second, within which targets of two subsweeps merge.
const MERGE_SPEED_MPS: f64 = 0.05;

/// Width of the removed reflector, in envelope widths.
const MARGIN_FACTOR: f64 = 2.0;

/// Avoids a division by zero in the range peak interpolation of a flat peak.
const SMALL_NUMBER: f64 = 1e-10;

/// Parameters of the obstacle processor.
///
/// The defaults are the defaults of the Acconeer processor. The detector uses its own
/// values, see [`super::DetectorConfig`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Number of noise deviations in the threshold.
    pub num_std_threshold: f64,
    /// Number of background means in the threshold of speed 0.
    pub num_mean_threshold: f64,
    /// Order of the targets.
    pub peak_sorting_method: PeakSortingMethod,
    /// Largest robot speed, in meters per second. Scales the target association.
    pub max_robot_speed: f64,
    /// Time that a Kalman filter continues without a measurement, in seconds.
    pub dead_reckoning_duration_s: f64,
    /// Sensitivity of the Kalman filters, 0 to 1.
    pub sensitivity: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            num_std_threshold: 5.0,
            num_mean_threshold: 2.0,
            peak_sorting_method: PeakSortingMethod::Strongest,
            max_robot_speed: 0.5,
            dead_reckoning_duration_s: 0.5,
            sensitivity: 0.5,
        }
    }
}

/// One object: distance, radial speed and strength.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Target {
    /// Distance, in meters.
    pub distance_m: f64,
    /// Radial speed, in meters per second. Negative toward the sensor.
    pub velocity_mps: f64,
    /// Reflector strength, in dB.
    pub strength_db: f64,
}

/// The maps of one subsweep, for display.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SubsweepMaps {
    /// Amplitude of the range-Doppler map, speed-major (sweeps × `points`). Speed bin 0
    /// first, in FFT order.
    pub fft_map: Vec<f64>,
    /// Threshold of each cell of `fft_map`.
    pub fft_map_threshold: Vec<f64>,
    /// Distance of each column, in meters, without the offset.
    pub r: Vec<f64>,
    /// Number of columns: the points after the depth filter.
    pub points: usize,
}

/// Output of the obstacle processor for one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// The targets in the configured order, with the distance and speed of a Kalman
    /// filter.
    ///
    /// As in the Python tool, target `i` gets the state of Kalman filter `i`, which is not
    /// always the filter that the target updated. The list has as many targets as the
    /// shorter of the two lists.
    pub targets: Vec<Target>,
    /// Speed resolution of the FFT, in meters per second, as the Python tool reports it:
    /// half the speed step of the targets.
    pub dv: f64,
    /// The maps of each subsweep.
    pub subsweeps: Vec<SubsweepMaps>,
}

/// The points of one subsweep and its depth filter.
#[derive(Debug, Clone)]
pub(super) struct Geometry {
    /// Points of the subsweep in a sweep.
    range: Range<usize>,
    /// Matched low-pass filter along the distance.
    filter: DistanceFilter,
    /// Points that the filter removes at each end.
    margin: usize,
    /// The subsweep.
    subsweep: SubsweepConfig,
}

impl Geometry {
    /// Returns the geometry of each subsweep of a sensor config.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::Filter`] if a step is too long for the filter, or a
    /// subsweep has too few points.
    pub(super) fn of(config: &SensorConfig) -> Result<Vec<Self>, ObstacleError> {
        let mut offset = 0;

        config
            .subsweeps
            .iter()
            .map(|subsweep| {
                let points = usize::from(subsweep.num_points);
                let geometry = Self::new(*subsweep, offset..offset + points)?;
                offset += points;
                Ok(geometry)
            })
            .collect()
    }

    /// Returns the geometry of one subsweep at `range` of the sweep.
    fn new(subsweep: SubsweepConfig, range: Range<usize>) -> Result<Self, ObstacleError> {
        let filter = DistanceFilter::new(subsweep.profile, subsweep.step_length, false)
            .ok_or(ObstacleError::Filter)?;
        let margin = distance_filter_edge_margin(subsweep.profile, subsweep.step_length);
        let enough_points = range.len() > 2 * margin && range.len() > FILTFILT_MIN_POINTS;

        if margin == 0 || !enough_points {
            return Err(ObstacleError::Filter);
        }

        let geometry = Self {
            range,
            filter,
            margin,
            subsweep,
        };

        // A zero width needs a quotient below 1, where the filter fails above. The check
        // keeps the max depth filter and the reflector removal safe without that proof.
        if geometry.fwhm_points() == 0 {
            return Err(ObstacleError::Filter);
        }

        Ok(geometry)
    }

    /// Returns the number of points after the depth filter.
    pub(super) fn points(&self) -> usize {
        self.range.len() - 2 * self.margin
    }

    /// Returns the points of one sweep of the subsweep, filtered along the distance and
    /// without the margins.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::FrameLayout`] if the sweep is too short.
    pub(super) fn depth_filtered(&self, sweep: &[Iq]) -> Result<Vec<Complex64>, ObstacleError> {
        let points: Vec<Complex64> = sweep
            .get(self.range.clone())
            .ok_or(ObstacleError::FrameLayout)?
            .iter()
            .map(|iq| Complex64::new(f64::from(iq.re), f64::from(iq.im)))
            .collect();
        let filtered = self
            .filter
            .filtfilt(&points)
            .ok_or(ObstacleError::FrameLayout)?;

        Ok(filtered[self.margin..filtered.len() - self.margin].to_vec())
    }

    /// Returns the envelope width in points, truncated as the Python tool does.
    ///
    /// Exptool truncates this quotient with plain `int()` (obstacle/_processors.py lines
    /// 162-164 and 251, `apply_max_depth_filter` lines 540-542). Only the filter margin
    /// rounds to 16 digits first (`get_distance_filter_edge_margin`). For all profiles and
    /// valid step lengths the two values agree. They could only differ for a quotient just
    /// below an integer n >= 1. For n = 1 the cutoff is above 1 and the filter fails, so
    /// the width is never 0 for a valid geometry. [`Geometry::new`] also checks this.
    pub(super) fn fwhm_points(&self) -> usize {
        let step_m = APPROX_BASE_STEP_LENGTH_M * f64::from(self.subsweep.step_length);

        usize::try_from(trunc_to_i64(
            envelope_fwhm_m(self.subsweep.profile) / step_m,
        ))
        .unwrap_or(0)
    }

    /// Returns the distance of a fractional point index after the margin, in meters,
    /// without the offset.
    fn distance_m(&self, index: f64) -> f64 {
        let step = f64::from(self.subsweep.step_length);
        let margin = count_to_f64(self.margin);

        APPROX_BASE_STEP_LENGTH_M
            * (f64::from(self.subsweep.start_point) + margin * step + step * index)
    }

    /// Returns the profile of the subsweep.
    fn profile(&self) -> Profile {
        self.subsweep.profile
    }
}

/// Fewest points that the zero-phase filter takes: more than its padding of 6.
const FILTFILT_MIN_POINTS: usize = 6;

/// The processor of one subsweep: the range-Doppler map and its peaks.
#[derive(Debug, Clone)]
struct SubsweepProcessor {
    /// Points and depth filter.
    geometry: Geometry,
    /// Background amplitude per point, after the max filter.
    mean_sweep: Vec<f64>,
    /// Noise deviation per point.
    std_sweep: Vec<f64>,
    /// Distance offset from the loopback calibration, in meters.
    offset_m: f64,
    /// Speed step of one FFT bin, in meters per second.
    dv: f64,
    /// Width of the removed reflector, in points.
    fwhm_points: usize,
    /// Distance of each column, in meters.
    r: Vec<f64>,
}

/// Output of one subsweep for one frame.
#[derive(Debug, Clone)]
struct SubsweepOutput {
    /// The peaks above the threshold.
    targets: Vec<Target>,
    /// The maps for display.
    maps: SubsweepMaps,
}

/// The range-Doppler map of one frame, speed-major.
#[derive(Debug, Clone)]
struct DopplerMap {
    /// Complex FFT over the sweeps, speed-major.
    fft: Vec<Complex64>,
    /// Number of speed bins: the sweeps per frame.
    bins: usize,
    /// Number of columns: the points after the depth filter.
    points: usize,
}

impl DopplerMap {
    /// Returns the column `point` of the complex map, all speed bins.
    fn column(&self, point: usize) -> Vec<Complex64> {
        (0..self.bins)
            .map(|bin| self.fft[bin * self.points + point])
            .collect()
    }
}

impl SubsweepProcessor {
    /// Creates the processor of one subsweep.
    fn new(
        geometry: Geometry,
        mean_sweep: Vec<f64>,
        std_sweep: Vec<f64>,
        context: &SensorContext,
        dv: f64,
    ) -> Self {
        let offset_m = distance_offset_m(
            Some(context.loopback_peak_location_m),
            geometry.profile(),
            Some(context.reference_temperature),
        );
        let r = (0..geometry.points())
            .map(|i| geometry.distance_m(count_to_f64(i)))
            .collect();

        Self {
            fwhm_points: geometry.fwhm_points(),
            geometry,
            mean_sweep,
            std_sweep,
            offset_m,
            dv,
            r,
        }
    }

    /// Processes the sweeps of one frame at the filtered sensor temperature.
    fn process(
        &self,
        frame: &Frame<'_>,
        fft: &Fft<f64>,
        config: &ProcessorConfig,
        reference_temperature: f64,
        temperature: f64,
    ) -> Result<SubsweepOutput, ObstacleError> {
        let map = self.doppler_map(frame, fft)?;
        let threshold = self.threshold(map.bins, config, reference_temperature, temperature);
        let mut amplitudes: Vec<f64> = map.fft.iter().map(|v| v.norm()).collect();
        let fft_map = amplitudes.clone();
        let targets = self.find_targets(&map, &mut amplitudes, &threshold);

        Ok(SubsweepOutput {
            targets,
            maps: SubsweepMaps {
                fft_map,
                fft_map_threshold: threshold,
                r: self.r.clone(),
                points: map.points,
            },
        })
    }

    /// Returns the depth-filtered FFT over the sweeps of each point.
    fn doppler_map(&self, frame: &Frame<'_>, fft: &Fft<f64>) -> Result<DopplerMap, ObstacleError> {
        let points = self.geometry.points();
        let bins = frame.num_sweeps();
        let mut map = vec![Complex64::default(); bins * points];

        for (bin, sweep) in frame.sweeps().enumerate() {
            let filtered = self.geometry.depth_filtered(sweep)?;
            map[bin * points..(bin + 1) * points].copy_from_slice(&filtered);
        }

        let mut column = vec![Complex64::default(); bins];

        for point in 0..points {
            for (bin, value) in column.iter_mut().enumerate() {
                *value = map[bin * points + point];
            }

            fft.process(&mut column);

            for (bin, value) in column.iter().enumerate() {
                map[bin * points + point] = *value;
            }
        }

        Ok(DopplerMap {
            fft: map,
            bins,
            points,
        })
    }

    /// Returns the threshold of each map cell: the noise on all speeds, plus the
    /// background on speed 0, both compensated for the temperature.
    fn threshold(
        &self,
        bins: usize,
        config: &ProcessorConfig,
        reference_temperature: f64,
        temperature: f64,
    ) -> Vec<f64> {
        let (signal, noise) = temperature_adjustment_factors(
            reference_temperature,
            temperature,
            self.geometry.profile(),
        );
        let signal = 1.0 / signal;
        let spf = count_to_f64(bins);
        let noise_row: Vec<f64> = self
            .std_sweep
            .iter()
            .map(|std| noise * config.num_std_threshold * std * spf.sqrt())
            .collect();
        let mut threshold = noise_row.repeat(bins);

        for (value, mean) in threshold.iter_mut().zip(&self.mean_sweep) {
            *value += signal * config.num_mean_threshold * mean.abs() * spf;
        }

        threshold
    }

    /// Takes the peaks above the threshold one by one and removes each from the
    /// amplitudes.
    ///
    /// Each peak sets its cell to 0, so the loop ends after one peak per cell at the
    /// latest. A peak at the first or last point is removed, but is not a target.
    fn find_targets(
        &self,
        map: &DopplerMap,
        amplitudes: &mut [f64],
        threshold: &[f64],
    ) -> Vec<Target> {
        let mut targets = Vec::new();

        for _ in 0..amplitudes.len() {
            let Some(cell) = strongest_excess(amplitudes, threshold) else {
                break;
            };
            let (bin, point) = (cell / map.points, cell % map.points);
            let excess: Vec<f64> = (0..map.points)
                .map(|p| amplitudes[bin * map.points + p] - threshold[bin * map.points + p])
                .collect();
            let distance_m =
                self.geometry.distance_m(interpolated_range_peak(&excess)) - self.offset_m;
            let velocity_mps =
                self.velocity(interpolated_fft_peak(&map.column(point), bin), map.bins);

            if point > 0 && point + 1 < map.points {
                targets.push(Target {
                    distance_m,
                    velocity_mps,
                    strength_db: self.strength(amplitudes[cell], distance_m, point),
                });
            }

            subtract_reflector(amplitudes, map.points, point, cell, self.fwhm_points);
        }

        targets
    }

    /// Returns the speed of a fractional FFT bin, in meters per second, in
    /// `[-bins / 2, bins / 2)` bins.
    fn velocity(&self, bin: f64, bins: usize) -> f64 {
        let n = count_to_f64(bins);
        let wrapped = (bin + n / 2.0) % n;
        let wrapped = if wrapped < 0.0 { wrapped + n } else { wrapped };

        (wrapped - n / 2.0) * self.dv
    }

    /// Returns the strength of a peak amplitude at a point, in dB.
    fn strength(&self, amplitude: f64, distance_m: f64, point: usize) -> f64 {
        let subsweep = &self.geometry.subsweep;
        let params = StrengthParams {
            profile: subsweep.profile,
            step_length: subsweep.step_length,
            hwaas: subsweep.hwaas,
            bg_noise_std: self.std_sweep[point],
        };

        amplitude_to_strength(&params, amplitude, distance_m, ReflectorShape::Generic)
    }
}

/// Returns the first cell with the largest amplitude above the threshold, or `None` if no
/// amplitude is above it.
fn strongest_excess(amplitudes: &[f64], threshold: &[f64]) -> Option<usize> {
    let mut best: Option<(usize, f64)> = None;

    for (cell, (a, t)) in amplitudes.iter().zip(threshold).enumerate() {
        let excess = a - t;

        if excess > 0.0 && best.is_none_or(|(_, b)| excess > b) {
            best = Some((cell, excess));
        }
    }

    best.map(|(cell, _)| cell)
}

/// Returns the fractional index of the largest value, from a parabola through it and its
/// neighbors. The first or last index stays an integer.
fn interpolated_range_peak(values: &[f64]) -> f64 {
    let i = first_argmax(values);

    if i == 0 || i + 1 == values.len() {
        return count_to_f64(i);
    }

    let (left, center, right) = (values[i - 1], values[i], values[i + 1]);

    count_to_f64(i) + (right - left) / (4.0 * center - 2.0 * left - 2.0 * right + SMALL_NUMBER)
}

/// Returns the fractional bin of an FFT peak at `bin`, with Quinn's first estimator.
fn interpolated_fft_peak(spectrum: &[Complex64], bin: usize) -> f64 {
    let n = spectrum.len();
    let peak = spectrum[bin];
    let power = peak.norm_sqr();
    let next = spectrum[(bin + 1) % n];
    let previous = spectrum[(bin + n - 1) % n];
    let ap = (next.re * peak.re + next.im * peak.im) / power;
    let dp = -ap / (1.0 - ap);
    let am = (previous.re * peak.re + previous.im * peak.im) / power;
    let dm = am / (1.0 - am);
    let delta = if dp > 0.0 && dm > 0.0 { dp } else { dm };

    count_to_f64(bin) + delta
}

/// Subtracts a triangle around `point` from all speed bins, scaled with twice the peak
/// amplitude, and clips at 0.
///
/// The Python tool means to shape the subtraction along the speed too, but its speed
/// shape sums to one number. So all speed bins lose the same triangle.
fn subtract_reflector(
    amplitudes: &mut [f64],
    points: usize,
    point: usize,
    cell: usize,
    fwhm_points: usize,
) {
    let peak = amplitudes[cell];
    let width = MARGIN_FACTOR * count_to_f64(fwhm_points);
    let triangle: Vec<f64> = (0..points)
        .map(|p| {
            let distance = count_to_f64(p.abs_diff(point));
            (1.0 - distance / width).max(0.0)
        })
        .collect();

    for row in amplitudes.chunks_exact_mut(points) {
        for (value, weight) in row.iter_mut().zip(&triangle) {
            let reduced = *value - MARGIN_FACTOR * peak * weight;
            *value = if reduced < 0.0 { 0.0 } else { reduced };
        }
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

/// The obstacle processor of one sensor. Feed it every frame in order.
#[derive(Clone)]
pub struct Processor {
    /// Parameters.
    config: ProcessorConfig,
    /// The processor of each subsweep.
    subsweeps: Vec<SubsweepProcessor>,
    /// FFT over the sweeps of a frame.
    fft: Fft<f64>,
    /// Sweeps per frame.
    sweeps_per_frame: usize,
    /// Points per sweep, all subsweeps.
    sweep_len: usize,
    /// Sensor temperature of the threshold calibration, in degrees Celsius.
    reference_temperature: f64,
    /// Low-pass filtered sensor temperature. `None` before the first frame.
    filtered_temperature: Option<f64>,
    /// The Kalman filters.
    tracker: Tracker,
    /// Speed resolution as the Python tool reports it, in meters per second.
    dv: f64,
}

impl fmt::Debug for Processor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Processor")
            .field("config", &self.config)
            .field("subsweeps", &self.subsweeps)
            .field("sweeps_per_frame", &self.sweeps_per_frame)
            .field("sweep_len", &self.sweep_len)
            .field("reference_temperature", &self.reference_temperature)
            .field("filtered_temperature", &self.filtered_temperature)
            .field("tracker", &self.tracker)
            .field("dv", &self.dv)
            .finish_non_exhaustive()
    }
}

impl Processor {
    /// Creates the processor for the obstacle subsweeps of a sensor and its calibration.
    ///
    /// `update_rate` is the frame rate in hertz.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::SweepsPerFrame`] for fewer than 2 sweeps,
    /// [`ObstacleError::MaxRobotSpeed`] without a positive sweep rate,
    /// [`ObstacleError::UpdateRate`] for an update rate that is not positive,
    /// [`ObstacleError::Filter`] for a subsweep that the depth filter cannot take, and
    /// [`ObstacleError::Calibration`] if the context does not fit the subsweeps.
    pub fn new(
        sensor_config: &SensorConfig,
        config: ProcessorConfig,
        context: &SensorContext,
        update_rate: f64,
    ) -> Result<Self, ObstacleError> {
        let sweeps_per_frame = usize::from(sensor_config.sweeps_per_frame);
        let sweep_rate = sensor_config.sweep_rate.map(f64::from).unwrap_or_default();

        if sweeps_per_frame < 2 {
            return Err(ObstacleError::SweepsPerFrame);
        }

        if !(sweep_rate.is_finite() && sweep_rate > 0.0) {
            return Err(ObstacleError::MaxRobotSpeed);
        }

        if !(update_rate.is_finite() && update_rate > 0.0) {
            return Err(ObstacleError::UpdateRate);
        }

        let spf = f64::from(sensor_config.sweeps_per_frame);
        let geometries = Geometry::of(sensor_config)?;
        let subsweeps = subsweep_processors(
            geometries,
            context,
            PERCEIVED_WAVELENGTH_M / spf * sweep_rate,
        )?;

        Ok(Self {
            subsweeps,
            fft: Fft::new(sweeps_per_frame),
            sweeps_per_frame,
            sweep_len: usize::try_from(sensor_config.sweep_points()).unwrap_or(usize::MAX),
            reference_temperature: context.reference_temperature,
            filtered_temperature: None,
            tracker: Tracker::new(&config, update_rate),
            dv: PERCEIVED_WAVELENGTH_M / 2.0 / spf * sweep_rate,
            config,
        })
    }

    /// Processes one frame. `temperature` is the sensor temperature of the frame, in
    /// degrees Celsius.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::FrameLayout`] if the frame has another number of sweeps or
    /// points than the config.
    pub fn process(
        &mut self,
        frame: &Frame<'_>,
        temperature: i16,
    ) -> Result<ProcessorResult, ObstacleError> {
        if frame.num_sweeps() != self.sweeps_per_frame || frame.sweep_len() != self.sweep_len {
            return Err(ObstacleError::FrameLayout);
        }

        let temperature = self.filter_temperature(f64::from(temperature));
        let outputs = self
            .subsweeps
            .iter()
            .map(|s| {
                s.process(
                    frame,
                    &self.fft,
                    &self.config,
                    self.reference_temperature,
                    temperature,
                )
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut targets = merge_targets(
            outputs
                .iter()
                .flat_map(|o| o.targets.iter().copied())
                .collect(),
        );
        sort_targets(&mut targets, self.config.peak_sorting_method);

        self.tracker.update(
            targets.iter().map(|t| t.distance_m).collect(),
            targets.iter().map(|t| t.velocity_mps).collect(),
        );

        Ok(ProcessorResult {
            targets: self.tracked_targets(&targets),
            dv: self.dv,
            subsweeps: outputs.into_iter().map(|o| o.maps).collect(),
        })
    }

    /// Updates the low-pass sensor temperature and returns it.
    fn filter_temperature(&mut self, temperature: f64) -> f64 {
        let factor = 1.0 - (-TEMPERATURE_FILTER_CONSTANT).exp();
        let filtered = match self.filtered_temperature {
            None => temperature,
            Some(old) => old * factor + (1.0 - factor) * temperature,
        };
        self.filtered_temperature = Some(filtered);

        filtered
    }

    /// Returns target `i` with the distance and speed of Kalman filter `i`.
    fn tracked_targets(&self, targets: &[Target]) -> Vec<Target> {
        targets
            .iter()
            .zip(self.tracker.states())
            .map(|(target, (distance_m, velocity_mps))| Target {
                distance_m,
                velocity_mps,
                strength_db: target.strength_db,
            })
            .collect()
    }
}

/// Creates the subsweep processors from the calibration of each subsweep.
fn subsweep_processors(
    geometries: Vec<Geometry>,
    context: &SensorContext,
    dv: f64,
) -> Result<Vec<SubsweepProcessor>, ObstacleError> {
    if geometries.len() != context.subsweeps.len() {
        return Err(ObstacleError::Calibration);
    }

    geometries
        .into_iter()
        .zip(&context.subsweeps)
        .map(|(geometry, calibration)| {
            let points = geometry.points();

            if calibration.mean_sweep.len() != points || calibration.std_sweep.len() != points {
                return Err(ObstacleError::Calibration);
            }

            Ok(SubsweepProcessor::new(
                geometry,
                calibration.mean_sweep.clone(),
                calibration.std_sweep.clone(),
                context,
                dv,
            ))
        })
        .collect()
}

/// Merges the closest pair of targets (in distance and speed) while it is close enough.
///
/// As in the Python tool, the merged target goes to the end of the list and takes the
/// mean of the two.
fn merge_targets(mut targets: Vec<Target>) -> Vec<Target> {
    while let Some((i, j)) = closest_pair(&targets) {
        let (a, b) = (targets[i], targets[j]);
        targets.remove(i);
        targets.remove(j);
        targets.push(Target {
            distance_m: f64::midpoint(a.distance_m, b.distance_m),
            velocity_mps: f64::midpoint(a.velocity_mps, b.velocity_mps),
            strength_db: f64::midpoint(a.strength_db, b.strength_db),
        });
    }

    targets
}

/// Returns the closest pair `(i, j)` with `j < i` if it is within the merge distance.
///
/// The distance is the sum of the squared speed and distance differences, each divided
/// by its merge limit. A pair merges below 1, so the limits form an ellipse and not a
/// box. This is the metric of exptool (obstacle/_processors.py lines 396-409).
fn closest_pair(targets: &[Target]) -> Option<(usize, usize)> {
    let mut best = None;
    let mut closest = 2.0;

    for (i, a) in targets.iter().enumerate() {
        for (j, b) in targets[..i].iter().enumerate() {
            let d = ((a.velocity_mps - b.velocity_mps) / MERGE_SPEED_MPS).powi(2)
                + ((a.distance_m - b.distance_m) / MERGE_DISTANCE_M).powi(2);

            if d < closest {
                closest = d;
                best = Some((i, j));
            }
        }
    }

    best.filter(|_| closest < 1.0)
}

/// Sorts the targets by distance or by falling strength. NaN goes last, as in `numpy`.
fn sort_targets(targets: &mut [Target], method: PeakSortingMethod) {
    let key = |t: &Target| match method {
        PeakSortingMethod::Closest => t.distance_m,
        PeakSortingMethod::Strongest => -t.strength_db,
    };

    targets.sort_by(|a, b| nan_last(key(a), key(b)));
}

/// Compares two floats with NaN after all numbers.
fn nan_last(a: f64, b: f64) -> Ordering {
    match (a.is_nan(), b.is_nan()) {
        (false, false) => a.partial_cmp(&b).unwrap_or(Ordering::Equal),
        (a_nan, b_nan) => a_nan.cmp(&b_nan),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn close_targets_merge() {
        let targets = vec![
            Target {
                distance_m: 0.30,
                velocity_mps: -0.1,
                strength_db: 10.0,
            },
            Target {
                distance_m: 0.50,
                velocity_mps: 0.0,
                strength_db: 5.0,
            },
            Target {
                distance_m: 0.31,
                velocity_mps: -0.11,
                strength_db: 20.0,
            },
        ];
        let merged = merge_targets(targets);
        assert_eq!(merged.len(), 2);
        assert!((merged[1].distance_m - 0.305).abs() < 1e-12);
        assert!((merged[1].strength_db - 15.0).abs() < 1e-12);
    }

    #[test]
    fn nan_sorts_last() {
        let mut targets = [f64::NAN, 2.0, 1.0].map(|d| Target {
            distance_m: d,
            velocity_mps: 0.0,
            strength_db: d,
        });
        sort_targets(&mut targets, PeakSortingMethod::Strongest);
        assert_eq!(targets[0].distance_m, 2.0);
        assert!(targets[2].distance_m.is_nan());
    }

    #[test]
    fn quinn_finds_an_exact_bin() {
        let spectrum = [
            Complex64::new(0.0, 0.0),
            Complex64::new(4.0, 0.0),
            Complex64::new(0.0, 0.0),
            Complex64::new(0.0, 0.0),
        ];
        assert_eq!(interpolated_fft_peak(&spectrum, 1), 1.0);
    }
}
