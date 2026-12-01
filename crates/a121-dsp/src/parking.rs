//! Parking: a car (or another large object) in front of the sensor, with an optional check
//! that nothing covers the sensor.
//!
//! Port of `acconeer.exptool.a121.algo.parking` (Clear BSD, Copyright Acconeer AB).
//!
//! The application measures one sweep per frame. The amplitude of each point, divided by
//! the calibrated noise level, gives a signature: the energy-weighted distance and the
//! largest energy. A car is present when most signatures of the last frames have energy,
//! and most of them have a similar distance.
//!
//! With obstruction detection, a second subsweep measures very close to the sensor. Its
//! signature (weighted distance and mean energy) must stay near the signature of the
//! calibration, else something covers the sensor.
//!
//! The calibration measures with the transmitter off: [`AppConfig::calibration_sensor_configs`]
//! gives the configs, [`Context::calibrate`] takes the frames. The app does not talk to a
//! sensor.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Base[base subsweep / noise]
//!     Base --> Signature[weighted distance, max energy]
//!     Signature --> History[last queue_length signatures]
//!     History --> Present[enough energy] & Cluster[similar distances]
//!     Present & Cluster --> Car[car detected]
//!     Frame --> Obstruction[obstruction subsweep]
//!     Obstruction --> Lp[low-pass signature]
//!     Lp --> Obstructed[far from calibration]
//! ```

use core::fmt;

use a121::{Frame, Iq, Profile, SessionConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, count_to_f64, distances_m, envelope_fwhm_m,
    exponential_smoothing_coefficient, max_step_length, set_subsweeps,
    temperature_adjustment_factors, trunc_to_i64,
};
use crate::prelude::*;

/// Largest amplitude of a point: `sqrt(2 * (2^15)^2)`.
const MAX_AMPLITUDE: f64 = 46341.0;

/// Time constant of the obstruction signature low-pass filter, in seconds.
const OBSTRUCTION_TIME_CONST_S: f64 = 0.8;

/// Step length of the obstruction subsweep, in base points.
const OBSTRUCTION_STEP_LENGTH: u16 = 2;

/// HWAAS of the obstruction subsweep.
const OBSTRUCTION_HWAAS: u16 = 16;

/// Largest range end, in meters.
const MAX_RANGE_END_M: f64 = 5.0;

/// Number of standard deviations above the mean amplitude of the noise level.
const NOISE_STD_FACTOR: f64 = 2.0;

/// An error of the parking application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParkingError {
    /// The range starts in the direct leakage (before 2 envelope widths), ends before it
    /// starts, or ends after 5 m.
    Range,
    /// The obstruction range ends before it starts.
    ObstructionRange,
    /// The update rate is not positive and finite.
    UpdateRate,
    /// The queue length is 0.
    QueueLength,
    /// The calibration has no frames, or no obstruction frames with obstruction
    /// detection.
    Calibration,
    /// A frame has another number of points than the config, or not exactly one sweep.
    FrameLayout,
}

impl fmt::Display for ParkingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Range => "range must start after the direct leakage, be ascending and end by 5 m",
            Self::ObstructionRange => "obstruction range must be ascending",
            Self::UpdateRate => "update rate must be positive and finite",
            Self::QueueLength => "queue length must be 1 or more",
            Self::Calibration => "calibration needs frames, and obstruction frames if enabled",
            Self::FrameLayout => "frame must have one sweep with the points of the config",
        })
    }
}

impl core::error::Error for ParkingError {}

/// Configuration of the parking application.
///
/// The defaults are the defaults of the Acconeer parking reference application.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Start of the range, in meters. Not in the direct leakage: 2 envelope widths or more.
    pub range_start_m: f64,
    /// End of the range, in meters. At most 5 m.
    pub range_end_m: f64,
    /// HWAAS of the range. Low values give a noisy signature.
    pub hwaas: u16,
    /// Profile of the range.
    pub profile: Profile,
    /// Update rate, in hertz.
    pub update_rate: f64,
    /// Number of signatures in the history. Must be 1 or more.
    pub queue_length_n: usize,
    /// Amplitude, in noise levels, that a signature needs to count.
    pub amplitude_threshold: f64,
    /// Largest distance between similar signatures, in meters.
    pub weighted_distance_threshold_m: f64,
    /// Percent of the history that must have energy and a similar distance for a car.
    pub signature_similarity_threshold: f64,
    /// Enables the obstruction detection. It costs more power.
    pub obstruction_detection: bool,
    /// Part of the obstruction signature range that the signature can move without an
    /// obstruction. For example, 0.06 lets the weighted distance of a 0.02 m to 0.05 m
    /// range move 0.0018 m.
    pub obstruction_distance_threshold: f64,
    /// Start of the obstruction range, in meters. Do not overlap the range.
    pub obstruction_start_m: f64,
    /// End of the obstruction range, in meters.
    pub obstruction_end_m: f64,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            range_start_m: 0.3,
            range_end_m: 1.5,
            hwaas: 32,
            profile: Profile::Profile2,
            update_rate: 10.0,
            queue_length_n: 5,
            amplitude_threshold: 15.0,
            weighted_distance_threshold_m: 0.1,
            signature_similarity_threshold: 60.0,
            obstruction_detection: false,
            obstruction_distance_threshold: 0.06,
            obstruction_start_m: 0.03,
            obstruction_end_m: 0.05,
        }
    }
}

impl AppConfig {
    /// Returns the preset for a sensor in the ground: 0.1 m to 0.4 m with profile 1 at
    /// 0.1 Hz, with obstruction detection.
    #[must_use]
    pub fn ground() -> Self {
        Self {
            range_start_m: 0.1,
            range_end_m: 0.4,
            hwaas: 24,
            profile: Profile::Profile1,
            update_rate: 0.1,
            queue_length_n: 3,
            amplitude_threshold: 8.0,
            weighted_distance_threshold_m: 0.1,
            obstruction_detection: true,
            obstruction_start_m: 0.03,
            obstruction_end_m: 0.05,
            obstruction_distance_threshold: 0.06,
            ..Self::default()
        }
    }

    /// Returns the preset for a sensor on a pole: 0.2 m to 3 m with profile 2 at 6 Hz.
    #[must_use]
    pub fn pole() -> Self {
        Self {
            range_start_m: 0.2,
            range_end_m: 3.0,
            hwaas: 24,
            profile: Profile::Profile2,
            amplitude_threshold: 6.0,
            weighted_distance_threshold_m: 0.9,
            update_rate: 6.0,
            queue_length_n: 20,
            obstruction_detection: false,
            ..Self::default()
        }
    }

    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`ParkingError::Range`], [`ParkingError::ObstructionRange`],
    /// [`ParkingError::UpdateRate`] or [`ParkingError::QueueLength`].
    pub fn validate(&self) -> Result<(), ParkingError> {
        let range_ok = self.range_start_m >= 2.0 * envelope_fwhm_m(self.profile)
            && self.range_end_m >= self.range_start_m
            && self.range_end_m <= MAX_RANGE_END_M;

        if !range_ok {
            return Err(ParkingError::Range);
        }

        if self.obstruction_detection && self.obstruction_end_m < self.obstruction_start_m {
            return Err(ParkingError::ObstructionRange);
        }

        if !(self.update_rate.is_finite() && self.update_rate > 0.0) {
            return Err(ParkingError::UpdateRate);
        }

        if self.queue_length_n == 0 {
            return Err(ParkingError::QueueLength);
        }

        Ok(())
    }

    /// Returns the sensor config: one sweep per frame, the range subsweep and, with
    /// obstruction detection, the obstruction subsweep.
    #[must_use]
    pub fn sensor_config(&self) -> a121::SensorConfig {
        let mut config = a121::SensorConfig {
            sweeps_per_frame: 1,
            ..a121::SensorConfig::default()
        };
        let base = self.base_subsweep();

        match self.obstruction_subsweep() {
            Some(obstruction) => set_subsweeps(&mut config, &[base, obstruction]),
            None => set_subsweeps(&mut config, &[base]),
        }

        config
    }

    /// Returns the session config of sensor `sensor_id`, with the update rate.
    #[must_use]
    pub fn session_config(&self, sensor_id: u8) -> SessionConfig {
        SessionConfig {
            update_rate: Some(to_f32(self.update_rate)),
            ..SessionConfig::single(sensor_id, self.sensor_config())
        }
    }

    /// Returns the sensor configs of the calibration: all transmitters off, and with
    /// obstruction detection, the obstruction subsweep with its transmitter on.
    ///
    /// Measure both a few times, at a slow rate (the Python tool takes 3 frames at 3 Hz),
    /// and give the frames to [`Context::calibrate`].
    #[must_use]
    pub fn calibration_sensor_configs(&self) -> (a121::SensorConfig, Option<a121::SensorConfig>) {
        let mut tx_off = self.sensor_config();

        for subsweep in &mut tx_off.subsweeps {
            subsweep.enable_tx = false;
        }

        let obstruction = self.obstruction_detection.then(|| {
            let mut config = tx_off.clone();
            if let Some(subsweep) = config.subsweeps.get_mut(1) {
                subsweep.enable_tx = true;
            }
            config
        });

        (tx_off, obstruction)
    }

    /// Returns the subsweep of the range.
    ///
    /// The step length is the envelope width in base points, rounded to a divisor or a
    /// multiple of 24. For the 5 profiles, this is [`max_step_length`].
    fn base_subsweep(&self) -> SubsweepConfig {
        let step_length = max_step_length(self.profile);

        SubsweepConfig {
            start_point: round_point(self.range_start_m),
            num_points: num_points(self.range_end_m - self.range_start_m, step_length),
            step_length,
            profile: self.profile,
            enable_tx: true,
            hwaas: self.hwaas,
            ..SubsweepConfig::default()
        }
    }

    /// Returns the obstruction subsweep with profile 1, or `None` without obstruction
    /// detection.
    fn obstruction_subsweep(&self) -> Option<SubsweepConfig> {
        self.obstruction_detection.then(|| SubsweepConfig {
            start_point: round_point(self.obstruction_start_m),
            num_points: num_points(
                self.obstruction_end_m - self.obstruction_start_m,
                OBSTRUCTION_STEP_LENGTH,
            ),
            step_length: OBSTRUCTION_STEP_LENGTH,
            profile: Profile::Profile1,
            hwaas: OBSTRUCTION_HWAAS,
            ..SubsweepConfig::default()
        })
    }

    /// Returns the parameters of the car processor.
    fn processor_config(&self) -> ProcessorConfig {
        ProcessorConfig {
            queue_length: self.queue_length_n,
            amplitude_threshold: self.amplitude_threshold,
            weighted_distance_threshold_m: self.weighted_distance_threshold_m,
            signature_similarity_threshold: self.signature_similarity_threshold / 100.0,
        }
    }
}

/// Returns the base point of a distance, rounded half to even.
fn round_point(distance_m: f64) -> i32 {
    let point = trunc_to_i64((distance_m / APPROX_BASE_STEP_LENGTH_M).round_ties_even());

    i32::try_from(point).unwrap_or(i32::MAX)
}

/// Returns the number of points with `step_length` that cover `length_m`, at least 1.
fn num_points(length_m: f64, step_length: u16) -> u16 {
    let step_m = f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M;
    let points = trunc_to_i64((length_m / step_m).ceil()).max(1);

    u16::try_from(points).unwrap_or(u16::MAX)
}

/// Converts a rate to `f32`, the precision of the session config.
#[expect(
    clippy::cast_possible_truncation,
    reason = "update rates are small positive numbers that f32 holds to 7 digits"
)]
fn to_f32(value: f64) -> f32 {
    value as f32
}

/// The calibration of the obstruction detection.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ObstructionContext {
    /// Mean signature of the calibration: weighted distance in meters, then mean energy.
    pub center: [f64; 2],
    /// Mean amplitude of the obstruction points with the transmitter off.
    pub noise_level: f64,
}

/// The calibration of the parking application.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Context {
    /// Noise level of the range: mean plus 2 standard deviations of the amplitude with
    /// the transmitter off.
    pub noise_level: f64,
    /// Sensor temperature of the calibration, in degrees Celsius: the median of the frames.
    pub calibration_temperature: f64,
    /// Calibration of the obstruction detection. `None` without it.
    pub obstruction: Option<ObstructionContext>,
}

/// The frames of one calibration measurement.
#[derive(Debug, Clone, Copy)]
pub struct CalibrationFrame<'a> {
    /// Frame of the first config of [`AppConfig::calibration_sensor_configs`]: all
    /// transmitters off.
    pub tx_off: Frame<'a>,
    /// Frame of the second config: the obstruction transmitter on. `None` without
    /// obstruction detection.
    pub obstruction: Option<Frame<'a>>,
    /// Sensor temperature of the `tx_off` frame, in degrees Celsius.
    pub temperature: i16,
}

impl Context {
    /// Calibrates the application from frames of the calibration configs.
    ///
    /// The Python tool measures the transmitter-off config twice per calibration frame,
    /// once for each noise level. This port takes both noise levels from one frame.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`], [`ParkingError::Calibration`]
    /// without frames or without obstruction frames for the obstruction detection, and
    /// [`ParkingError::FrameLayout`] for a frame that does not fit the config.
    pub fn calibrate(
        config: &AppConfig,
        frames: &[CalibrationFrame<'_>],
        base_step_length_m: f64,
    ) -> Result<Self, ParkingError> {
        config.validate()?;

        if frames.is_empty() {
            return Err(ParkingError::Calibration);
        }

        let layout = Layout::new(config, base_step_length_m);
        let mut noise_levels = Vec::with_capacity(frames.len());
        let mut temperatures = Vec::with_capacity(frames.len());

        for frame in frames {
            let base = layout.base_amplitudes(&frame.tx_off)?;
            noise_levels.push(noise_frame_level(&base));
            temperatures.push(f64::from(frame.temperature));
        }

        let obstruction = if config.obstruction_detection {
            Some(layout.calibrate_obstruction(frames)?)
        } else {
            None
        };

        Ok(Self {
            noise_level: mean(&noise_levels),
            calibration_temperature: median(&mut temperatures),
            obstruction,
        })
    }
}

/// The point layout of a frame: the range points, then the obstruction points.
#[derive(Debug, Clone)]
struct Layout {
    /// Distance of each range point, in meters.
    base_distances: Vec<f64>,
    /// Distance of each obstruction point, in meters. Empty without obstruction
    /// detection.
    obstruction_distances: Vec<f64>,
}

impl Layout {
    /// Returns the layout of the sensor config of `config`.
    fn new(config: &AppConfig, base_step_length_m: f64) -> Self {
        let distances = distances_m(&config.sensor_config(), base_step_length_m);
        let (base, obstruction) =
            distances.split_at(usize::from(config.base_subsweep().num_points));

        Self {
            base_distances: base.to_vec(),
            obstruction_distances: obstruction.to_vec(),
        }
    }

    /// Returns the amplitudes of the points of a frame with one sweep.
    fn amplitudes(&self, frame: &Frame<'_>) -> Result<Vec<f64>, ParkingError> {
        let points = self.base_distances.len() + self.obstruction_distances.len();

        match frame.sweep(0) {
            Some(sweep) if frame.num_sweeps() == 1 && sweep.len() == points => {
                Ok(sweep.iter().map(|&iq| to_complex(iq).norm()).collect())
            }
            _ => Err(ParkingError::FrameLayout),
        }
    }

    /// Returns the amplitudes of the range points.
    fn base_amplitudes(&self, frame: &Frame<'_>) -> Result<Vec<f64>, ParkingError> {
        let mut amplitudes = self.amplitudes(frame)?;
        amplitudes.truncate(self.base_distances.len());

        Ok(amplitudes)
    }

    /// Returns the amplitudes of the obstruction points.
    fn obstruction_amplitudes(&self, frame: &Frame<'_>) -> Result<Vec<f64>, ParkingError> {
        let amplitudes = self.amplitudes(frame)?;

        Ok(amplitudes[self.base_distances.len()..].to_vec())
    }

    /// Returns the obstruction calibration: the mean noise level and signature.
    fn calibrate_obstruction(
        &self,
        frames: &[CalibrationFrame<'_>],
    ) -> Result<ObstructionContext, ParkingError> {
        let mut noise_levels = Vec::with_capacity(frames.len());
        let mut center = [0.0; 2];

        for frame in frames {
            let tx_on = frame.obstruction.ok_or(ParkingError::Calibration)?;
            let noise_level = mean(&self.obstruction_amplitudes(&frame.tx_off)?);
            let (signature, _) = obstruction_signature(
                &self.obstruction_amplitudes(&tx_on)?,
                noise_level,
                &self.obstruction_distances,
            );

            noise_levels.push(noise_level);
            center[0] += signature[0];
            center[1] += signature[1];
        }

        let n = count_to_f64(frames.len());

        Ok(ObstructionContext {
            center: center.map(|c| c / n),
            noise_level: mean(&noise_levels),
        })
    }
}

/// Returns the noise level of the amplitudes: mean plus 2 standard deviations.
fn noise_frame_level(amplitudes: &[f64]) -> f64 {
    let mean = mean(amplitudes);
    let variance =
        amplitudes.iter().map(|a| (a - mean).powi(2)).sum::<f64>() / count_to_f64(amplitudes.len());

    mean + NOISE_STD_FACTOR * variance.sqrt()
}

/// Returns the obstruction signature (weighted distance and mean energy) and the
/// amplitudes without the noise level.
///
/// Without energy, the weighted distance is NaN or infinite, as in the Python tool.
fn obstruction_signature(
    amplitudes: &[f64],
    noise_level: f64,
    distances: &[f64],
) -> ([f64; 2], Vec<f64>) {
    let adjusted: Vec<f64> = amplitudes.iter().map(|a| a - noise_level).collect();
    let total: f64 = adjusted.iter().sum();
    let weighted = distances
        .iter()
        .zip(&adjusted)
        .map(|(d, a)| d * a)
        .sum::<f64>()
        / total;

    ([weighted, total / count_to_f64(distances.len())], adjusted)
}

/// A signature of the range: where the energy is and how strong it is.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Signature {
    /// Energy-weighted distance, in meters. The first distance without energy.
    pub weighted_distance_m: f64,
    /// Largest energy of a point, in noise levels.
    pub max_energy: f64,
}

/// Parameters of the car processor.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ProcessorConfig {
    /// Number of signatures in the history. 1 or more.
    queue_length: usize,
    /// Energy that a signature needs to count.
    amplitude_threshold: f64,
    /// Largest distance between similar signatures, in meters.
    weighted_distance_threshold_m: f64,
    /// Part of the history (0 to 1) that must have energy and a similar distance.
    signature_similarity_threshold: f64,
}

/// The car processor: signatures of the range points and their history.
#[derive(Debug, Clone)]
struct Processor {
    /// Parameters.
    config: ProcessorConfig,
    /// Profile of the range.
    profile: Profile,
    /// Distance of each range point, in meters.
    distances: Vec<f64>,
    /// Noise level of the calibration, never 0.
    noise_estimate: f64,
    /// Temperature of the calibration, in degrees Celsius.
    noise_estimate_temperature: f64,
    /// The last signatures, oldest first. Starts with zero signatures.
    history: Vec<Signature>,
}

/// Output of the car processor.
#[derive(Debug, Clone)]
struct ProcessorOutput {
    /// A car is present.
    car_detected: bool,
    /// Weighted distance of the largest cluster, in meters. 0 without a cluster.
    closest_m: f64,
    /// Energy of each range point.
    parking_data: Vec<f64>,
}

impl Processor {
    /// Returns the energy of each point: the amplitude above the noise level, in noise
    /// levels, scaled with the distance.
    fn energies(&self, amplitudes: &[f64], temperature: f64) -> Vec<f64> {
        let (_, deviation) = temperature_adjustment_factors(
            self.noise_estimate_temperature,
            temperature,
            self.profile,
        );
        let noise_level = self.noise_estimate * deviation;
        let first = self.distances.first().copied().unwrap_or(1.0);

        amplitudes
            .iter()
            .zip(&self.distances)
            .map(|(a, d)| (a / noise_level - 1.0).max(0.0) * (d / first))
            .collect()
    }

    /// Processes the range amplitudes of one frame.
    fn process(&mut self, amplitudes: &[f64], temperature: f64) -> ProcessorOutput {
        let energies = self.energies(amplitudes, temperature);
        let signature = self.signature(&energies);

        self.history.rotate_left(1);
        if let Some(last) = self.history.last_mut() {
            *last = signature;
        }

        let (same_objects, closest_m) = self.same_objects();

        ProcessorOutput {
            car_detected: self.objects_present() && same_objects,
            closest_m,
            parking_data: energies,
        }
    }

    /// Returns the signature of the energies.
    fn signature(&self, energies: &[f64]) -> Signature {
        let total: f64 = energies.iter().sum();
        let max_energy = energies.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let first = self.distances.first().copied().unwrap_or_default();
        let weighted_distance_m = if total == 0.0 {
            first
        } else {
            energies
                .iter()
                .zip(&self.distances)
                .map(|(e, d)| e * d)
                .sum::<f64>()
                / total
        };

        Signature {
            weighted_distance_m,
            max_energy,
        }
    }

    /// Returns `true` if enough signatures of the history have energy.
    fn objects_present(&self) -> bool {
        let triggers = self
            .history
            .iter()
            .filter(|s| s.max_energy > self.config.amplitude_threshold)
            .count();

        count_to_f64(triggers)
            > count_to_f64(self.config.queue_length) * self.config.signature_similarity_threshold
    }

    /// Returns whether the largest cluster of similar signatures is large enough, and
    /// its weighted distance.
    fn same_objects(&self) -> (bool, f64) {
        let clusters = self.clusters();
        let Some(largest) =
            clusters
                .iter()
                .enumerate()
                .fold(None::<(usize, usize)>, |best, (i, c)| match best {
                    Some((_, len)) if len >= c.len() => best,
                    _ => Some((i, c.len())),
                })
        else {
            return (false, 0.0);
        };

        let closest = clusters[largest.0][0].weighted_distance_m;
        let similarity = count_to_f64(largest.1) / count_to_f64(self.config.queue_length);

        (
            similarity > self.config.signature_similarity_threshold,
            closest,
        )
    }

    /// Returns the clusters of the signatures with energy, sorted by distance.
    ///
    /// A cluster ends at the first signature farther than the threshold from its first
    /// one. As in the Python tool, that signature does not start the next cluster: it is
    /// dropped.
    fn clusters(&self) -> Vec<Vec<Signature>> {
        let mut signatures: Vec<Signature> = self
            .history
            .iter()
            .copied()
            .filter(|s| s.max_energy > self.config.amplitude_threshold)
            .collect();
        signatures.sort_by(|a, b| {
            a.weighted_distance_m
                .total_cmp(&b.weighted_distance_m)
                .then(a.max_energy.total_cmp(&b.max_energy))
        });

        let mut clusters = Vec::new();
        let mut current: Vec<Signature> = Vec::new();

        for signature in signatures {
            let ends_cluster = current.first().is_some_and(|first| {
                signature.weighted_distance_m - first.weighted_distance_m
                    > self.config.weighted_distance_threshold_m
            });

            if ends_cluster {
                clusters.push(core::mem::take(&mut current));
            } else {
                current.push(signature);
            }
        }

        if !current.is_empty() {
            clusters.push(current);
        }

        clusters
    }
}

/// The obstruction processor: the low-pass signature of the obstruction points.
#[derive(Debug, Clone)]
struct ObstructionProcessor {
    /// The calibration.
    context: ObstructionContext,
    /// Temperature of the calibration, in degrees Celsius.
    calibration_temperature: f64,
    /// Distance of each obstruction point, in meters.
    distances: Vec<f64>,
    /// Largest change of the weighted distance, in meters.
    x_threshold: f64,
    /// Largest change of the mean energy.
    y_threshold: f64,
    /// Low-pass signature.
    lp_signature: [f64; 2],
    /// Coefficient of the low-pass filter.
    lp_const: f64,
}

/// Output of the obstruction processor.
#[derive(Debug, Clone)]
struct ObstructionOutput {
    /// Something covers the sensor.
    obstructed: bool,
    /// The low-pass signature.
    signature: [f64; 2],
    /// Amplitudes without the noise level.
    data: Vec<f64>,
}

impl ObstructionProcessor {
    /// Creates the processor for a calibration.
    fn new(
        config: &AppConfig,
        context: ObstructionContext,
        calibration_temperature: f64,
        distances: Vec<f64>,
    ) -> Self {
        let min = distances.iter().copied().fold(f64::INFINITY, f64::min);
        let max = distances.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let threshold = config.obstruction_distance_threshold;

        Self {
            context,
            calibration_temperature,
            x_threshold: (max - min) * threshold,
            y_threshold: MAX_AMPLITUDE * threshold,
            lp_signature: context.center,
            lp_const: exponential_smoothing_coefficient(
                config.update_rate,
                OBSTRUCTION_TIME_CONST_S,
            ),
            distances,
        }
    }

    /// Processes the obstruction amplitudes of one frame.
    fn process(&mut self, amplitudes: &[f64], temperature: f64) -> ObstructionOutput {
        let (signal, deviation) = temperature_adjustment_factors(
            self.calibration_temperature,
            temperature,
            Profile::Profile1,
        );
        let adjusted: Vec<f64> = amplitudes.iter().map(|a| a / signal).collect();
        let noise_level = self.context.noise_level * deviation;
        let (signature, data) = obstruction_signature(&adjusted, noise_level, &self.distances);
        let c = self.lp_const;

        for (lp, s) in self.lp_signature.iter_mut().zip(signature) {
            *lp = *lp * c + (1.0 - c) * s;
        }

        let dx = (self.lp_signature[0] - self.context.center[0]).abs();
        let dy = (self.lp_signature[1] - self.context.center[1]).abs();

        ObstructionOutput {
            obstructed: dy > self.y_threshold || dx > self.x_threshold,
            signature: self.lp_signature,
            data,
        }
    }
}

/// Output of the application for one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppResult {
    /// A car (or another large object) is in front of the sensor.
    pub car_detected: bool,
    /// Something covers the sensor. Always `false` without obstruction detection.
    pub obstruction_detected: bool,
    /// Weighted distance of the largest cluster of signatures, in meters. 0 without one.
    pub closest_object_m: f64,
    /// The last signatures, oldest first.
    pub signature_history: Vec<Signature>,
    /// Energy of each range point, in noise levels, scaled with the distance.
    pub parking_data: Vec<f64>,
    /// Low-pass obstruction signature: weighted distance in meters, then mean energy.
    /// `None` without obstruction detection.
    pub obstruction_signature: Option<[f64; 2]>,
    /// Obstruction amplitudes without the noise level. Empty without obstruction
    /// detection.
    pub obstruction_data: Vec<f64>,
}

/// The parking application. Measure with [`AppConfig::session_config`] and feed it every
/// frame with its sensor temperature.
#[derive(Debug, Clone)]
pub struct App {
    /// Point layout of the frames.
    layout: Layout,
    /// The car processor.
    processor: Processor,
    /// The obstruction processor. `None` without obstruction detection.
    obstruction: Option<ObstructionProcessor>,
}

impl App {
    /// Creates the application from a calibration.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`], and [`ParkingError::Calibration`]
    /// if the context has no obstruction calibration for the obstruction detection.
    pub fn new(
        config: &AppConfig,
        context: &Context,
        base_step_length_m: f64,
    ) -> Result<Self, ParkingError> {
        config.validate()?;

        let layout = Layout::new(config, base_step_length_m);
        let obstruction = match (config.obstruction_detection, context.obstruction) {
            (false, _) => None,
            (true, Some(calibration)) => Some(ObstructionProcessor::new(
                config,
                calibration,
                context.calibration_temperature,
                layout.obstruction_distances.clone(),
            )),
            (true, None) => return Err(ParkingError::Calibration),
        };
        let processor_config = config.processor_config();
        let noise_estimate = if context.noise_level == 0.0 {
            1.0
        } else {
            context.noise_level
        };

        Ok(Self {
            processor: Processor {
                profile: config.profile,
                distances: layout.base_distances.clone(),
                noise_estimate,
                noise_estimate_temperature: context.calibration_temperature,
                history: vec![
                    Signature {
                        weighted_distance_m: 0.0,
                        max_energy: 0.0,
                    };
                    processor_config.queue_length
                ],
                config: processor_config,
            },
            layout,
            obstruction,
        })
    }

    /// Processes one frame. `temperature` is the sensor temperature of the frame, in
    /// degrees Celsius.
    ///
    /// # Errors
    ///
    /// Returns [`ParkingError::FrameLayout`] if the frame does not have one sweep with
    /// the points of the config.
    pub fn process(
        &mut self,
        frame: &Frame<'_>,
        temperature: i16,
    ) -> Result<AppResult, ParkingError> {
        let temperature = f64::from(temperature);
        let amplitudes = self.layout.amplitudes(frame)?;
        let (base, obstruction) = amplitudes.split_at(self.layout.base_distances.len());
        let car = self.processor.process(base, temperature);
        let obstruction = self
            .obstruction
            .as_mut()
            .map(|processor| processor.process(obstruction, temperature));

        Ok(AppResult {
            car_detected: car.car_detected,
            obstruction_detected: obstruction.as_ref().is_some_and(|o| o.obstructed),
            closest_object_m: car.closest_m,
            signature_history: self.processor.history.clone(),
            parking_data: car.parking_data,
            obstruction_signature: obstruction.as_ref().map(|o| o.signature),
            obstruction_data: obstruction.map(|o| o.data).unwrap_or_default(),
        })
    }
}

/// Returns the mean, NaN for an empty slice.
fn mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / count_to_f64(values.len())
}

/// Returns the median, as `numpy.median`. NaN for an empty slice.
fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    let middle = values.len() / 2;

    match values.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => values[middle],
        _ => f64::midpoint(values[middle - 1], values[middle]),
    }
}

/// Converts an IQ point to `Complex64`.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_valid() {
        for config in [AppConfig::default(), AppConfig::ground(), AppConfig::pole()] {
            assert_eq!(config.validate(), Ok(()), "{config:?}");
            assert_eq!(config.sensor_config().validate(), Ok(()), "{config:?}");
        }
    }

    #[test]
    fn obstruction_needs_its_calibration() {
        let context = Context {
            noise_level: 1.0,
            calibration_temperature: 25.0,
            obstruction: None,
        };
        assert_eq!(
            App::new(&AppConfig::ground(), &context, 0.0025).err(),
            Some(ParkingError::Calibration)
        );
        assert!(App::new(&AppConfig::pole(), &context, 0.0025).is_ok());
    }
}
