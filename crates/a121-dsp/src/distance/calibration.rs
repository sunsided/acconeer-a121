//! Detector calibration: offset, noise, close range leakage and recorded threshold.
//!
//! Port of `acconeer.exptool.a121.algo.distance._context` and `_utils`, and of
//! `calculate_bg_noise_std` and `calculate_loopback_peak_location` (Clear BSD, Copyright
//! Acconeer AB).
//!
//! The Python tool stores the raw calibration frames in its context and derives the
//! values on each start. [`SensorContext`] stores the derived values instead: they are
//! smaller and need no frames to restore.

use a121::{Frame, Profile, SensorConfig, SessionConfig, SubsweepConfig};
use num_complex::Complex64;

use super::processor::NARROW_FILTER_BREAKPOINT;
use super::{DistanceError, ProcessorContext};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, DistanceFilter, count_to_f64, distance_filter_edge_margin,
    interpolate_peaks,
};
use crate::prelude::*;

/// Start point of the offset calibration subsweep.
const OFFSET_START_POINT: i32 = -30;

/// Points of the noise calibration subsweeps.
const NOISE_POINTS: u16 = 220;

/// Points of the noise calibration subsweeps for profile 5 with step length 1, which has
/// wide filter margins.
const NOISE_POINTS_WIDE: u16 = 352;

/// Calibration values of one sensor.
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorContext {
    /// ID of the sensor.
    pub sensor_id: u8,
    /// Loopback peak location of the offset calibration, in meters.
    pub loopback_peak_location_m: Option<f64>,
    /// Noise deviation with the transmitter off, per processor spec and range subsweep.
    pub bg_noise_std: Option<Vec<Vec<f64>>>,
    /// Direct leakage frame of the close range subsweep, sweep-major.
    pub direct_leakage: Option<Vec<Complex64>>,
    /// Loopback phase per sweep at the leakage calibration, in radians.
    pub phase_jitter_comp_ref: Option<Vec<f64>>,
    /// Recorded mean envelope per processor spec.
    pub recorded_threshold_mean_sweep: Option<Vec<Vec<f64>>>,
    /// Recorded relative deviation per processor spec and range subsweep.
    pub recorded_threshold_noise_std: Option<Vec<Vec<f64>>>,
    /// Sensor temperature at the recorded threshold calibration, in degrees Celsius.
    pub reference_temperature: Option<i16>,
}

/// Calibration values of all sensors of a detector.
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorContext {
    /// Calibration values per sensor.
    pub sensors: Vec<SensorContext>,
    /// Session config of the detector at the calibration. A detector with another
    /// session config needs a new calibration.
    pub session_config: Option<SessionConfig>,
}

impl DetectorContext {
    /// Returns the context of sensor `sensor_id`.
    #[must_use]
    pub fn sensor(&self, sensor_id: u8) -> Option<&SensorContext> {
        self.sensors.iter().find(|s| s.sensor_id == sensor_id)
    }

    /// Returns the context of sensor `sensor_id`, and adds an empty one if it is missing.
    pub fn sensor_mut(&mut self, sensor_id: u8) -> &mut SensorContext {
        let index = if let Some(index) = self.sensors.iter().position(|s| s.sensor_id == sensor_id)
        {
            index
        } else {
            self.sensors.push(SensorContext {
                sensor_id,
                ..SensorContext::default()
            });
            self.sensors.len() - 1
        };

        &mut self.sensors[index]
    }
}

impl SensorContext {
    /// Returns the processor context of each spec, `specs` processors in total.
    #[must_use]
    pub fn processor_contexts(&self, specs: usize) -> Vec<ProcessorContext> {
        (0..specs)
            .map(|i| ProcessorContext {
                direct_leakage: self.direct_leakage.clone(),
                phase_jitter_comp_ref: self.phase_jitter_comp_ref.clone(),
                recorded_threshold_mean_sweep: nth(self.recorded_threshold_mean_sweep.as_ref(), i),
                recorded_threshold_noise_std: nth(self.recorded_threshold_noise_std.as_ref(), i),
                bg_noise_std: nth(self.bg_noise_std.as_ref(), i),
                reference_temperature: self.reference_temperature,
                loopback_peak_location_m: self.loopback_peak_location_m,
            })
            .collect()
    }
}

/// Returns a copy of entry `i` of an optional list.
fn nth(values: Option<&Vec<Vec<f64>>>, i: usize) -> Option<Vec<f64>> {
    values.and_then(|v| v.get(i)).cloned()
}

/// Returns the sensor config of the offset calibration: a profile 1 loopback measurement.
#[must_use]
pub fn offset_sensor_config() -> SensorConfig {
    let mut config = SensorConfig::default();

    if let Some(subsweep) = config.subsweeps.first_mut() {
        *subsweep = SubsweepConfig {
            start_point: OFFSET_START_POINT,
            num_points: 50,
            step_length: 1,
            profile: Profile::Profile1,
            hwaas: 64,
            enable_loopback: true,
            phase_enhancement: true,
            iq_imbalance_compensation: true,
            ..SubsweepConfig::default()
        };
    }

    config.sweeps_per_frame = 1;
    config
}

/// Returns the session config of the noise calibration: the detector session with the
/// transmitter off, one sweep per frame, and many points per subsweep.
#[must_use]
pub fn noise_session_config(session: &SessionConfig) -> SessionConfig {
    let mut noise = session.clone();

    for entry in noise.groups.iter_mut().flat_map(|group| group.iter_mut()) {
        let config = &mut entry.config;
        let wide = config
            .subsweeps
            .iter()
            .any(|s| s.step_length == 1 && s.profile == Profile::Profile5);
        config.sweeps_per_frame = 1;

        for subsweep in &mut config.subsweeps {
            subsweep.enable_tx = false;
            subsweep.step_length = 1;
            subsweep.start_point = 0;
            subsweep.num_points = if wide {
                NOISE_POINTS_WIDE
            } else {
                NOISE_POINTS
            };
        }
    }

    noise
}

/// Returns the loopback peak location in meters from a frame of [`offset_sensor_config`].
///
/// # Errors
///
/// Returns [`DistanceError::FrameLayout`] if the frame has too few points or its maximum
/// is at an end of the sweep.
pub fn loopback_peak_location_m(frame: &Frame<'_>) -> Result<f64, DistanceError> {
    let filter = DistanceFilter::new(Profile::Profile1, 1, true).ok_or(DistanceError::Filter)?;
    let sweep: Vec<Complex64> = frame
        .sweep(0)
        .ok_or(DistanceError::FrameLayout)?
        .iter()
        .map(|iq| Complex64::new(f64::from(iq.re), f64::from(iq.im)))
        .collect();
    let abs_sweep: Vec<f64> = filter
        .filtfilt(&sweep)
        .ok_or(DistanceError::FrameLayout)?
        .iter()
        .map(|v| v.norm())
        .collect();

    let peak = first_argmax(&abs_sweep);
    let (distances, _) = interpolate_peaks(
        &abs_sweep,
        &[peak],
        OFFSET_START_POINT,
        1,
        APPROX_BASE_STEP_LENGTH_M,
    );

    distances.first().copied().ok_or(DistanceError::FrameLayout)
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

/// Returns the noise deviation of one subsweep with the transmitter off.
///
/// `sweep` is the first sweep of the subsweep in the noise calibration frame. `subsweep`
/// is the subsweep of the detector session, which sets the distance filter.
///
/// # Errors
///
/// Returns [`DistanceError::Filter`] or [`DistanceError::TooFewPoints`] if the distance
/// filter does not fit.
pub fn bg_noise_std(sweep: &[Complex64], subsweep: &SubsweepConfig) -> Result<f64, DistanceError> {
    let narrow = subsweep.start_point < NARROW_FILTER_BREAKPOINT;
    let filter = DistanceFilter::new(subsweep.profile, subsweep.step_length, narrow)
        .ok_or(DistanceError::Filter)?;
    let margin = distance_filter_edge_margin(subsweep.profile, subsweep.step_length);
    let filtered = filter.filtfilt(sweep).ok_or(DistanceError::TooFewPoints)?;
    let cropped = filtered
        .get(margin..filtered.len().saturating_sub(margin))
        .filter(|c| !c.is_empty())
        .ok_or(DistanceError::TooFewPoints)?;

    let power = cropped.iter().map(Complex64::norm_sqr).sum::<f64>() / count_to_f64(cropped.len());

    Ok(power.sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offset_config_is_valid() {
        assert_eq!(offset_sensor_config().validate(), Ok(()));
    }

    #[test]
    fn noise_session_turns_tx_off() {
        let session = SessionConfig::single(1, SensorConfig::default());
        let noise = noise_session_config(&session);
        let subsweep = noise.groups[0][0].config.subsweeps[0];
        assert!(!subsweep.enable_tx);
        assert_eq!(subsweep.num_points, NOISE_POINTS);
    }

    #[test]
    fn context_lookup_adds_sensor() {
        let mut context = DetectorContext::default();
        context.sensor_mut(2).reference_temperature = Some(30);
        assert_eq!(
            context.sensor(2).and_then(|s| s.reference_temperature),
            Some(30)
        );
        assert!(context.sensor(1).is_none());
    }
}
