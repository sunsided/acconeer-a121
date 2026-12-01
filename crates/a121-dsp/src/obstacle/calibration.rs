//! Calibration of the obstacle detector: the distance offset from the loopback, and the
//! background and noise of each subsweep.
//!
//! Port of `Detector._calibrate_offset`, `Detector._calibrate_threshold` and
//! `apply_max_depth_filter` of `acconeer.exptool.a121.algo.obstacle` (Clear BSD, Copyright
//! Acconeer AB).

use a121::Frame;
use num_complex::Complex64;

use super::processor::Geometry;
use super::{DetectorConfig, ObstacleError};
use crate::algo::count_to_f64;
use crate::distance::calibration::loopback_peak_location_m;
use crate::prelude::*;

/// The calibration of one obstacle subsweep.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SubsweepContext {
    /// Amplitude of the mean of the depth-filtered points over all sweeps, then the
    /// largest value within an envelope width. One value per point after the filter.
    pub mean_sweep: Vec<f64>,
    /// Standard deviation of the depth-filtered points over all sweeps. One value per
    /// point after the filter.
    pub std_sweep: Vec<f64>,
}

/// The calibration of one sensor.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorContext {
    /// ID of the sensor.
    pub sensor_id: u8,
    /// Calibration of each obstacle subsweep, without the close proximity subsweep.
    pub subsweeps: Vec<SubsweepContext>,
    /// Mean sensor temperature of the threshold calibration, in degrees Celsius.
    pub reference_temperature: f64,
    /// Distance of the loopback peak, in meters.
    pub loopback_peak_location_m: f64,
}

/// The calibration of all sensors of the detector.
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorContext {
    /// The sensors, in the order of the session.
    pub sensors: Vec<SensorContext>,
}

/// One frame of the threshold calibration.
#[derive(Debug, Clone, Copy)]
pub struct CalibrationFrame<'a> {
    /// Frame of [`DetectorConfig::threshold_session_config`] for the sensor.
    pub frame: Frame<'a>,
    /// Sensor temperature of the frame, in degrees Celsius.
    pub temperature: i16,
}

impl SensorContext {
    /// Calibrates one sensor.
    ///
    /// `offset_frame` is the frame of [`DetectorConfig::offset_session_config`] for the
    /// sensor. `threshold_frames` are the frames of
    /// [`DetectorConfig::threshold_session_config`], with no moving object in the range.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`],
    /// [`ObstacleError::Calibration`] without threshold frames, [`ObstacleError::Filter`]
    /// for a subsweep that the depth filter cannot take, and
    /// [`ObstacleError::FrameLayout`] for a frame that does not fit its config.
    pub fn calibrate(
        config: &DetectorConfig,
        sensor_id: u8,
        offset_frame: &Frame<'_>,
        threshold_frames: &[CalibrationFrame<'_>],
    ) -> Result<Self, ObstacleError> {
        let sensor_config = config.obstacle_sensor_config()?;

        if threshold_frames.is_empty() {
            return Err(ObstacleError::Calibration);
        }

        let sweep_len = usize::try_from(sensor_config.sweep_points()).unwrap_or(usize::MAX);
        let sweeps = usize::from(sensor_config.sweeps_per_frame);

        if threshold_frames
            .iter()
            .any(|f| f.frame.sweep_len() != sweep_len || f.frame.num_sweeps() != sweeps)
        {
            return Err(ObstacleError::FrameLayout);
        }

        let loopback_peak_location_m =
            loopback_peak_location_m(offset_frame).map_err(|_| ObstacleError::FrameLayout)?;
        let subsweeps = Geometry::of(&sensor_config)?
            .iter()
            .map(|geometry| calibrate_subsweep(geometry, threshold_frames))
            .collect::<Result<Vec<_>, _>>()?;
        let temperatures: f64 = threshold_frames
            .iter()
            .map(|f| f64::from(f.temperature))
            .sum();

        Ok(Self {
            sensor_id,
            subsweeps,
            reference_temperature: temperatures / count_to_f64(threshold_frames.len()),
            loopback_peak_location_m,
        })
    }
}

/// Returns the background and the noise of one subsweep over all sweeps of all frames.
fn calibrate_subsweep(
    geometry: &Geometry,
    frames: &[CalibrationFrame<'_>],
) -> Result<SubsweepContext, ObstacleError> {
    let points = geometry.points();
    let mut sweeps: Vec<Vec<Complex64>> = Vec::new();

    for frame in frames {
        for sweep in frame.frame.sweeps() {
            sweeps.push(geometry.depth_filtered(sweep)?);
        }
    }

    let n = count_to_f64(sweeps.len());
    let mean: Vec<Complex64> = (0..points)
        .map(|p| sweeps.iter().map(|s| s[p]).sum::<Complex64>() / n)
        .collect();
    let std_sweep = mean
        .iter()
        .enumerate()
        .map(|(p, m)| (sweeps.iter().map(|s| (s[p] - m).norm_sqr()).sum::<f64>() / n).sqrt())
        .collect();
    let abs_mean: Vec<f64> = mean.iter().map(|m| m.norm()).collect();

    Ok(SubsweepContext {
        mean_sweep: max_depth_filter(&abs_mean, geometry.fwhm_points()),
        std_sweep,
    })
}

/// Returns each value as the largest value from `half` points before it to fewer than
/// `half` points after it, as `apply_max_depth_filter` of the Python tool.
///
/// `half` is the envelope width in points. With `half` 0, the window is empty and the
/// value is negative infinity; the Python tool fails there.
fn max_depth_filter(values: &[f64], half: usize) -> Vec<f64> {
    (0..values.len())
        .map(|i| {
            let window = &values[i.saturating_sub(half)..(i + half).min(values.len())];
            window.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn max_depth_filter_spreads_peaks() {
        // Window [i - 2, i + 2).
        let filtered = max_depth_filter(&[0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0], 2);
        assert_eq!(filtered, [0.0, 0.0, 5.0, 5.0, 5.0, 5.0, 0.0]);
    }

    #[test]
    fn calibration_checks_the_frame_layout() {
        let config = DetectorConfig::default();
        let sensor_config = config.obstacle_sensor_config().unwrap();
        let sweep_len = usize::try_from(sensor_config.sweep_points()).unwrap();
        let spf = usize::from(sensor_config.sweeps_per_frame);
        let offset = vec![a121::Iq::new(0, 0); 50];
        let offset = Frame::new(&offset, 50).unwrap();

        for (sweeps, points) in [(spf - 1, sweep_len), (spf, sweep_len + 1)] {
            let data = vec![a121::Iq::new(1, 0); sweeps * points];
            let frame = CalibrationFrame {
                frame: Frame::new(&data, points).unwrap(),
                temperature: 25,
            };
            assert_eq!(
                SensorContext::calibrate(&config, 1, &offset, &[frame]),
                Err(ObstacleError::FrameLayout),
                "{sweeps} sweeps of {points} points"
            );
        }
    }
}
