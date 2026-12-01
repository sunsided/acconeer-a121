//! The obstacle detector without I/O: an obstacle processor and an optional close
//! proximity processor per sensor.
//!
//! Port of `Detector.start` and `Detector.get_next` of
//! `acconeer.exptool.a121.algo.obstacle._detector` (Clear BSD, Copyright Acconeer AB).

use a121::{Frame, Iq, SensorConfig};

use super::{DetectorConfig, DetectorContext, ObstacleError, Processor, ProcessorResult};
use crate::prelude::*;
use crate::touchless_button::{self, MeasurementType};

/// Output of the detector for one frame of one sensor.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorResult {
    /// Robot speed of [`Detector::update_robot_speed`], in meters per second. The largest
    /// robot speed until the first update.
    pub current_velocity: f64,
    /// Output of the obstacle processor.
    pub processor: ProcessorResult,
    /// An object suddenly appeared close to the sensor. `None` without close proximity
    /// detection.
    pub close_proximity_trig: Option<bool>,
}

/// The close proximity detection of one sensor: a touchless button on the first
/// subsweep.
#[derive(Debug, Clone)]
struct CloseProximity {
    /// The touchless button processor in close range mode.
    processor: touchless_button::Processor,
    /// Points of the close proximity subsweep.
    points: usize,
}

impl CloseProximity {
    /// Creates the processor with the parameters of the Python detector.
    fn new(config: &SensorConfig) -> Result<Self, ObstacleError> {
        let processor_config = touchless_button::ProcessorConfig {
            measurement_type: MeasurementType::CloseRange,
            sensitivity_close: 1.9,
            patience_close: 2,
            calibration_duration_s: 1.0,
            calibration_interval_s: 10.0,
            ..touchless_button::ProcessorConfig::default()
        };
        let processor = touchless_button::Processor::new(config, processor_config)
            .map_err(|_| ObstacleError::Filter)?;

        Ok(Self {
            processor,
            points: usize::try_from(config.sweep_points()).unwrap_or(usize::MAX),
        })
    }
}

/// The detector state of one sensor.
#[derive(Debug, Clone)]
struct SensorDetector {
    /// ID of the sensor.
    sensor_id: u8,
    /// The obstacle processor.
    processor: Processor,
    /// The close proximity processor. `None` without close proximity detection.
    close: Option<CloseProximity>,
}

/// The obstacle detector for one or more sensors with the same config.
#[derive(Debug, Clone)]
pub struct Detector {
    /// One detector per sensor of the context.
    sensors: Vec<SensorDetector>,
    /// Robot speed, in meters per second.
    current_velocity: f64,
}

impl Detector {
    /// Creates the detector for all sensors of a calibration.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`DetectorConfig::sensor_config`] and [`Processor::new`],
    /// [`ObstacleError::Sensors`] if the context has no sensors or repeats one, and
    /// [`ObstacleError::Filter`] if the touchless button processor rejects the close
    /// proximity subsweep.
    pub fn new(config: &DetectorConfig, context: &DetectorContext) -> Result<Self, ObstacleError> {
        let ids: Vec<u8> = context.sensors.iter().map(|s| s.sensor_id).collect();
        super::check_sensor_ids(&ids)?;

        let obstacle_config = config.obstacle_sensor_config()?;
        let close_config = config.close_proximity_sensor_config()?;
        let sensors = context
            .sensors
            .iter()
            .map(|sensor| {
                Ok(SensorDetector {
                    sensor_id: sensor.sensor_id,
                    processor: Processor::new(
                        &obstacle_config,
                        config.processor_config(),
                        sensor,
                        config.update_rate,
                    )?,
                    close: close_config.as_ref().map(CloseProximity::new).transpose()?,
                })
            })
            .collect::<Result<Vec<_>, ObstacleError>>()?;

        Ok(Self {
            sensors,
            current_velocity: config.max_robot_speed,
        })
    }

    /// Sets the robot speed that the results report, in meters per second.
    pub fn update_robot_speed(&mut self, velocity_mps: f64) {
        self.current_velocity = velocity_mps;
    }

    /// Processes one frame of sensor `sensor_id`. `temperature` is the sensor temperature
    /// of the frame, in degrees Celsius.
    ///
    /// # Errors
    ///
    /// Returns [`ObstacleError::Sensors`] for a sensor without calibration, and
    /// [`ObstacleError::FrameLayout`] if the frame does not fit the config.
    pub fn process(
        &mut self,
        sensor_id: u8,
        frame: &Frame<'_>,
        temperature: i16,
    ) -> Result<DetectorResult, ObstacleError> {
        let sensor = self
            .sensors
            .iter_mut()
            .find(|s| s.sensor_id == sensor_id)
            .ok_or(ObstacleError::Sensors)?;

        let (processor, close_proximity_trig) = match &mut sensor.close {
            None => (sensor.processor.process(frame, temperature)?, None),
            Some(close) => {
                let (first, rest) = split_frame(frame, close.points)?;
                let first = Frame::new(&first, close.points).ok_or(ObstacleError::FrameLayout)?;
                let rest_len = frame.sweep_len() - close.points;
                let rest = Frame::new(&rest, rest_len).ok_or(ObstacleError::FrameLayout)?;
                let detection = close
                    .processor
                    .process(&first)
                    .map_err(|_| ObstacleError::FrameLayout)?
                    .close
                    .is_some_and(|c| c.detection);

                (
                    sensor.processor.process(&rest, temperature)?,
                    Some(detection),
                )
            }
        };

        Ok(DetectorResult {
            current_velocity: self.current_velocity,
            processor,
            close_proximity_trig,
        })
    }

    /// Returns the angle of an obstacle from its measured speed, in radians.
    ///
    /// A robot that moves forward has a positive speed. An object that comes closer has a
    /// negative measured speed. An object straight ahead thus has an angle close to 0. A
    /// measured speed above the robot speed gives NaN.
    #[must_use]
    pub fn obstacle_angle(v_current: f64, v_measured: f64) -> f64 {
        (-v_measured / v_current).acos()
    }
}

/// Splits each sweep of a frame into its first `points` and the rest.
fn split_frame(frame: &Frame<'_>, points: usize) -> Result<(Vec<Iq>, Vec<Iq>), ObstacleError> {
    if points == 0 || frame.sweep_len() <= points {
        return Err(ObstacleError::FrameLayout);
    }

    let mut first = Vec::with_capacity(frame.num_sweeps() * points);
    let mut rest = Vec::with_capacity(frame.num_sweeps() * (frame.sweep_len() - points));

    for sweep in frame.sweeps() {
        let (a, b) = sweep.split_at(points);
        first.extend_from_slice(a);
        rest.extend_from_slice(b);
    }

    Ok((first, rest))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn split_frame_splits_each_sweep() {
        let data: Vec<Iq> = (0..12).map(|i| Iq::new(i, 0)).collect();
        let frame = Frame::new(&data, 4).unwrap();
        let (first, rest) = split_frame(&frame, 1).unwrap();
        assert_eq!(first.iter().map(|iq| iq.re).collect::<Vec<_>>(), [0, 4, 8]);
        assert_eq!(rest.len(), 9);
        assert_eq!(rest[3].re, 5);
        assert_eq!(split_frame(&frame, 4), Err(ObstacleError::FrameLayout));
        assert_eq!(split_frame(&frame, 0), Err(ObstacleError::FrameLayout));
    }
}
