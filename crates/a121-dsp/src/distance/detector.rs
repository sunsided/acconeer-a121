//! The distance detector without I/O: session configs out, frames in.
//!
//! Port of `acconeer.exptool.a121.algo.distance._detector` (Clear BSD, Copyright Acconeer
//! AB). The Python detector drives a client. This one returns the session configs to set
//! up, and takes the frames that the caller measures with them.
//!
//! The calibration order of the Python tool:
//!
//! 1. Offset: measure [`Detector::offset_session_config`] once, then call
//!    [`Detector::calibrate_offset`] per sensor.
//! 2. Noise: measure [`Detector::noise_session_config`] once, then call
//!    [`Detector::calibrate_noise`] per sensor.
//! 3. Close range, if [`Detector::needs_close_range_calibration`]: measure the detector
//!    session once with free space in front of the sensor, then call
//!    [`Detector::calibrate_close_range`].
//! 4. Recorded threshold, if [`Detector::needs_recorded_threshold_calibration`]: measure the
//!    detector session [`DetectorConfig::num_frames_in_recorded_threshold`] times and feed
//!    the frames to a [`Detector::recorded_threshold_recorder`].
//!
//! Then [`Detector::start`] with the context and [`Detector::process`] each measurement.

use a121::{SessionConfig, SubsweepConfig};
use num_complex::Complex64;

use super::aggregator::{AggregatorResult, GroupFrame};
use super::calibration::{
    DetectorContext, SensorContext, bg_noise_std, loopback_peak_location_m, noise_session_config,
    offset_sensor_config,
};
use super::translation::{self, ProcessorSpec};
use super::{
    Aggregator, DetectorConfig, DistanceError, MeasurementType, ProcessorMode, ProcessorOutput,
    ThresholdMethod,
};
use crate::algo::PeakSortingMethod;
use crate::prelude::*;

/// Result of the distance detector for one sensor.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectorResult {
    /// Distances in meters, in the configured order.
    pub distances: Vec<f64>,
    /// Strengths in dB, one per distance.
    pub strengths: Vec<f64>,
    /// An object is close to the start of the range, but outside of it.
    pub near_edge_status: bool,
    /// The sensor needs a new calibration, followed by [`Detector::calibrate_offset`].
    pub calibration_needed: bool,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
    /// Output of each processor.
    pub processor_results: Vec<ProcessorOutput>,
}

/// The distance detector for one or more sensors with the same config.
#[derive(Debug, Clone)]
pub struct Detector {
    /// Detector configuration.
    config: DetectorConfig,
    /// Sensors of the detector.
    sensor_ids: Vec<u8>,
    /// Session config of the measurement.
    session: SessionConfig,
    /// One spec per processor.
    specs: Vec<ProcessorSpec>,
    /// One aggregator per sensor after [`Detector::start`].
    aggregators: Vec<(u8, Aggregator)>,
}

impl Detector {
    /// Creates a detector for the sensors `sensor_ids`.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`translation::session_config`].
    pub fn new(config: DetectorConfig, sensor_ids: &[u8]) -> Result<Self, DistanceError> {
        let session = translation::session_config(&config, sensor_ids)?;
        let specs = translation::processor_specs(
            &config,
            translation::num_far_subsweeps(&session, &config),
        );

        Ok(Self {
            config,
            sensor_ids: sensor_ids.to_vec(),
            session,
            specs,
            aggregators: Vec::new(),
        })
    }

    /// Returns the session config of the measurement.
    #[must_use]
    pub fn session_config(&self) -> &SessionConfig {
        &self.session
    }

    /// Returns the processor specs.
    #[must_use]
    pub fn specs(&self) -> &[ProcessorSpec] {
        &self.specs
    }

    /// Returns the session config of the offset calibration: one group with all sensors.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::SessionCapacity`] for more than 5 sensors.
    pub fn offset_session_config(&self) -> Result<SessionConfig, DistanceError> {
        let mut session = SessionConfig::default();
        let mut group = a121::SensorGroup::new();

        for &sensor_id in &self.sensor_ids {
            group
                .push(a121::SensorEntry {
                    sensor_id,
                    config: offset_sensor_config(),
                })
                .map_err(|_| DistanceError::SessionCapacity)?;
        }

        session
            .groups
            .push(group)
            .map_err(|_| DistanceError::SessionCapacity)?;

        Ok(session)
    }

    /// Returns the session config of the noise calibration.
    #[must_use]
    pub fn noise_session_config(&self) -> SessionConfig {
        noise_session_config(&self.session)
    }

    /// Returns `true` if the detector measures close range and needs its calibration.
    #[must_use]
    pub fn needs_close_range_calibration(&self) -> bool {
        self.specs
            .iter()
            .any(|s| s.processor_config.measurement_type == MeasurementType::CloseRange)
    }

    /// Returns `true` if a processor uses the recorded threshold.
    #[must_use]
    pub fn needs_recorded_threshold_calibration(&self) -> bool {
        self.specs
            .iter()
            .any(|s| s.processor_config.threshold_method == ThresholdMethod::Recorded)
    }

    /// Stores the loopback peak location of one sensor from its offset calibration frame.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`loopback_peak_location_m`].
    pub fn calibrate_offset(
        &self,
        context: &mut DetectorContext,
        sensor_id: u8,
        frame: &a121::Frame<'_>,
    ) -> Result<(), DistanceError> {
        context.sensor_mut(sensor_id).loopback_peak_location_m =
            Some(loopback_peak_location_m(frame)?);

        Ok(())
    }

    /// Stores the noise deviation of one sensor from its noise calibration frames, one per
    /// group of [`Detector::noise_session_config`].
    ///
    /// It also marks the context as calibrated with the session config of this detector.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::GroupCount`] if a group frame is missing,
    /// [`DistanceError::FrameLayout`] if a frame is too short, and the errors of
    /// [`bg_noise_std`].
    pub fn calibrate_noise(
        &self,
        context: &mut DetectorContext,
        sensor_id: u8,
        frames: &[GroupFrame<'_>],
    ) -> Result<(), DistanceError> {
        let noise_session = self.noise_session_config();
        let mut per_spec = Vec::with_capacity(self.specs.len());

        for spec in &self.specs {
            let detector_subsweeps = self.subsweeps(spec.group_index, sensor_id)?;
            let noise_subsweeps = sensor_subsweeps(&noise_session, spec.group_index, sensor_id)?;
            let frame = frames
                .get(spec.group_index)
                .ok_or(DistanceError::GroupCount)?;
            let mut stds = Vec::new();

            for &index in &spec.subsweep_indexes {
                let subsweep = detector_subsweeps
                    .get(index)
                    .ok_or(DistanceError::Subsweeps)?;

                if !subsweep.enable_loopback {
                    let sweep = first_sweep_of_subsweep(&frame.frame, noise_subsweeps, index)?;
                    stds.push(bg_noise_std(&sweep, subsweep)?);
                }
            }

            per_spec.push(stds);
        }

        context.sensor_mut(sensor_id).bg_noise_std = Some(per_spec);
        context.session_config = Some(self.session.clone());

        Ok(())
    }

    /// Stores the direct leakage of one sensor from one measurement of the detector session
    /// with free space in front of the sensor.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::Subsweeps`] without a close range spec, and the errors of
    /// [`Aggregator::new`] and [`Aggregator::process`].
    pub fn calibrate_close_range(
        &self,
        context: &mut DetectorContext,
        sensor_id: u8,
        base_step_length_m: f64,
        frames: &[GroupFrame<'_>],
    ) -> Result<(), DistanceError> {
        let specs: Vec<ProcessorSpec> = self
            .specs
            .iter()
            .filter(|s| s.processor_config.measurement_type == MeasurementType::CloseRange)
            .cloned()
            .map(|s| with_mode(s, ProcessorMode::LeakageCalibration))
            .collect();

        if specs.len() != 1 {
            return Err(DistanceError::Subsweeps);
        }

        let mut aggregator = Aggregator::new(
            &self.session,
            sensor_id,
            base_step_length_m,
            &specs,
            vec![super::ProcessorContext::default()],
            PeakSortingMethod::default(),
        )?;
        let result = aggregator.process(frames)?;

        let Some(ProcessorOutput::Leakage {
            direct_leakage,
            phase_jitter_comp_reference,
        }) = result.processor_results.into_iter().next()
        else {
            return Err(DistanceError::MissingContext);
        };

        let sensor = context.sensor_mut(sensor_id);
        sensor.direct_leakage = Some(direct_leakage);
        sensor.phase_jitter_comp_ref = Some(phase_jitter_comp_reference);

        Ok(())
    }

    /// Returns a recorder for the recorded threshold of one sensor.
    ///
    /// The context of the sensor must hold the noise calibration and, for close range, the
    /// close range calibration.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::UnknownSensor`] without a context for the sensor, and the
    /// errors of [`Aggregator::new`].
    pub fn recorded_threshold_recorder(
        &self,
        context: &DetectorContext,
        sensor_id: u8,
        base_step_length_m: f64,
    ) -> Result<RecordedThresholdRecorder, DistanceError> {
        let sensor = context
            .sensor(sensor_id)
            .ok_or(DistanceError::UnknownSensor)?;
        let calibration_context = SensorContext {
            sensor_id,
            bg_noise_std: sensor.bg_noise_std.clone(),
            direct_leakage: sensor.direct_leakage.clone(),
            phase_jitter_comp_ref: sensor.phase_jitter_comp_ref.clone(),
            ..SensorContext::default()
        };
        let specs: Vec<ProcessorSpec> = self
            .specs
            .iter()
            .cloned()
            .map(|s| with_mode(s, ProcessorMode::RecordedThresholdCalibration))
            .collect();

        Ok(RecordedThresholdRecorder {
            sensor_id,
            aggregator: Aggregator::new(
                &self.session,
                sensor_id,
                base_step_length_m,
                &specs,
                calibration_context.processor_contexts(specs.len()),
                PeakSortingMethod::default(),
            )?,
            last: None,
        })
    }

    /// Sets up one aggregator per sensor from the calibration context.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::ConfigMismatch`] if the context was calibrated with another
    /// session config, [`DistanceError::MissingContext`] if a sensor lacks its offset or
    /// noise calibration, and the errors of [`Aggregator::new`].
    pub fn start(
        &mut self,
        context: &DetectorContext,
        base_step_length_m: f64,
    ) -> Result<(), DistanceError> {
        if context.session_config.as_ref() != Some(&self.session) {
            return Err(DistanceError::ConfigMismatch);
        }

        let mut aggregators = Vec::with_capacity(self.sensor_ids.len());

        for &sensor_id in &self.sensor_ids {
            let sensor = context
                .sensor(sensor_id)
                .filter(|s| s.loopback_peak_location_m.is_some() && s.bg_noise_std.is_some())
                .ok_or(DistanceError::MissingContext)?;
            let aggregator = Aggregator::new(
                &self.session,
                sensor_id,
                base_step_length_m,
                &self.specs,
                sensor.processor_contexts(self.specs.len()),
                self.config.peak_sorting_method,
            )?;
            aggregators.push((sensor_id, aggregator));
        }

        self.aggregators = aggregators;

        Ok(())
    }

    /// Processes one measurement of sensor `sensor_id`: one frame per group.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::UnknownSensor`] before [`Detector::start`] or for a sensor
    /// of another detector, [`DistanceError::GroupCount`] if a group frame is missing, and
    /// the errors of [`Aggregator::process`].
    pub fn process(
        &mut self,
        sensor_id: u8,
        frames: &[GroupFrame<'_>],
    ) -> Result<DetectorResult, DistanceError> {
        let (_, aggregator) = self
            .aggregators
            .iter_mut()
            .find(|(id, _)| *id == sensor_id)
            .ok_or(DistanceError::UnknownSensor)?;
        let info = frames.first().ok_or(DistanceError::GroupCount)?.info;
        let result = aggregator.process(frames)?;

        Ok(DetectorResult {
            distances: result.estimated_distances,
            strengths: result.estimated_strengths,
            near_edge_status: result.near_edge_status,
            calibration_needed: info.calibration_needed,
            temperature: info.temperature,
            processor_results: result.processor_results,
        })
    }

    /// Returns the subsweeps of sensor `sensor_id` in group `group` of the detector session.
    fn subsweeps(&self, group: usize, sensor_id: u8) -> Result<&[SubsweepConfig], DistanceError> {
        sensor_subsweeps(&self.session, group, sensor_id)
    }
}

/// Records the recorded threshold of one sensor over several measurements.
#[derive(Debug, Clone)]
pub struct RecordedThresholdRecorder {
    /// ID of the sensor.
    sensor_id: u8,
    /// Processors in recorded threshold calibration mode.
    aggregator: Aggregator,
    /// Result and temperature of the last measurement.
    last: Option<(AggregatorResult, i16)>,
}

impl RecordedThresholdRecorder {
    /// Adds one measurement: one frame per group.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`Aggregator::process`].
    pub fn add(&mut self, frames: &[GroupFrame<'_>]) -> Result<(), DistanceError> {
        let temperature = frames
            .first()
            .ok_or(DistanceError::GroupCount)?
            .info
            .temperature;
        self.last = Some((self.aggregator.process(frames)?, temperature));

        Ok(())
    }

    /// Stores the recorded threshold in the context. The reference temperature is the
    /// temperature of the last measurement.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::MissingContext`] after fewer than 2 measurements.
    pub fn finish(self, context: &mut DetectorContext) -> Result<(), DistanceError> {
        let (result, temperature) = self.last.ok_or(DistanceError::MissingContext)?;
        let mut means = Vec::new();
        let mut stds = Vec::new();

        for output in result.processor_results {
            let ProcessorOutput::RecordedThreshold {
                mean_sweep,
                noise_std: Some(noise_std),
            } = output
            else {
                return Err(DistanceError::MissingContext);
            };
            means.push(mean_sweep);
            stds.push(noise_std);
        }

        let sensor = context.sensor_mut(self.sensor_id);
        sensor.recorded_threshold_mean_sweep = Some(means);
        sensor.recorded_threshold_noise_std = Some(stds);
        sensor.reference_temperature = Some(temperature);

        Ok(())
    }
}

/// Returns `spec` with the processor mode `mode`.
fn with_mode(mut spec: ProcessorSpec, mode: ProcessorMode) -> ProcessorSpec {
    spec.processor_config.processor_mode = mode;
    spec
}

/// Returns the subsweeps of sensor `sensor_id` in group `group` of `session`.
fn sensor_subsweeps(
    session: &SessionConfig,
    group: usize,
    sensor_id: u8,
) -> Result<&[SubsweepConfig], DistanceError> {
    session
        .groups
        .get(group)
        .and_then(|g| g.iter().find(|e| e.sensor_id == sensor_id))
        .map(|e| e.config.subsweeps.as_slice())
        .ok_or(DistanceError::UnknownSensor)
}

/// Returns the first sweep of subsweep `index` of a frame with the layout `subsweeps`.
fn first_sweep_of_subsweep(
    frame: &a121::Frame<'_>,
    subsweeps: &[SubsweepConfig],
    index: usize,
) -> Result<Vec<Complex64>, DistanceError> {
    let start: usize = subsweeps
        .iter()
        .take(index)
        .map(|s| usize::from(s.num_points))
        .sum();
    let len = usize::from(
        subsweeps
            .get(index)
            .ok_or(DistanceError::Subsweeps)?
            .num_points,
    );

    Ok(frame
        .sweep(0)
        .and_then(|sweep| sweep.get(start..start + len))
        .ok_or(DistanceError::FrameLayout)?
        .iter()
        .map(|iq| Complex64::new(f64::from(iq.re), f64::from(iq.im)))
        .collect())
}
