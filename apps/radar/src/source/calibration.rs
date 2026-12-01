//! Calibration of the distance detector on a live Exploration Server.
//!
//! The steps follow [`distance::Detector`]: offset, noise, close range (if the range needs
//! it) and recorded threshold (if a processor uses it). Each step sets up its own session,
//! measures and stops. Then the detector session starts.
//!
//! ```mermaid
//! flowchart LR
//!     Offset[offset session: 1 frame] --> Noise[noise session: 1 frame]
//!     Noise --> Close{close range?}
//!     Close -- yes --> Leakage[detector session: 1 frame]
//!     Close -- no --> Recorded{recorded threshold?}
//!     Leakage --> Recorded
//!     Recorded -- yes --> Threshold[detector session: N frames]
//!     Recorded -- no --> Start[detector session: stream]
//!     Threshold --> Start
//! ```

use a121::SessionConfig;
use a121::exploration::{Client, Link, Measurement, XM125_SENSOR_ID};
use a121_dsp::distance::{self, DetectorContext, GroupFrame};

use super::ticks_per_second;
use crate::detector::DetectorSetup;
use crate::{Error, Setup};

/// Runs the calibration steps of the distance detector, then sets up and starts its
/// session.
///
/// The scene in front of the sensor must be still. The close range step also needs free
/// space in front of the sensor.
pub(super) fn start_distance<L: Link>(
    client: &mut Client<L>,
    config: &distance::DetectorConfig,
) -> Result<Setup, Error> {
    let detector = distance::Detector::new(config.clone(), &[XM125_SENSOR_ID])?;
    let session = detector.session_config().clone();
    let mut context = DetectorContext::default();

    let offset = measure(client, &detector.offset_session_config()?, 1)?;
    let base_step_length_m = base_step_length_m(client)?;
    let offset_frames = group_frames(first(&offset)?);
    let offset_frame = offset_frames
        .first()
        .ok_or_else(|| Error::Format("offset measurement without frames".into()))?;
    detector.calibrate_offset(&mut context, XM125_SENSOR_ID, &offset_frame.frame)?;

    let noise = measure(client, &detector.noise_session_config(), 1)?;
    detector.calibrate_noise(&mut context, XM125_SENSOR_ID, &group_frames(first(&noise)?))?;

    if detector.needs_close_range_calibration() {
        let leakage = measure(client, &session, 1)?;
        detector.calibrate_close_range(
            &mut context,
            XM125_SENSOR_ID,
            base_step_length_m,
            &group_frames(first(&leakage)?),
        )?;
    }

    if detector.needs_recorded_threshold_calibration() {
        let frames = config.num_frames_in_recorded_threshold;
        record_threshold(client, &detector, &mut context, base_step_length_m, frames)?;
    }

    start_detector_session(client, session, config, context)
}

/// Measures the recorded threshold over `frames` measurements, at least 2.
fn record_threshold<L: Link>(
    client: &mut Client<L>,
    detector: &distance::Detector,
    context: &mut DetectorContext,
    base_step_length_m: f64,
    frames: u16,
) -> Result<(), Error> {
    // `finish` needs two measurements or more for a noise estimate.
    let count = usize::from(frames.max(2));
    let measurements = measure(client, detector.session_config(), count)?;
    let mut recorder =
        detector.recorded_threshold_recorder(context, XM125_SENSOR_ID, base_step_length_m)?;

    for measurement in &measurements {
        recorder.add(&group_frames(measurement))?;
    }

    recorder.finish(context)?;

    Ok(())
}

/// Sets up the detector session, starts streaming and returns the setup.
fn start_detector_session<L: Link>(
    client: &mut Client<L>,
    session: SessionConfig,
    config: &distance::DetectorConfig,
    context: DetectorContext,
) -> Result<Setup, Error> {
    let metadata = client
        .setup(&session)?
        .first()
        .and_then(|group| group.first())
        .cloned()
        .ok_or_else(|| Error::Format("setup without metadata".into()))?;
    client.start()?;

    Ok(Setup {
        session,
        metadata,
        ticks_per_second: ticks_per_second(client),
        detector: Some(DetectorSetup::Distance {
            config: config.clone(),
            context: Box::new(context),
        }),
    })
}

/// Sets up `session`, measures `count` times and stops.
///
/// The client stops also after a failed measurement. The measurement error has priority
/// over a stop error.
fn measure<L: Link>(
    client: &mut Client<L>,
    session: &SessionConfig,
    count: usize,
) -> Result<Vec<Measurement>, Error> {
    client.setup(session)?;
    client.start()?;
    let measurements = (0..count)
        .map(|_| client.next_measurement())
        .collect::<Result<Vec<_>, _>>();
    let stopped = client.stop();

    let measurements = measurements?;
    stopped?;

    Ok(measurements)
}

/// Returns the first measurement of a list.
fn first(measurements: &[Measurement]) -> Result<&Measurement, Error> {
    measurements
        .first()
        .ok_or_else(|| Error::Format("calibration without measurements".into()))
}

/// Returns the base step length of the set-up session, in meters.
fn base_step_length_m<L: Link>(client: &Client<L>) -> Result<f64, Error> {
    client
        .metadata()
        .map(|m| f64::from(m.base_step_length_m))
        .ok_or_else(|| Error::Format("setup without metadata".into()))
}

/// Returns the frames of sensor [`XM125_SENSOR_ID`] in each group of a measurement.
fn group_frames(measurement: &Measurement) -> Vec<GroupFrame<'_>> {
    measurement
        .groups()
        .iter()
        .filter_map(|group| group.iter().find(|r| r.sensor_id == XM125_SENSOR_ID))
        .map(|result| GroupFrame {
            frame: result.frame(),
            info: result.info,
        })
        .collect()
}
