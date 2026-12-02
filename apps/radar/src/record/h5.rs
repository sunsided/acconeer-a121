//! Reader for Acconeer Exploration Tool (exptool) `.h5` recordings.
//!
//! exptool 7 writes this layout (all JSON as variable-length UTF-8 strings):
//!
//! ```text
//! /generation                     "a121"
//! /server_info                    JSON, holds ticks_per_second
//! /uuid, /timestamp, /lib_version, /client_info   (not read)
//! /sessions/session_N/            (older files: /session for session 0)
//!     session_config              JSON: groups of {sensor ID: sensor config}, update_rate
//!     group_i/entry_j/
//!         sensor_id               int64
//!         metadata                JSON
//!         result/
//!             data_saturated, frame_delayed, calibration_needed   bool [frames]
//!             temperature, tick   int64 [frames]
//!             frame               {real: int16, imag: int16} [frames, sweeps, points]
//!     calibrations/, algo/        (not read)
//! ```
//!
//! The reader plays session 0 only. Each measurement holds the frames of all entries, in
//! group and entry order, like the measurements of a live source. The setup holds the
//! metadata of the first entry of the first group; [`Reader::metadata`] holds the metadata
//! of all entries.
//!
//! exptool stores unwrapped ticks. The reader stores them modulo 2^32, like the raw
//! server tick.
//!
//! shortcut: sessions after the first, stored calibrations, algorithm (detector) config
//! and client info are not read; the replay runs the range-Doppler pipeline. Map the
//! `algo` group when a replay must run an exptool detector.

use a121::{Iq, Metadata, ResultInfo, SensorEntry, SensorGroup, SessionConfig};
use hdf5::types::VarLenUnicode;
use hdf5::{Dataset, File, Group, H5Type};
use serde::Deserialize;
use serde_json::Value;

use super::{MAX_FRAME_POINTS, Recording};
use crate::source::{SensorFrame, SessionFrames};
use crate::{Error, Setup};

mod exptool;

/// Value of the `generation` dataset in an A121 recording.
const GENERATION: &str = "a121";

/// One IQ point as exptool stores it (`INT_16_COMPLEX`).
#[derive(H5Type, Debug, Clone, Copy)]
#[repr(C)]
struct ComplexI16 {
    /// In-phase part.
    real: i16,
    /// Quadrature part.
    imag: i16,
}

/// The part of the exptool server info that the reader uses.
#[derive(Deserialize)]
struct ServerInfo {
    /// Number of tick units per second.
    ticks_per_second: u32,
}

/// The result datasets of one group entry.
struct EntryResults {
    /// `true` if the sensor saturated in the frame.
    data_saturated: Dataset,
    /// `true` if the frame was late.
    frame_delayed: Dataset,
    /// `true` if the sensor asked for a new calibration.
    calibration_needed: Dataset,
    /// Sensor temperature in degrees Celsius.
    temperature: Dataset,
    /// Unwrapped server tick.
    tick: Dataset,
    /// IQ points, shape `[frames, sweeps, points]`.
    frame: Dataset,
}

/// The decoded content of a session group.
struct Session {
    /// The session config, with the sensors of each group in entry order.
    config: SessionConfig,
    /// The metadata of each entry, in group and entry order.
    metadata: Vec<Vec<Metadata>>,
    /// The results of each entry, in group and entry order.
    results: Vec<Vec<EntryResults>>,
}

/// Reads the frames of an exptool recording.
pub struct Reader {
    /// The session setup, made from the first session of the file.
    setup: Setup,
    /// The metadata of each entry, in the group and entry order of the session config.
    metadata: Vec<Vec<Metadata>>,
    /// The results of each entry, in the group and entry order of the session config.
    results: Vec<Vec<EntryResults>>,
    /// Number of measurements in the session.
    len: usize,
    /// Index of the next measurement.
    next: usize,
    /// Keeps the file open while the datasets are in use.
    _file: File,
}

impl Reader {
    /// Opens an exptool recording and reads the setup of its first session.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Hdf5`] if the file is not a valid HDF5 file or lacks a dataset, and
    /// [`Error::Format`] if it is not an A121 recording, its JSON does not decode, its
    /// session config is not valid, or the result datasets do not match the metadata.
    pub fn open(path: &std::path::Path) -> Result<Self, Error> {
        let file = File::open(path)?;
        check_generation(&file)?;

        let server_info: ServerInfo = exptool::decode(
            exptool::parse(&string(&file, "server_info")?, "server info")?,
            "server info",
        )?;
        let session = first_session(&file)?;
        let Session {
            config,
            metadata,
            results,
        } = read_session(&session)?;
        let len = measurement_count(&metadata, &results)?;

        let setup = Setup {
            session: config,
            metadata: metadata
                .first()
                .and_then(|group| group.first())
                .cloned()
                .ok_or_else(|| Error::Format("session without sensors".into()))?,
            ticks_per_second: server_info.ticks_per_second,
            detector: None,
        };

        Ok(Self {
            setup,
            metadata,
            results,
            len,
            next: 0,
            _file: file,
        })
    }

    /// Returns the metadata of each sensor, in the group and sensor order of
    /// [`Setup::session`].
    #[must_use]
    pub fn metadata(&self) -> &[Vec<Metadata>] {
        &self.metadata
    }

    /// Returns the number of measurements in the recording.
    #[must_use]
    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` if the recording has no measurements.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl Recording for Reader {
    fn setup(&self) -> &Setup {
        &self.setup
    }

    fn next_measurement(&mut self) -> Result<SessionFrames, Error> {
        if self.next >= self.len {
            return Err(Error::EndOfRecording);
        }

        let measurement = self
            .results
            .iter()
            .map(|group| {
                group
                    .iter()
                    .map(|results| results.read(self.next))
                    .collect::<Result<Vec<SensorFrame>, Error>>()
            })
            .collect::<Result<SessionFrames, Error>>()?;
        self.next += 1;

        Ok(measurement)
    }

    fn rewind(&mut self) -> Result<(), Error> {
        self.next = 0;
        Ok(())
    }
}

impl EntryResults {
    /// Opens the result datasets of an entry group.
    fn open(entry: &Group) -> Result<Self, Error> {
        let result = entry.group("result")?;

        Ok(Self {
            data_saturated: result.dataset("data_saturated")?,
            frame_delayed: result.dataset("frame_delayed")?,
            calibration_needed: result.dataset("calibration_needed")?,
            temperature: result.dataset("temperature")?,
            tick: result.dataset("tick")?,
            frame: result.dataset("frame")?,
        })
    }

    /// Reads the result info and the IQ points (sweep-major) of measurement `index`.
    fn read(&self, index: usize) -> Result<(ResultInfo, Vec<Iq>), Error> {
        let temperature = element::<i64>(&self.temperature, index)?;
        let info = ResultInfo {
            tick: raw_tick(element(&self.tick, index)?),
            data_saturated: element(&self.data_saturated, index)?,
            frame_delayed: element(&self.frame_delayed, index)?,
            calibration_needed: element(&self.calibration_needed, index)?,
            temperature: i16::try_from(temperature)
                .map_err(|_| Error::Format(format!("temperature {temperature} out of range")))?,
        };
        let data = self
            .frame
            .read_slice_2d::<ComplexI16, _>((index, .., ..))?
            .iter()
            .map(|point| Iq::new(point.real, point.imag))
            .collect();

        Ok((info, data))
    }
}

/// Checks that the file is an A121 recording.
fn check_generation(file: &File) -> Result<(), Error> {
    let generation = string(file, "generation")?;
    if generation != GENERATION {
        return Err(Error::Format(format!(
            "exptool recording of generation {generation}, not {GENERATION}"
        )));
    }

    Ok(())
}

/// Returns the group of session 0. Older files call it `session`.
fn first_session(file: &File) -> Result<Group, Error> {
    for name in ["sessions/session_0", "session"] {
        if file.link_exists(name) {
            return Ok(file.group(name)?);
        }
    }

    Err(Error::Format("exptool recording without a session".into()))
}

/// Reads the session config, and the metadata and the results of all entries.
///
/// The sensor order of a group comes from the `sensor_id` datasets of its entries, because
/// a JSON object has no defined key order.
fn read_session(session: &Group) -> Result<Session, Error> {
    let json = exptool::parse(&string(session, "session_config")?, "session config")?;
    let groups = json
        .get("groups")
        .and_then(Value::as_array)
        .ok_or_else(|| Error::Format("session config without groups".into()))?;

    let update_rate = json.get("update_rate").cloned().unwrap_or(Value::Null);
    let mut config = SessionConfig {
        update_rate: exptool::decode(update_rate, "update rate")?,
        ..SessionConfig::default()
    };
    let mut metadata = Vec::with_capacity(groups.len());
    let mut results = Vec::with_capacity(groups.len());

    for (index, group_json) in groups.iter().enumerate() {
        let group = session.group(&format!("group_{index}"))?;
        let (sensors, group_metadata) = read_group(&group, group_json)?;
        let group_results = (0..sensors.len())
            .map(|entry| EntryResults::open(&group.group(&format!("entry_{entry}"))?))
            .collect::<Result<Vec<_>, Error>>()?;
        config
            .groups
            .push(sensors)
            .map_err(|_| Error::Format("session with too many groups".into()))?;
        metadata.push(group_metadata);
        results.push(group_results);
    }

    config
        .validate()
        .map_err(|e| Error::Format(format!("invalid session config: {e}")))?;

    Ok(Session {
        config,
        metadata,
        results,
    })
}

/// Reads the sensors and their metadata of one group, in entry order.
fn read_group(group: &Group, json: &Value) -> Result<(SensorGroup, Vec<Metadata>), Error> {
    let count = json
        .as_object()
        .map(serde_json::Map::len)
        .ok_or_else(|| Error::Format("session config group is not an object".into()))?;

    let mut sensors = SensorGroup::new();
    let mut metadata = Vec::with_capacity(count);

    for index in 0..count {
        let entry = group.group(&format!("entry_{index}"))?;
        let sensor_id = entry.dataset("sensor_id")?.read_scalar::<i64>()?;
        let sensor_id = u8::try_from(sensor_id)
            .map_err(|_| Error::Format(format!("sensor ID {sensor_id} out of range")))?;

        sensors
            .push(SensorEntry {
                sensor_id,
                config: exptool::sensor_config(json, sensor_id)?,
            })
            .map_err(|_| Error::Format("group with too many sensors".into()))?;
        metadata.push(exptool::metadata(&string(&entry, "metadata")?)?);
    }

    Ok((sensors, metadata))
}

/// Returns the number of measurements, and checks the result datasets against the
/// metadata.
///
/// # Errors
///
/// Returns [`Error::Format`] if a group has no sensors, the entries hold different
/// numbers of frames, or a frame dataset does not have the shape `[frames, sweeps,
/// points]` of its metadata.
fn measurement_count(
    metadata: &[Vec<Metadata>],
    results: &[Vec<EntryResults>],
) -> Result<usize, Error> {
    let mut count = None;

    for (group_metadata, group_results) in metadata.iter().zip(results) {
        if group_results.is_empty() || group_results.len() != group_metadata.len() {
            return Err(Error::Format("group without sensors".into()));
        }

        for (meta, results) in group_metadata.iter().zip(group_results) {
            count = Some(entry_frame_count(meta, results, count)?);
        }
    }

    count.ok_or_else(|| Error::Format("session without groups".into()))
}

/// Checks the result datasets of one entry against its metadata and against the frame
/// count of the entries before (`count`), and returns its frame count.
fn entry_frame_count(
    meta: &Metadata,
    results: &EntryResults,
    count: Option<usize>,
) -> Result<usize, Error> {
    let frames = check_frame_shape(&results.frame.shape(), meta)?;

    for dataset in [
        &results.data_saturated,
        &results.frame_delayed,
        &results.calibration_needed,
        &results.temperature,
        &results.tick,
    ] {
        if dataset.shape() != [frames] {
            return Err(Error::Format("result datasets of different lengths".into()));
        }
    }

    if count.is_some_and(|count| count != frames) {
        return Err(Error::Format("entries with different frame counts".into()));
    }

    Ok(frames)
}

/// Checks the shape of a frame dataset against its metadata and returns the frame count.
fn check_frame_shape(shape: &[usize], meta: &Metadata) -> Result<usize, Error> {
    let &[frames, sweeps, points] = shape else {
        return Err(Error::Format(format!("frame dataset of shape {shape:?}")));
    };

    let expected = (
        usize::try_from(meta.sweeps_per_frame()),
        usize::try_from(meta.sweep_data_length),
    );
    // Bound the points of one read by the dataset shape, which sets the allocation.
    let fits = sweeps
        .checked_mul(points)
        .and_then(|n| u32::try_from(n).ok())
        .is_some_and(|n| n <= MAX_FRAME_POINTS);
    if !fits || expected != (Ok(sweeps), Ok(points)) {
        return Err(Error::Format(format!(
            "frame dataset of shape {shape:?} does not match the metadata"
        )));
    }

    Ok(frames)
}

/// Reads element `index` of a one-dimensional dataset.
fn element<T: H5Type + Copy>(dataset: &Dataset, index: usize) -> Result<T, Error> {
    dataset
        .read_slice_1d::<T, _>(index..index + 1)?
        .first()
        .copied()
        .ok_or_else(|| Error::Format("result dataset too short".into()))
}

/// Reads a scalar string dataset.
fn string(group: &Group, name: &str) -> Result<String, Error> {
    Ok(group
        .dataset(name)?
        .read_scalar::<VarLenUnicode>()?
        .as_str()
        .to_owned())
}

/// Returns the raw `u32` server tick of an unwrapped exptool tick: the tick modulo 2^32.
///
/// The low 32 bits of the two's complement form are the tick modulo 2^32, also for
/// negative ticks.
fn raw_tick(tick: i64) -> u32 {
    let [b0, b1, b2, b3, ..] = tick.to_le_bytes();
    u32::from_le_bytes([b0, b1, b2, b3])
}

#[cfg(test)]
mod tests {
    use std::path::{Path, PathBuf};

    use a121::{IdleState, Prf, Profile};

    use super::*;

    /// Returns the path of a test fixture made by `tests/fixtures/generate_h5.py`.
    fn fixture(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures")
            .join(name)
    }

    /// Returns the IQ points that the fixture script writes for frame `f`, entry `e`.
    fn expected_iq(f: i16, e: i16, sweeps: i16, points: i16) -> Vec<Iq> {
        (0..sweeps)
            .flat_map(|s| (0..points).map(move |p| (s, p)))
            .map(|(s, p)| {
                let re = 1000 * f + 100 * e + 10 * s + p;
                Iq::new(re, -re)
            })
            .collect()
    }

    #[test]
    fn reads_single_sensor_session() {
        let mut reader = Reader::open(&fixture("single.h5")).unwrap();
        let setup = reader.setup().clone();

        assert_eq!(setup.ticks_per_second, 1000);
        assert_eq!(setup.detector, None);
        assert_eq!(setup.session.update_rate, None);
        assert_eq!(setup.session.groups.len(), 1);
        let entry = setup.session.first().unwrap();
        assert_eq!(entry.sensor_id, 1);
        assert_eq!(entry.config.sweeps_per_frame, 4);
        assert_eq!(entry.config.frame_rate, Some(10.0));
        let subsweep = &entry.config.subsweeps[0];
        assert_eq!(
            (
                subsweep.start_point,
                subsweep.num_points,
                subsweep.step_length
            ),
            (80, 6, 2)
        );
        assert_eq!((subsweep.hwaas, subsweep.profile), (4, Profile::Profile3));

        assert_eq!(setup.metadata.frame_data_length, 24);
        assert_eq!(setup.metadata.sweep_data_length, 6);
        assert_eq!(setup.metadata.calibration_temperature, 20);
        assert_eq!(setup.metadata.high_speed_mode, Some(true));
        assert_eq!(reader.len(), 5);

        let first_tick = (1_u64 << 32) - 150;
        for f in 0..5_i16 {
            let measurement = reader.next_measurement().unwrap();
            assert_eq!(measurement, [vec![measurement[0][0].clone()]]);
            let (info, data) = &measurement[0][0];
            let tick = first_tick + 100 * u64::try_from(f).unwrap();
            assert_eq!(u64::from(info.tick), tick % (1 << 32));
            assert_eq!(info.temperature, 30 + f);
            assert_eq!(info.data_saturated, f == 1);
            assert_eq!(info.frame_delayed, f == 2);
            assert!(!info.calibration_needed);
            assert_eq!(data, &expected_iq(f, 0, 4, 6));
        }

        assert!(matches!(
            reader.next_measurement(),
            Err(Error::EndOfRecording)
        ));
        reader.rewind().unwrap();
        assert_eq!(
            reader.next_measurement().unwrap()[0][0].1,
            expected_iq(0, 0, 4, 6)
        );
    }

    #[test]
    fn reads_multi_group_session() {
        let mut reader = Reader::open(&fixture("multi.h5")).unwrap();
        let session = &reader.setup().session;

        assert_eq!(session.update_rate, Some(20.0));
        let ids: Vec<Vec<u8>> = session
            .groups
            .iter()
            .map(|group| group.iter().map(|entry| entry.sensor_id).collect())
            .collect();
        assert_eq!(ids, [vec![1, 2], vec![1]]);

        let first = &session.groups[0][0].config;
        assert_eq!(first.inter_sweep_idle_state, IdleState::Sleep);
        assert_eq!(
            (first.subsweeps[0].profile, first.subsweeps[0].prf),
            (Profile::Profile1, Prf::Prf19_5MHz)
        );
        assert_eq!(first.subsweeps[1].receiver_gain, 10);
        let second = &session.groups[0][1].config;
        assert_eq!(second.sweep_rate, Some(500.0));
        assert_eq!(
            (second.subsweeps[0].profile, second.subsweeps[0].prf),
            (Profile::Profile5, Prf::Prf5_2MHz)
        );
        let third = &session.groups[1][0].config;
        assert_eq!(third.inter_frame_idle_state, IdleState::Ready);
        assert!(third.subsweeps[0].enable_loopback && third.subsweeps[0].phase_enhancement);

        let metadata = reader.metadata();
        assert_eq!(metadata.len(), 2);
        assert_eq!(metadata[0][0].subsweep_data_offset.as_slice(), [0, 3]);
        assert_eq!(metadata[0][0].subsweep_data_length.as_slice(), [3, 2]);
        assert_eq!(metadata[0][1].frame_data_length, 12);
        assert_eq!(metadata[0][1].high_speed_mode, Some(false));
        assert_eq!(metadata[1][0].calibration_temperature, 22);
        assert!((metadata[1][0].max_sweep_rate - 1002.0).abs() < f32::EPSILON);
        assert_eq!(reader.setup().metadata, metadata[0][0]);

        let first_tick = u32::MAX - 149;
        for f in 0..3_i16 {
            let measurement = reader.next_measurement().unwrap();
            let sizes: Vec<usize> = measurement.iter().map(Vec::len).collect();
            assert_eq!(sizes, [2, 1]);
            let step = 100 * u32::try_from(f).unwrap();
            assert_eq!(measurement[0][0].0.tick, first_tick.wrapping_add(step));
            assert_eq!(measurement[1][0].0.tick, first_tick.wrapping_add(step + 1));
            assert_eq!(measurement[0][0].1, expected_iq(f, 0, 2, 5));
            // Entry 1 of group 0 is sensor 2.
            assert_eq!(measurement[0][1].1, expected_iq(f, 1, 3, 4));
            assert_eq!(measurement[1][0].1, expected_iq(f, 2, 1, 5));
        }

        assert!(matches!(
            reader.next_measurement(),
            Err(Error::EndOfRecording)
        ));
    }

    #[test]
    fn replay_detects_h5_by_content() {
        let dir = std::env::temp_dir().join(format!("radar-h5-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("recording.bin");
        std::fs::copy(fixture("single.h5"), &path).unwrap();

        let recording = super::super::open(&path).unwrap();
        assert_eq!(recording.setup().metadata.frame_data_length, 24);

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn pipeline_processes_replayed_frames() {
        let mut source = crate::ReplaySource::open(&fixture("multi.h5"), true).unwrap();
        let setup = crate::Source::setup(&source).clone();
        let mut pipeline = crate::Pipeline::new(&setup, crate::PipelineConfig::default()).unwrap();

        for _ in 0..4 {
            let frames = crate::Source::next_frames(&mut source).unwrap();
            let (info, data) = &frames[0];
            pipeline.process(*info, data).unwrap();
        }
    }

    #[test]
    fn maps_unwrapped_ticks_to_raw_ticks() {
        assert_eq!(raw_tick(5), 5);
        assert_eq!(raw_tick((1 << 32) + 7), 7);
        assert_eq!(raw_tick(-1), u32::MAX);
        assert_eq!(raw_tick(i64::MIN), 0);
        assert_eq!(raw_tick(i64::MAX), u32::MAX);
    }

    #[test]
    fn rejects_frames_larger_than_the_sensor_buffer() {
        let reader = Reader::open(&fixture("single.h5")).unwrap();
        let meta = &reader.setup().metadata;
        assert_eq!(check_frame_shape(&[5, 4, 6], meta).unwrap(), 5);

        let mut large = meta.clone();
        large.sweep_data_length = 4097;
        large.frame_data_length = 4097;
        assert!(matches!(
            check_frame_shape(&[1, 1, 4097], &large),
            Err(Error::Format(_))
        ));
        assert!(matches!(
            check_frame_shape(&[1, usize::MAX, 2], meta),
            Err(Error::Format(_))
        ));
    }
}
