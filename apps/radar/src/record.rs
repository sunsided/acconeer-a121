//! Recording file format.
//!
//! A recording is one JSON header line followed by binary frame records:
//!
//! ```text
//! {"format":"a121-recording","version":4,"session":{..},"metadata":{..},"ticks_per_second":1000,"detector":{..}}\n
//! record*: tick u32 | flags u8 | temperature i16 | points u32 | points × (re i16, im i16)
//! ```
//!
//! All integers are little endian. Flag bits: 0 = data saturated, 1 = frame delayed,
//! 2 = calibration needed.
//!
//! Version 4 writes one record per sensor for each measurement: the groups in order, and
//! in each group the sensors in the order of the session config. The session config gives
//! the number of records, so a record has no sensor ID. The optional `detector` key holds
//! the detector config and, for the distance detector, its calibration context, so a replay
//! runs the same detector without a new calibration. The metadata belongs to the first
//! sensor of the first group.
//!
//! shortcut: the header holds the metadata of the first sensor only. Add the metadata of
//! all sensors when a view needs the frame layout of the other sensors.
//!
//! Version 3 has the same header, but only one record per group: the frame of the first
//! sensor of the group. The reader keeps only the first sensor of each group in the
//! session config, so that the session matches the records.
//!
//! Version 2 is version 3 without the `detector` key. Its sessions have one group, so it
//! has one record per measurement.
//!
//! Version 1 stored one sensor config in `config`. The reader still accepts it and maps it
//! to a session with only sensor [`XM125_SENSOR_ID`].
//!
//! [`open`] also reads Acconeer Exploration Tool `.h5` recordings when the `h5` feature is
//! on (see the `h5` module).

use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::Path;

use a121::exploration::XM125_SENSOR_ID;
use a121::{Iq, Metadata, ResultInfo, SensorConfig, SessionConfig};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::source::{SensorFrame, SessionFrames};
use crate::{Error, Setup};

#[cfg(feature = "h5")]
pub mod h5;

/// Value of the `format` key in the header.
const FORMAT: &str = "a121-recording";

/// Current format version.
const VERSION: u32 = 4;

/// Format version with the frame of the first sensor of each group only.
const VERSION_FIRST_SENSORS: u32 = 3;

/// Format version with one record per measurement and no detector.
const VERSION_SINGLE_GROUP: u32 = 2;

/// Format version with one sensor config instead of a session config.
const VERSION_SINGLE_SENSOR: u32 = 1;

/// Largest header line, in bytes.
const MAX_HEADER_BYTES: u64 = 1024 * 1024;

/// Largest number of points in one frame. The sensor buffer has 4095.
const MAX_FRAME_POINTS: u32 = 4096;

/// Size of the fixed part of a frame record, in bytes.
const RECORD_HEADER_BYTES: usize = 11;

/// First bytes of an HDF5 file without a user block.
const HDF5_SIGNATURE: &[u8; 8] = b"\x89HDF\r\n\x1a\n";

/// A recording that a replay reads, in any supported file format.
pub trait Recording: Send {
    /// Returns the session setup of the recording.
    fn setup(&self) -> &Setup;

    /// Reads the next measurement: the frames of all sensors, in the group and sensor
    /// order of the session.
    ///
    /// # Errors
    ///
    /// Returns [`Error::EndOfRecording`] after the last measurement, and format-specific
    /// errors for a bad file.
    fn next_measurement(&mut self) -> Result<SessionFrames, Error>;

    /// Moves back to the first measurement.
    ///
    /// # Errors
    ///
    /// Returns format-specific errors.
    fn rewind(&mut self) -> Result<(), Error>;
}

/// Opens a recording of any supported format.
///
/// A file that starts with the HDF5 signature, or has the extension `h5` or `hdf5`, is an
/// Acconeer Exploration Tool recording. All other files are `.a121rec` recordings.
///
/// # Errors
///
/// Returns the errors of [`Reader::open`] or `h5::Reader::open`. Returns
/// [`Error::Format`] for an HDF5 file if the `h5` feature is off.
pub fn open(path: &Path) -> Result<Box<dyn Recording>, Error> {
    if !is_hdf5(path)? {
        return Ok(Box::new(Reader::open(path)?));
    }

    #[cfg(feature = "h5")]
    return Ok(Box::new(h5::Reader::open(path)?));

    #[cfg(not(feature = "h5"))]
    Err(Error::Format(
        "HDF5 recordings need the `h5` feature of the radar crate".into(),
    ))
}

/// Returns `true` if `path` starts with the HDF5 signature or has an HDF5 extension.
///
/// # Errors
///
/// Returns [`Error::Io`] if the file cannot be read.
fn is_hdf5(path: &Path) -> Result<bool, Error> {
    let extension = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or_default();
    if extension.eq_ignore_ascii_case("h5") || extension.eq_ignore_ascii_case("hdf5") {
        return Ok(true);
    }

    let mut head = [0_u8; HDF5_SIGNATURE.len()];
    let read = File::open(path)?.read(&mut head)?;

    Ok(head.get(..read) == Some(HDF5_SIGNATURE.as_slice()))
}

/// Header line of a recording, as the recorder writes it.
#[derive(Serialize)]
struct Header {
    /// Always [`FORMAT`].
    format: String,
    /// Format version.
    version: u32,
    /// The session setup.
    #[serde(flatten)]
    setup: Setup,
}

/// Header line of a recording of any version, before the version-specific part is decoded.
#[derive(Deserialize)]
struct RawHeader {
    /// Must be [`FORMAT`].
    format: String,
    /// Format version. Selects how `rest` is decoded.
    version: u32,
    /// All other keys of the header.
    #[serde(flatten)]
    rest: Map<String, Value>,
}

/// The setup part of a version 1 header.
#[derive(Deserialize)]
struct SingleSensorSetup {
    /// The configuration of the only sensor.
    config: SensorConfig,
    /// The frame layout that the sensor reported.
    metadata: Metadata,
    /// Number of [`ResultInfo::tick`] units per second.
    ticks_per_second: u32,
}

impl From<SingleSensorSetup> for Setup {
    fn from(old: SingleSensorSetup) -> Self {
        Self {
            session: SessionConfig::single(XM125_SENSOR_ID, old.config),
            metadata: old.metadata,
            ticks_per_second: old.ticks_per_second,
            detector: None,
        }
    }
}

/// Decodes the setup of a header line of version 1 to 4, and validates its session.
///
/// Versions 2 and 3 hold the first sensor of each group only, so their session keeps only
/// that sensor.
fn parse_setup(line: &[u8]) -> Result<Setup, Error> {
    let format_error = |e: serde_json::Error| Error::Format(e.to_string());
    let header: RawHeader = serde_json::from_slice(line).map_err(format_error)?;
    let rest = Value::Object(header.rest);

    let setup: Setup = match (header.format.as_str(), header.version) {
        (FORMAT, VERSION) => serde_json::from_value(rest).map_err(format_error)?,
        (FORMAT, VERSION_FIRST_SENSORS | VERSION_SINGLE_GROUP) => {
            let mut setup: Setup = serde_json::from_value(rest).map_err(format_error)?;
            for group in &mut setup.session.groups {
                group.truncate(1);
            }

            setup
        }
        (FORMAT, VERSION_SINGLE_SENSOR) => serde_json::from_value::<SingleSensorSetup>(rest)
            .map_err(format_error)?
            .into(),
        (format, version) => {
            return Err(Error::Format(format!(
                "unsupported format {format} version {version}"
            )));
        }
    };

    setup
        .session
        .validate()
        .map_err(|e| Error::Format(format!("invalid session config: {e}")))?;

    Ok(setup)
}

/// Writes frames into a recording file.
pub struct Recorder {
    /// Buffered output file.
    out: BufWriter<File>,
    /// Number of sensors in each group of the session, in group order.
    sensors: Vec<usize>,
}

impl Recorder {
    /// Creates (or truncates) `path` and writes the header.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the file cannot be written.
    pub fn create(path: &Path, setup: &Setup) -> Result<Self, Error> {
        let mut out = BufWriter::new(File::create(path)?);
        let header = Header {
            format: FORMAT.into(),
            version: VERSION,
            setup: setup.clone(),
        };

        serde_json::to_writer(&mut out, &header).map_err(|e| Error::Format(e.to_string()))?;
        out.write_all(b"\n")?;

        Ok(Self {
            out,
            sensors: setup
                .session
                .groups
                .iter()
                .map(|group| group.len())
                .collect(),
        })
    }

    /// Appends one measurement: one record per sensor frame, in group and sensor order.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if the measurement does not have the groups and sensors
    /// of the session, or a frame has more than 4096 points. Nothing is written then.
    /// Returns [`Error::Io`] if a write fails.
    pub fn write(&mut self, measurement: &[Vec<SensorFrame>]) -> Result<(), Error> {
        let fits = measurement.len() == self.sensors.len()
            && measurement
                .iter()
                .zip(&self.sensors)
                .all(|(group, &sensors)| group.len() == sensors);

        if !fits {
            return Err(Error::Format(
                "measurement does not match the session of the recording".into(),
            ));
        }

        // Check all frames first, so that a large frame does not leave a cut measurement.
        if measurement
            .iter()
            .flatten()
            .any(|(_, data)| frame_points(data).is_none())
        {
            return Err(Error::Format("frame is too large".into()));
        }

        for (info, data) in measurement.iter().flatten() {
            self.write_frame(info, data)?;
        }

        Ok(())
    }

    /// Appends one frame record.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the write fails, and [`Error::Format`] for frames with
    /// more than 4096 points.
    fn write_frame(&mut self, info: &ResultInfo, data: &[Iq]) -> Result<(), Error> {
        let points =
            frame_points(data).ok_or_else(|| Error::Format("frame is too large".into()))?;

        self.out.write_all(&info.tick.to_le_bytes())?;
        self.out.write_all(&[flags(info)])?;
        self.out.write_all(&info.temperature.to_le_bytes())?;
        self.out.write_all(&points.to_le_bytes())?;

        for iq in data {
            self.out.write_all(&iq.re.to_le_bytes())?;
            self.out.write_all(&iq.im.to_le_bytes())?;
        }

        Ok(())
    }

    /// Writes buffered data to the file.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the write fails.
    pub fn flush(&mut self) -> Result<(), Error> {
        self.out.flush()?;
        Ok(())
    }
}

/// Reads frames from a recording file.
pub struct Reader {
    /// Buffered input file.
    input: BufReader<File>,
    /// The session setup from the header.
    setup: Setup,
    /// File offset of the first frame record.
    frames_start: u64,
}

impl Reader {
    /// Opens a recording and reads its header.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the file cannot be read and [`Error::Format`] if the
    /// header is not a valid version 1 to 4 header, or its session config is not valid.
    ///
    /// # Panics
    ///
    /// Never. The header length is bounded to 1 MiB, which fits into `u64`.
    pub fn open(path: &Path) -> Result<Self, Error> {
        let mut input = BufReader::new(File::open(path)?);
        let mut line = Vec::new();
        input
            .by_ref()
            .take(MAX_HEADER_BYTES)
            .read_until(b'\n', &mut line)?;

        let setup = parse_setup(&line)?;
        let frames_start = u64::try_from(line.len()).expect("header is at most 1 MiB");

        Ok(Self {
            input,
            setup,
            frames_start,
        })
    }

    /// Reads the next frame record.
    ///
    /// # Errors
    ///
    /// Returns [`Error::EndOfRecording`] at the end of the file, [`Error::Format`] for a
    /// bad or cut record, and [`Error::Io`] for read errors.
    ///
    /// # Panics
    ///
    /// Never. The point count is checked against 4096 before the conversion.
    fn next_frame(&mut self) -> Result<(ResultInfo, Vec<Iq>), Error> {
        let mut head = [0_u8; RECORD_HEADER_BYTES];
        match self.input.read_exact(&mut head) {
            Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => {
                return Err(Error::EndOfRecording);
            }
            result => result?,
        }

        let info = ResultInfo {
            tick: u32::from_le_bytes([head[0], head[1], head[2], head[3]]),
            data_saturated: head[4] & 1 != 0,
            frame_delayed: head[4] & 2 != 0,
            calibration_needed: head[4] & 4 != 0,
            temperature: i16::from_le_bytes([head[5], head[6]]),
        };
        let points = u32::from_le_bytes([head[7], head[8], head[9], head[10]]);
        if points > MAX_FRAME_POINTS {
            return Err(Error::Format(format!("frame with {points} points")));
        }

        let mut bytes =
            vec![0_u8; usize::try_from(points).expect("at most 4096") * a121::iq::IQ_BYTES];
        self.input
            .read_exact(&mut bytes)
            .map_err(|_| Error::Format("cut frame record".into()))?;

        let mut data = vec![Iq::default(); bytes.len() / a121::iq::IQ_BYTES];
        a121::iq::decode_le(&bytes, &mut data);

        Ok((info, data))
    }
}

impl Recording for Reader {
    fn setup(&self) -> &Setup {
        &self.setup
    }

    /// Reads the next measurement: one record per sensor of the session.
    ///
    /// # Errors
    ///
    /// Returns [`Error::EndOfRecording`] at the end of the file, [`Error::Format`] for a
    /// bad or cut record or a measurement with missing sensors, and [`Error::Io`] for read
    /// errors.
    fn next_measurement(&mut self) -> Result<SessionFrames, Error> {
        let shape: Vec<usize> = self.setup.session.groups.iter().map(|g| g.len()).collect();
        let mut measurement = Vec::with_capacity(shape.len());
        let mut first = true;

        for sensors in shape {
            let mut group = Vec::with_capacity(sensors);

            for _ in 0..sensors {
                match self.next_frame() {
                    Err(Error::EndOfRecording) if !first => {
                        return Err(Error::Format("measurement with missing sensors".into()));
                    }
                    frame => group.push(frame?),
                }

                first = false;
            }

            measurement.push(group);
        }

        Ok(measurement)
    }

    /// Moves back to the first frame.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the seek fails.
    fn rewind(&mut self) -> Result<(), Error> {
        self.input.seek(SeekFrom::Start(self.frames_start))?;
        Ok(())
    }
}

/// Returns the number of points of a frame, or `None` if it has more than 4096.
fn frame_points(data: &[Iq]) -> Option<u32> {
    u32::try_from(data.len())
        .ok()
        .filter(|&n| n <= MAX_FRAME_POINTS)
}

/// Packs the flags of a result info into one byte.
fn flags(info: &ResultInfo) -> u8 {
    u8::from(info.data_saturated)
        | (u8::from(info.frame_delayed) << 1)
        | (u8::from(info.calibration_needed) << 2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::presets::Preset;

    #[test]
    fn round_trip() {
        let dir = std::env::temp_dir().join(format!("radar-core-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("round_trip.a121rec");

        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let info = ResultInfo {
            tick: 77,
            data_saturated: true,
            frame_delayed: false,
            calibration_needed: true,
            temperature: -3,
        };
        let data = vec![Iq::new(1, -2), Iq::new(i16::MAX, i16::MIN)];

        let mut recorder = Recorder::create(&path, &setup).unwrap();
        let measurement = vec![vec![(info, data.clone())]];
        recorder.write(&measurement).unwrap();
        recorder.write(&measurement).unwrap();
        recorder.flush().unwrap();
        drop(recorder);

        let mut reader = Reader::open(&path).unwrap();
        assert_eq!(reader.setup(), &setup);
        assert_eq!(reader.next_frame().unwrap(), (info, data.clone()));
        assert_eq!(reader.next_frame().unwrap(), (info, data.clone()));
        assert!(matches!(reader.next_frame(), Err(Error::EndOfRecording)));
        reader.rewind().unwrap();
        assert_eq!(reader.next_frame().unwrap().1, data);

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn reads_version_1() {
        let dir = std::env::temp_dir().join(format!("radar-core-v1-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("v1.a121rec");

        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let header = serde_json::json!({
            "format": FORMAT,
            "version": 1,
            "config": setup.config(),
            "metadata": setup.metadata,
            "ticks_per_second": 1000,
        });
        let mut bytes = serde_json::to_vec(&header).unwrap();
        bytes.push(b'\n');
        bytes.extend_from_slice(&[7, 0, 0, 0, 1, 2, 0, 1, 0, 0, 0, 5, 0, 0xfb, 0xff]);
        std::fs::write(&path, bytes).unwrap();

        let mut reader = Reader::open(&path).unwrap();
        assert_eq!(reader.setup(), &setup);
        assert_eq!(reader.setup().session.first().unwrap().sensor_id, 1);
        let (info, data) = reader.next_frame().unwrap();
        assert_eq!(
            (info.tick, info.data_saturated, info.temperature),
            (7, true, 2)
        );
        assert_eq!(data, [Iq::new(5, -5)]);
        assert!(matches!(reader.next_frame(), Err(Error::EndOfRecording)));

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn rejects_unknown_version_and_empty_session() {
        let setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let mut header = serde_json::to_value(&Header {
            format: FORMAT.into(),
            version: 5,
            setup,
        })
        .unwrap();
        let line = serde_json::to_vec(&header).unwrap();
        assert!(matches!(parse_setup(&line), Err(Error::Format(_))));

        header["version"] = VERSION.into();
        header["session"]["groups"] = serde_json::json!([]);
        let line = serde_json::to_vec(&header).unwrap();
        assert!(matches!(parse_setup(&line), Err(Error::Format(_))));
    }

    #[test]
    fn round_trip_with_groups_and_detector() {
        let dir = std::env::temp_dir().join(format!("radar-core-groups-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("groups.a121rec");

        let mut setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let group = setup.session.groups[0].clone();
        setup.session.groups.push(group).unwrap();
        setup.detector = Some(crate::detector::DetectorSetup::Speed {
            config: a121_dsp::speed::DetectorConfig::default(),
        });
        let measurement = vec![
            vec![(ResultInfo::default(), vec![Iq::new(1, 2)])],
            vec![(ResultInfo::default(), vec![Iq::new(3, 4), Iq::new(5, 6)])],
        ];

        let mut recorder = Recorder::create(&path, &setup).unwrap();
        recorder.write(&measurement).unwrap();
        // The recorder refuses a measurement that does not match the session.
        assert!(matches!(
            recorder.write(&measurement[..1]),
            Err(Error::Format(_))
        ));
        // A cut file: the first group of a measurement only.
        let (info, data) = &measurement[0][0];
        recorder.write_frame(info, data).unwrap();
        recorder.flush().unwrap();
        drop(recorder);

        let mut reader = Reader::open(&path).unwrap();
        assert_eq!(reader.setup(), &setup);
        assert_eq!(reader.next_measurement().unwrap(), measurement);
        assert!(matches!(reader.next_measurement(), Err(Error::Format(_))));

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn large_frame_writes_nothing() {
        let dir = std::env::temp_dir().join(format!("radar-core-large-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("large.a121rec");

        let setup = two_sensor_setup();
        let small = (ResultInfo::default(), vec![Iq::new(1, 1)]);
        let large = (ResultInfo::default(), vec![Iq::default(); 4097]);

        let mut recorder = Recorder::create(&path, &setup).unwrap();
        recorder
            .write(&[vec![small.clone(), small.clone()]])
            .unwrap();
        // The second sensor is too large: the first sensor must not be written either.
        assert!(matches!(
            recorder.write(&[vec![small.clone(), large]]),
            Err(Error::Format(_))
        ));
        recorder
            .write(&[vec![small.clone(), small.clone()]])
            .unwrap();
        recorder.flush().unwrap();
        drop(recorder);

        let mut reader = Reader::open(&path).unwrap();
        for _ in 0..2 {
            assert_eq!(
                reader.next_measurement().unwrap(),
                [vec![small.clone(), small.clone()]]
            );
        }
        assert!(matches!(
            reader.next_measurement(),
            Err(Error::EndOfRecording)
        ));

        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Returns a setup with one group of sensors 1 and 2.
    fn two_sensor_setup() -> Setup {
        let mut setup = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        let mut second = setup.session.groups[0][0].clone();
        second.sensor_id = 2;
        setup.session.groups[0].push(second).unwrap();
        setup
    }

    #[test]
    fn round_trip_with_two_sensors() {
        let dir = std::env::temp_dir().join(format!("radar-core-two-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("two.a121rec");

        let setup = two_sensor_setup();
        let sensor = |tick, value| {
            (
                ResultInfo {
                    tick,
                    ..ResultInfo::default()
                },
                vec![Iq::new(value, -value); usize::from(value.unsigned_abs())],
            )
        };
        let measurements = [
            vec![vec![sensor(1, 2), sensor(900, 3)]],
            vec![vec![sensor(2, 4), sensor(901, 5)]],
        ];

        let mut recorder = Recorder::create(&path, &setup).unwrap();
        for measurement in &measurements {
            recorder.write(measurement).unwrap();
        }
        recorder.flush().unwrap();
        drop(recorder);

        let header = std::fs::read(&path).unwrap();
        let line = header.split(|&b| b == b'\n').next().unwrap();
        assert_eq!(serde_json::from_slice::<Value>(line).unwrap()["version"], 4);

        let mut replay = crate::ReplaySource::open(&path, false).unwrap();
        assert_eq!(crate::Source::setup(&replay), &setup);
        for measurement in &measurements {
            assert_eq!(
                &crate::Source::next_measurement(&mut replay).unwrap(),
                measurement
            );
        }
        assert!(matches!(
            crate::Source::next_measurement(&mut replay),
            Err(Error::EndOfRecording)
        ));

        // The pipeline and the detectors get the first sensor.
        let mut reader = Reader::open(&path).unwrap();
        let frames = crate::source::first_sensors(reader.next_measurement().unwrap()).unwrap();
        assert_eq!(frames, [sensor(1, 2)]);

        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn reads_version_3_with_first_sensors_only() {
        let dir = std::env::temp_dir().join(format!("radar-core-v3-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("v3.a121rec");

        // A version 3 file of a two-sensor session holds the first sensor only.
        let setup = two_sensor_setup();
        let header = Header {
            format: FORMAT.into(),
            version: 3,
            setup: setup.clone(),
        };
        let mut bytes = serde_json::to_vec(&header).unwrap();
        bytes.push(b'\n');
        bytes.extend_from_slice(&[7, 0, 0, 0, 0, 2, 0, 1, 0, 0, 0, 5, 0, 0xfb, 0xff]);
        bytes.extend_from_slice(&[8, 0, 0, 0, 0, 2, 0, 1, 0, 0, 0, 6, 0, 0xfa, 0xff]);
        std::fs::write(&path, bytes).unwrap();

        let mut reader = Reader::open(&path).unwrap();
        assert_eq!(reader.setup().session.groups[0].len(), 1);
        assert_eq!(
            reader.setup().session.groups[0][0],
            setup.session.groups[0][0]
        );
        let first = reader.next_measurement().unwrap();
        assert_eq!(first.len(), 1);
        assert_eq!(first[0].len(), 1);
        assert_eq!(
            (first[0][0].0.tick, &first[0][0].1),
            (7, &vec![Iq::new(5, -5)])
        );
        assert_eq!(reader.next_measurement().unwrap()[0][0].0.tick, 8);
        assert!(matches!(
            reader.next_measurement(),
            Err(Error::EndOfRecording)
        ));

        std::fs::remove_dir_all(&dir).unwrap();
    }
}
