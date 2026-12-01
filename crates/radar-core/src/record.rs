//! Recording file format.
//!
//! A recording is one JSON header line followed by binary frame records:
//!
//! ```text
//! {"format":"a121-recording","version":1,"config":{..},"metadata":{..},"ticks_per_second":1000}\n
//! record*: tick u32 | flags u8 | temperature i16 | points u32 | points × (re i16, im i16)
//! ```
//!
//! All integers are little endian. Flag bits: 0 = data saturated, 1 = frame delayed,
//! 2 = calibration needed.

use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::Path;

use a121::{Iq, ResultInfo};
use serde::{Deserialize, Serialize};

use crate::{Error, Setup};

/// Value of the `format` key in the header.
const FORMAT: &str = "a121-recording";

/// Current format version.
const VERSION: u32 = 1;

/// Largest header line, in bytes.
const MAX_HEADER_BYTES: u64 = 1024 * 1024;

/// Largest number of points in one frame. The sensor buffer has 4095.
const MAX_FRAME_POINTS: u32 = 4096;

/// Size of the fixed part of a frame record, in bytes.
const RECORD_HEADER_BYTES: usize = 11;

/// Header line of a recording.
#[derive(Serialize, Deserialize)]
struct Header {
    /// Always [`FORMAT`].
    format: String,
    /// Format version.
    version: u32,
    /// The session setup.
    #[serde(flatten)]
    setup: Setup,
}

/// Writes frames into a recording file.
pub struct Recorder {
    /// Buffered output file.
    out: BufWriter<File>,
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

        Ok(Self { out })
    }

    /// Appends one frame.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the write fails, and [`Error::Format`] for frames with
    /// more than 4096 points.
    pub fn write(&mut self, info: &ResultInfo, data: &[Iq]) -> Result<(), Error> {
        let points = u32::try_from(data.len())
            .ok()
            .filter(|&n| n <= MAX_FRAME_POINTS)
            .ok_or_else(|| Error::Format("frame is too large".into()))?;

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
    /// header is not a valid version 1 header.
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

        let header: Header =
            serde_json::from_slice(&line).map_err(|e| Error::Format(e.to_string()))?;
        if header.format != FORMAT || header.version != VERSION {
            return Err(Error::Format(format!(
                "unsupported format {} version {}",
                header.format, header.version
            )));
        }

        let frames_start = u64::try_from(line.len()).expect("header is at most 1 MiB");

        Ok(Self {
            input,
            setup: header.setup,
            frames_start,
        })
    }

    /// Returns the session setup of the recording.
    #[must_use]
    pub fn setup(&self) -> &Setup {
        &self.setup
    }

    /// Reads the next frame.
    ///
    /// # Errors
    ///
    /// Returns [`Error::EndOfRecording`] at the end of the file, [`Error::Format`] for a
    /// bad or cut record, and [`Error::Io`] for read errors.
    ///
    /// # Panics
    ///
    /// Never. The point count is checked against 4096 before the conversion.
    pub fn next_frame(&mut self) -> Result<(ResultInfo, Vec<Iq>), Error> {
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

    /// Moves back to the first frame.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the seek fails.
    pub fn rewind(&mut self) -> Result<(), Error> {
        self.input.seek(SeekFrom::Start(self.frames_start))?;
        Ok(())
    }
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

        let setup = Setup::offline(Preset::RangeDoppler.config(), 1000);
        let info = ResultInfo {
            tick: 77,
            data_saturated: true,
            frame_delayed: false,
            calibration_needed: true,
            temperature: -3,
        };
        let data = vec![Iq::new(1, -2), Iq::new(i16::MAX, i16::MIN)];

        let mut recorder = Recorder::create(&path, &setup).unwrap();
        recorder.write(&info, &data).unwrap();
        recorder.write(&info, &data).unwrap();
        recorder.flush().unwrap();
        drop(recorder);

        let mut reader = Reader::open(&path).unwrap();
        assert_eq!(reader.setup().config, setup.config);
        assert_eq!(reader.next_frame().unwrap(), (info, data.clone()));
        assert_eq!(reader.next_frame().unwrap(), (info, data.clone()));
        assert!(matches!(reader.next_frame(), Err(Error::EndOfRecording)));
        reader.rewind().unwrap();
        assert_eq!(reader.next_frame().unwrap().1, data);

        std::fs::remove_dir_all(&dir).unwrap();
    }
}
