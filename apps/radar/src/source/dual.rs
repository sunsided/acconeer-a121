//! Two single-sensor sources as one session with sensors 1 and 2.
//!
//! Two XE125 boards each run a single-sensor Exploration Server. Each has sensor ID 1 and
//! its own clock. [`DualSource`] reads each board on its own thread, stamps each frame with
//! the host time at reception, and pairs the frames of the two boards with
//! [`TimeMatcher`]. The session has one group with sensor 1 (the left board) and sensor 2
//! (the right board).
//!
//! The two sensors are not hardware-synchronized. The frames of a pair are up to the
//! tolerance apart in host time, plus the jitter of the USB serial links. The ticks of the
//! two boards come from two clocks and cannot be compared. A replay of a dual recording
//! follows the ticks of sensor 1 (the left board), see [`ReplaySource`].
//!
//! An error of one board ends the session: its reader thread sends the error, and
//! [`DualSource::next_measurement`] returns it, while the other board still streams. A
//! panic in a reader thread ends the session the same way: a drop guard sends
//! [`Error::Stopped`] while the thread unwinds.
//!
//! [`ReplaySource`]: crate::ReplaySource
//!
//! ```mermaid
//! flowchart LR
//!     Left[left board] -- thread: frame + host time --> Channel
//!     Right[right board] -- thread: frame + host time --> Channel
//!     Channel --> Matcher[TimeMatcher]
//!     Matcher -- group: sensor 1, sensor 2 --> Session
//! ```

use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread;
use std::time::Instant;

use a121::{SensorEntry, SensorGroup, SessionConfig};
use a121_dsp::bilateration::{Side, TimeMatcher};

use super::{SensorFrame, SessionFrames, Setup, Source};
use crate::Error;
use crate::detector::DetectorSetup;

/// Sensor ID of the left board in the combined session.
pub const LEFT_SENSOR_ID: u8 = 1;

/// Sensor ID of the right board in the combined session.
pub const RIGHT_SENSOR_ID: u8 = 2;

/// Pair tolerance if the setup has no frame rate, in seconds.
const DEFAULT_TOLERANCE_S: f64 = 0.02;

/// Pair tolerance as a part of the frame period. Below one half, so that a frame cannot
/// match two frames of the other board.
const TOLERANCE_PERIOD_FRACTION: f64 = 0.4;

/// Frames that each side of the matcher queues while the other board is late: about 3 s
/// at 20 Hz. A longer stall of one board drops the oldest frames of the other board, to
/// bound the memory (at most 4096 points, 16 KiB, per frame).
const MAX_PENDING: usize = 64;

/// Frames that the reader threads can queue before the session reads them.
const CHANNEL_DEPTH: usize = 8;

/// A message from a reader thread: the side, the host time in seconds and the frame, or
/// the error that ended the thread.
type Message = Result<(Side, f64, SensorFrame), Error>;

/// Two single-sensor sources, paired by host time into one session with sensors 1 and 2.
pub struct DualSource {
    /// The combined setup.
    setup: Setup,
    /// Frames from both reader threads.
    frames: Receiver<Message>,
    /// Pairs the frames of the two boards.
    matcher: TimeMatcher<SensorFrame>,
    /// Description of both sources.
    name: String,
    /// RSS version of the left source.
    rss_version: Option<String>,
}

impl DualSource {
    /// Combines `left` and `right`, and starts a reader thread for each.
    ///
    /// The left source becomes sensor 1, the right source sensor 2. The setup is the setup
    /// of the left source with sensor 2 added to its group.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] if a source has more than one sensor, or runs the
    /// distance detector: the setup holds one calibration context, which belongs to one
    /// board, and the detector session can have several groups. The session runs
    /// bilateration on the range-Doppler targets instead, see
    /// [`DualPipeline`](crate::pipeline::DualPipeline).
    ///
    /// # Panics
    ///
    /// Panics if the OS cannot create a thread.
    pub fn new(left: Box<dyn Source>, right: Box<dyn Source>) -> Result<Self, Error> {
        let setup = combined_setup(left.setup(), right.setup())?;
        let matcher = TimeMatcher::new(pair_tolerance_s(&setup), MAX_PENDING)
            .expect("tolerance is positive and finite, MAX_PENDING is not 0");
        let name = format!("{} + {}", left.describe(), right.describe());
        let rss_version = left.rss_version();
        let (sender, frames) = mpsc::sync_channel(CHANNEL_DEPTH);
        let start = Instant::now();

        for (side, source) in [(Side::Left, left), (Side::Right, right)] {
            let sender = sender.clone();
            // The thread ends after a source error, or when the session drops the receiver.
            thread::Builder::new()
                .name(format!("radar-dual-{side:?}").to_lowercase())
                .spawn(move || read_frames(source, side, start, &sender))
                .expect("the OS can spawn a thread");
        }

        Ok(Self {
            setup,
            frames,
            matcher,
            name,
            rss_version,
        })
    }

    /// Creates a source from a channel of frames, without threads. For tests.
    #[cfg(test)]
    fn from_channel(setup: Setup, frames: Receiver<Message>, tolerance_s: f64) -> Self {
        Self {
            setup,
            frames,
            matcher: TimeMatcher::new(tolerance_s, MAX_PENDING).expect("valid tolerance"),
            name: "test".into(),
            rss_version: None,
        }
    }
}

impl Source for DualSource {
    fn setup(&self) -> &Setup {
        &self.setup
    }

    fn next_measurement(&mut self) -> Result<SessionFrames, Error> {
        loop {
            let (side, time_s, frame) = self
                .frames
                .recv()
                .map_err(|_| Error::Stopped("both boards of the dual source".into()))??;

            if let Some((left, right)) = self.matcher.push(side, time_s, frame) {
                return Ok(vec![vec![left, right]]);
            }
        }
    }

    fn describe(&self) -> String {
        format!("dual {}", self.name)
    }

    fn rss_version(&self) -> Option<String> {
        self.rss_version.clone()
    }
}

/// Reads the frames of one source and sends them with the host time in seconds since
/// `start`. Ends after an error, or when the receiver is gone.
fn read_frames(
    mut source: Box<dyn Source>,
    side: Side,
    start: Instant,
    sender: &SyncSender<Message>,
) {
    let _guard = PanicGuard { side, sender };

    loop {
        let message = source.next_frames().and_then(|frames| {
            let time_s = start.elapsed().as_secs_f64();
            let frame = frames
                .into_iter()
                .next()
                .ok_or_else(|| Error::Format("measurement without frames".into()))?;

            Ok((side, time_s, frame))
        });
        let failed = message.is_err();

        if sender.send(message).is_err() || failed {
            return;
        }
    }
}

/// Sends [`Error::Stopped`] if its reader thread panics, so that the session does not wait
/// for frames that never come. The other reader keeps the channel open, so the receiver
/// sees no disconnect.
struct PanicGuard<'a> {
    /// The side of the reader.
    side: Side,
    /// The channel of the reader.
    sender: &'a SyncSender<Message>,
}

impl Drop for PanicGuard<'_> {
    fn drop(&mut self) {
        if thread::panicking() {
            let side = format!("{:?}", self.side).to_lowercase();
            // A send error only means the session is gone.
            self.sender
                .send(Err(Error::Stopped(format!(
                    "the reader of the {side} board panicked"
                ))))
                .ok();
        }
    }
}

/// Returns the setup of `left` with the sensor of `right` added as sensor 2.
///
/// # Errors
///
/// Returns [`Error::Unsupported`] if a setup has more than one sensor, or a distance
/// detector.
fn combined_setup(left: &Setup, right: &Setup) -> Result<Setup, Error> {
    let single = |setup: &Setup| {
        setup.session.groups.len() == 1
            && setup.session.groups.first().is_some_and(|g| g.len() == 1)
    };

    if !single(left) || !single(right) {
        return Err(Error::Unsupported("a dual source of multi-sensor sessions"));
    }

    let distance = |setup: &Setup| matches!(setup.detector, Some(DetectorSetup::Distance { .. }));

    if distance(left) || distance(right) {
        return Err(Error::Unsupported("the distance detector on a dual source"));
    }

    let mut group = SensorGroup::new();

    for (sensor_id, setup) in [(LEFT_SENSOR_ID, left), (RIGHT_SENSOR_ID, right)] {
        group
            .push(SensorEntry {
                sensor_id,
                config: setup.config().clone(),
            })
            .map_err(|_| Error::Unsupported("two sensors in a group"))?;
    }

    let mut session = SessionConfig {
        update_rate: left.session.update_rate,
        ..SessionConfig::default()
    };
    session
        .groups
        .push(group)
        .map_err(|_| Error::Unsupported("a session group"))?;

    Ok(Setup {
        session,
        ..left.clone()
    })
}

/// Returns the pair tolerance: a part of the frame period of the setup, or
/// [`DEFAULT_TOLERANCE_S`] if the setup has no frame rate.
fn pair_tolerance_s(setup: &Setup) -> f64 {
    let rate = setup
        .session
        .update_rate
        .or(setup.config().frame_rate)
        .map(f64::from)
        .filter(|rate| rate.is_finite() && *rate > 0.0);

    rate.map_or(DEFAULT_TOLERANCE_S, |rate| TOLERANCE_PERIOD_FRACTION / rate)
}

#[cfg(test)]
mod tests {
    use a121::{Iq, ResultInfo};

    use super::*;
    use crate::presets::Preset;

    /// Returns a single-sensor setup of the range-Doppler preset.
    fn setup() -> Setup {
        Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000)
    }

    /// Returns a frame whose tick and single point tell where it came from.
    fn frame(tick: u32, marker: i16) -> SensorFrame {
        (
            ResultInfo {
                tick,
                ..ResultInfo::default()
            },
            vec![Iq::new(marker, 0)],
        )
    }

    /// A fake board: returns frames with marker `marker` as fast as they are read.
    struct FakeBoard {
        /// The setup of the board.
        setup: Setup,
        /// Tick of the next frame.
        tick: u32,
        /// Marker in the IQ data of each frame.
        marker: i16,
        /// Number of frames before the board fails, as an unplugged board. `None` never
        /// fails.
        fail_after: Option<u32>,
        /// Panics instead of returning an error when the board fails.
        panics: bool,
    }

    impl Source for FakeBoard {
        fn setup(&self) -> &Setup {
            &self.setup
        }

        fn next_measurement(&mut self) -> Result<SessionFrames, Error> {
            if self.fail_after == Some(self.tick) {
                assert!(!self.panics, "the fake board panics");
                return Err(Error::Unsupported("unplugged board"));
            }

            self.tick += 1;
            Ok(vec![vec![frame(self.tick, self.marker)]])
        }

        fn describe(&self) -> String {
            format!("fake {}", self.marker)
        }
    }

    #[test]
    fn combined_setup_has_sensors_1_and_2() {
        let combined = combined_setup(&setup(), &setup()).unwrap();
        let ids: Vec<u8> = combined.session.groups[0]
            .iter()
            .map(|entry| entry.sensor_id)
            .collect();

        assert_eq!(ids, [1, 2]);
        assert_eq!(combined.metadata, setup().metadata);
        combined.session.validate().unwrap();
    }

    #[test]
    fn rejects_multi_sensor_sources() {
        let mut two = setup();
        two.session = combined_setup(&setup(), &setup()).unwrap().session;

        assert!(matches!(
            combined_setup(&two, &setup()),
            Err(Error::Unsupported(_))
        ));
    }

    #[test]
    fn pairs_frames_by_host_time() {
        let (sender, receiver) = mpsc::sync_channel(16);
        let mut source =
            DualSource::from_channel(combined_setup(&setup(), &setup()).unwrap(), receiver, 0.02);
        let messages = [
            (Side::Left, 0.000, frame(10, 1)),
            // The right board misses its first frame; left frame 10 has no partner.
            (Side::Left, 0.050, frame(11, 1)),
            (Side::Right, 0.055, frame(500, 2)),
            (Side::Right, 0.104, frame(501, 2)),
            (Side::Left, 0.100, frame(12, 1)),
        ];

        for message in messages {
            sender.send(Ok(message)).unwrap();
        }

        assert_eq!(
            source.next_measurement().unwrap(),
            [vec![frame(11, 1), frame(500, 2)]]
        );
        assert_eq!(
            source.next_measurement().unwrap(),
            [vec![frame(12, 1), frame(501, 2)]]
        );

        sender.send(Err(Error::EndOfRecording)).unwrap();
        assert!(matches!(
            source.next_measurement(),
            Err(Error::EndOfRecording)
        ));
    }

    /// Returns a fake board with `marker` that fails after `fail_after` frames.
    fn board(marker: i16, fail_after: Option<u32>) -> Box<dyn Source> {
        Box::new(FakeBoard {
            setup: setup(),
            tick: 0,
            marker,
            fail_after,
            panics: false,
        })
    }

    #[test]
    fn one_failing_board_ends_the_session() {
        let mut source = DualSource::new(board(1, None), board(2, Some(3))).unwrap();
        source.matcher = TimeMatcher::new(10.0, MAX_PENDING).unwrap();
        // The live board keeps streaming; the error of the other board still arrives.
        let error = (0..1000)
            .find_map(|_| source.next_measurement().err())
            .expect("the error of the failing board ends the session");

        assert!(
            matches!(error, Error::Unsupported("unplugged board")),
            "{error}"
        );
    }

    #[test]
    fn one_panicking_board_ends_the_session() {
        let panicking = Box::new(FakeBoard {
            setup: setup(),
            tick: 0,
            marker: 2,
            fail_after: Some(3),
            panics: true,
        });
        let mut source = DualSource::new(board(1, None), panicking).unwrap();
        source.matcher = TimeMatcher::new(10.0, MAX_PENDING).unwrap();
        // Without the guard, the live board keeps the channel open and this blocks forever.
        let error = (0..1000)
            .find_map(|_| source.next_measurement().err())
            .expect("the panic of the reader ends the session");

        assert!(matches!(error, Error::Stopped(_)), "{error}");
    }

    #[test]
    fn reads_two_fake_boards() {
        let mut source = DualSource::new(board(1, None), board(2, None)).unwrap();
        // A wide tolerance, so that the test does not depend on thread timing.
        source.matcher = TimeMatcher::new(10.0, MAX_PENDING).unwrap();

        for _ in 0..5 {
            let measurement = source.next_measurement().unwrap();
            let [group] = measurement.as_slice() else {
                panic!("one group");
            };
            assert_eq!((group[0].1[0].re, group[1].1[0].re), (1, 2));
        }

        assert_eq!(source.setup().session.groups[0].len(), 2);
        // Dropping the source ends the reader threads at their next send.
    }
}
