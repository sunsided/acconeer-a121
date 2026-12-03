//! Background thread that runs a source and the pipeline.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TryRecvError, TrySendError};
use std::thread::{self, JoinHandle};

use crate::detector::{DetectorRunner, DetectorView, Mode};
use crate::pipeline::DualPipeline;
use crate::record::Recorder;
use crate::source::first_sensors;
use crate::{Error, Pipeline, PipelineConfig, SessionFrames, Setup, Source, View};

/// Number of views that can wait for the UI. Newer views are dropped while it is full.
const VIEW_QUEUE: usize = 4;

/// A request from the UI to the session thread.
#[derive(Debug, Clone)]
pub enum Command {
    /// Applies a new sensor configuration or detector (live sources only).
    Reconfigure(Mode),
    /// Replaces the pipeline parameters and resets the filters.
    SetPipeline(PipelineConfig),
    /// Starts recording into a file.
    StartRecording(PathBuf),
    /// Stops recording.
    StopRecording,
    /// Ends the session thread.
    Stop,
}

/// A message from the session thread to the UI.
#[derive(Debug, Clone)]
pub enum Event {
    /// The session (re)started with this setup.
    Started(Box<Setup>),
    /// One frame, processed by the range-Doppler pipeline. A two-sensor session adds the
    /// bilateration.
    View(Box<View>),
    /// One measurement, processed by the detector of the setup.
    Detector(Box<DetectorView>),
    /// Information for the status line.
    Status(String),
    /// A failure. The session thread ends after a source error.
    Error(String),
}

/// Handle of a running session thread. Dropping it stops the thread.
pub struct Session {
    /// Requests to the thread.
    commands: Sender<Command>,
    /// Events from the thread.
    events: Receiver<Event>,
    /// The thread. `None` after a join.
    thread: Option<JoinHandle<()>>,
    /// Description of the source.
    description: String,
}

impl Session {
    /// Starts a session thread for `source`.
    ///
    /// # Panics
    ///
    /// Panics if the OS cannot create a thread.
    #[must_use]
    pub fn spawn(source: Box<dyn Source>, pipeline: PipelineConfig) -> Self {
        let (command_tx, command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::sync_channel(VIEW_QUEUE);
        let description = source.describe();

        let thread = thread::Builder::new()
            .name("radar-session".into())
            .spawn(move || Worker::new(source, pipeline, command_rx, event_tx).run())
            .expect("the OS can spawn a thread");

        Self {
            commands: command_tx,
            events: event_rx,
            thread: Some(thread),
            description,
        }
    }

    /// Returns a description of the source.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// Sends a command. Commands to a finished session are dropped.
    pub fn send(&self, command: Command) {
        // A send error only means the thread ended; it already reported why.
        self.commands.send(command).ok();
    }

    /// Returns all waiting events without blocking.
    #[must_use]
    pub fn poll(&self) -> Vec<Event> {
        self.events.try_iter().collect()
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.commands.send(Command::Stop).ok();

        // Drain so a blocked sender in the thread can finish.
        while self.events.try_recv().is_ok() {}

        if let Some(thread) = self.thread.take() {
            thread.join().ok();
        }
    }
}

/// State of the session thread.
struct Worker {
    /// The frame source.
    source: Box<dyn Source>,
    /// Pipeline parameters.
    pipeline_config: PipelineConfig,
    /// The processing of the current setup. `None` until the first setup.
    processing: Option<Processing>,
    /// The active recording.
    recorder: Option<Recorder>,
    /// Requests from the UI.
    commands: Receiver<Command>,
    /// Events to the UI.
    events: SyncSender<Event>,
}

impl Worker {
    /// Creates the worker state.
    fn new(
        source: Box<dyn Source>,
        pipeline_config: PipelineConfig,
        commands: Receiver<Command>,
        events: SyncSender<Event>,
    ) -> Self {
        Self {
            source,
            pipeline_config,
            processing: None,
            recorder: None,
            commands,
            events,
        }
    }

    /// Runs until a stop command, a closed UI, or a source error.
    fn run(mut self) {
        if let Err(error) = self.restart_pipeline() {
            self.report(Event::Error(error.to_string()));
            return;
        }

        loop {
            match self.handle_commands() {
                Ok(true) => {}
                Ok(false) => return,
                Err(error) => self.report(Event::Error(error.to_string())),
            }

            if let Err(error) = self.step() {
                self.report(Event::Error(error.to_string()));
                return;
            }
        }
    }

    /// Reads, records and processes one measurement, then sends the view.
    ///
    /// The recording holds all sensors. The processing gets the first sensor of each
    /// group, or both sensors for bilateration.
    fn step(&mut self) -> Result<(), Error> {
        let measurement = self.source.next_measurement()?;

        if let Some(recorder) = &mut self.recorder {
            recorder.write(&measurement)?;
        }

        let Some(processing) = &mut self.processing else {
            return Ok(());
        };

        let event = processing.process(measurement)?;
        // A full queue drops the view: the UI is slower than the sensor. A closed queue
        // ends the thread on the next command poll.
        match self.events.try_send(event) {
            Ok(()) | Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) => Ok(()),
        }
    }

    /// Handles all waiting commands. Returns `false` if the thread must end.
    fn handle_commands(&mut self) -> Result<bool, Error> {
        loop {
            let command = match self.commands.try_recv() {
                Ok(command) => command,
                Err(TryRecvError::Empty) => return Ok(true),
                Err(TryRecvError::Disconnected) => return Ok(false),
            };

            match command {
                Command::Stop => return Ok(false),
                Command::Reconfigure(mode) => {
                    if let Mode::Sensor(config) = &mode {
                        config.validate()?;
                    }

                    self.stop_recording()?;
                    self.report(Event::Status(setup_status(&mode).into()));
                    self.source.reconfigure(&mode)?;
                    self.restart_pipeline()?;
                }
                Command::SetPipeline(config) => {
                    self.pipeline_config = config;
                    self.restart_pipeline()?;
                }
                Command::StartRecording(path) => self.start_recording(&path)?,
                Command::StopRecording => self.stop_recording()?,
            }
        }
    }

    /// Builds the pipeline or detector for the current setup and announces the setup. A
    /// setup with two sensors in its first group gets the bilateration pipeline.
    fn restart_pipeline(&mut self) -> Result<(), Error> {
        let setup = self.source.setup().clone();
        self.processing = Some(match &setup.detector {
            Some(detector) => Processing::Detector(DetectorRunner::new(&setup, detector)?),
            None if setup.session.groups.first().is_some_and(|g| g.len() == 2) => {
                Processing::Dual(Box::new(DualPipeline::new(&setup, &self.pipeline_config)?))
            }
            None => Processing::Pipeline(Box::new(Pipeline::new(
                &setup,
                self.pipeline_config.clone(),
            )?)),
        });
        self.report(Event::Started(Box::new(setup)));

        Ok(())
    }

    /// Starts a recording with the current setup.
    fn start_recording(&mut self, path: &Path) -> Result<(), Error> {
        self.stop_recording()?;
        self.recorder = Some(Recorder::create(path, self.source.setup())?);
        self.report(Event::Status(format!("recording to {}", path.display())));

        Ok(())
    }

    /// Flushes and closes the active recording, if any.
    fn stop_recording(&mut self) -> Result<(), Error> {
        if let Some(mut recorder) = self.recorder.take() {
            recorder.flush()?;
            self.report(Event::Status("recording stopped".into()));
        }

        Ok(())
    }

    /// Sends an event. Blocks while the queue is full, so status and errors are not lost.
    fn report(&self, event: Event) {
        // A send error only means the UI is gone; the thread ends on the next command poll.
        self.events.send(event).ok();
    }
}

/// The processing of a setup: the range-Doppler pipeline or a detector.
enum Processing {
    /// The range-Doppler pipeline on the first group.
    Pipeline(Box<Pipeline>),
    /// The detector of the setup on all groups.
    Detector(DetectorRunner),
    /// The range-Doppler pipeline per sensor and bilateration on a two-sensor group.
    Dual(Box<DualPipeline>),
}

impl Processing {
    /// Processes one measurement and returns the view event.
    fn process(&mut self, measurement: SessionFrames) -> Result<Event, Error> {
        let missing = || Error::Format("measurement without frames".into());

        match self {
            Self::Pipeline(pipeline) => {
                let (info, data) = measurement
                    .first()
                    .and_then(|group| group.first())
                    .ok_or_else(missing)?;
                Ok(Event::View(Box::new(pipeline.process(*info, data)?)))
            }
            Self::Detector(detector) => Ok(Event::Detector(Box::new(
                detector.process(&first_sensors(measurement)?)?,
            ))),
            Self::Dual(pipeline) => {
                let group = measurement.first().ok_or_else(missing)?;
                Ok(Event::View(Box::new(pipeline.process(group)?)))
            }
        }
    }
}

/// Returns the status text while a source sets up `mode`.
fn setup_status(mode: &Mode) -> &'static str {
    match mode {
        Mode::Sensor(_) => "setting up the sensor …",
        Mode::Speed(_) => "setting up the speed detector …",
        Mode::Distance(_) => "calibrating the distance detector: keep the scene still …",
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(mut recorder) = self.recorder.take() {
            // Best effort on shutdown; there is no UI left to report to.
            recorder.flush().ok();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use a121::SensorEntry;

    use super::*;
    use crate::presets::Preset;

    /// A source with sensors 1 and 2 in one group that never delivers a frame.
    struct DualSetupSource {
        /// The two-sensor setup.
        setup: Setup,
    }

    impl Source for DualSetupSource {
        fn setup(&self) -> &Setup {
            &self.setup
        }

        fn next_measurement(&mut self) -> Result<SessionFrames, Error> {
            Err(Error::EndOfRecording)
        }

        fn describe(&self) -> String {
            "dual setup".into()
        }
    }

    #[test]
    fn invalid_bilateration_config_reaches_the_ui() {
        let config = Preset::RangeDoppler.sensor_config().unwrap();
        let mut setup = Setup::offline(config.clone(), 1000);
        setup.session.groups[0]
            .push(SensorEntry {
                sensor_id: 2,
                config,
            })
            .unwrap();
        let mut pipeline = PipelineConfig::default();
        pipeline.bilateration.sensor_spacing_m = 0.0;

        let session = Session::spawn(Box::new(DualSetupSource { setup }), pipeline);
        let event = session
            .events
            .recv_timeout(Duration::from_secs(10))
            .unwrap();

        assert!(
            matches!(&event, Event::Error(text) if text.contains("bilateration")),
            "{event:?}"
        );
    }
}
