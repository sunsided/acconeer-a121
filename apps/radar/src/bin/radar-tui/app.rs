//! App state and input handling.

use std::io;
use std::path::PathBuf;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use radar::presets::Preset;
use radar::{Command, DetectorView, Event, PipelineConfig, Session, Setup, View};
use ratatui::DefaultTerminal;
use ratatui::crossterm::event::{self, KeyCode, KeyEvent, KeyEventKind};

/// How long to wait for input before the next redraw.
const FRAME_TIME: Duration = Duration::from_millis(33);

/// Step of the CFAR threshold keys, in dB.
const THRESHOLD_STEP_DB: f32 = 1.0;

/// The TUI state.
pub struct App {
    /// The running session.
    pub session: Session,
    /// The current setup. `None` until the session starts.
    pub setup: Option<Setup>,
    /// The latest view of the range-Doppler pipeline.
    pub view: Option<View>,
    /// The latest view of the detector, in a detector mode.
    pub detector: Option<DetectorView>,
    /// The selected preset.
    pub preset: Preset,
    /// The pipeline parameters.
    pub pipeline: PipelineConfig,
    /// The active recording file.
    pub recording: Option<PathBuf>,
    /// Status line text.
    pub status: String,
    /// The last error, shown until the next status.
    pub error: Option<String>,
    /// Keeps the shown view while new views arrive.
    pub paused: bool,
    /// Ends the main loop.
    quit: bool,
}

impl App {
    /// Creates the app state for a started session.
    pub fn new(session: Session, preset: Preset) -> Self {
        let status = format!("{} · press ? for keys", session.description());

        Self {
            session,
            setup: None,
            view: None,
            detector: None,
            preset,
            pipeline: PipelineConfig::default(),
            recording: None,
            status,
            error: None,
            paused: false,
            quit: false,
        }
    }

    /// Runs the draw and input loop until the user quits.
    ///
    /// # Errors
    ///
    /// Returns terminal I/O errors.
    pub fn run(mut self, terminal: &mut DefaultTerminal) -> io::Result<()> {
        while !self.quit {
            self.handle_events();
            terminal.draw(|frame| crate::ui::draw(frame, &self))?;

            if event::poll(FRAME_TIME)?
                && let event::Event::Key(key) = event::read()?
            {
                self.handle_key(key);
            }
        }

        Ok(())
    }

    /// Applies all waiting session events.
    fn handle_events(&mut self) {
        for event in self.session.poll() {
            match event {
                Event::Started(setup) => {
                    self.setup = Some(*setup);
                    self.view = None;
                    self.detector = None;
                }
                Event::View(view) if !self.paused => self.view = Some(*view),
                Event::Detector(view) if !self.paused => self.detector = Some(*view),
                Event::View(_) | Event::Detector(_) => {}
                Event::Status(text) => {
                    self.status = text;
                    self.error = None;
                }
                Event::Error(text) => self.error = Some(text),
            }
        }
    }

    /// Handles one key press.
    fn handle_key(&mut self, key: KeyEvent) {
        if key.kind != KeyEventKind::Press {
            return;
        }

        match key.code {
            KeyCode::Char('q') | KeyCode::Esc => self.quit = true,
            KeyCode::Char(' ') => self.paused = !self.paused,
            KeyCode::Char('r') => self.toggle_recording(),
            KeyCode::Char('1') => self.select_preset(Preset::RangeDoppler),
            KeyCode::Char('2') => self.select_preset(Preset::Presence),
            KeyCode::Char('3') => self.select_preset(Preset::Distance),
            KeyCode::Char('4') => self.select_preset(Preset::DistanceDetector),
            KeyCode::Char('5') => self.select_preset(Preset::Speed),
            KeyCode::Char('+') => self.change_threshold(THRESHOLD_STEP_DB),
            KeyCode::Char('-') => self.change_threshold(-THRESHOLD_STEP_DB),
            KeyCode::Char('i') => self.toggle_integration(),
            KeyCode::Char('s') => self.toggle_static_targets(),
            KeyCode::Char('?') => {
                self.status = "q quit · space pause · r record · 1/2/3 preset · 4 distance detector · 5 speed · +/- CFAR dB · i integration · s static targets".into();
            }
            _ => {}
        }
    }

    /// Starts a recording with a time-stamped name, or stops the active one.
    fn toggle_recording(&mut self) {
        if self.recording.take().is_some() {
            self.session.send(Command::StopRecording);
            return;
        }

        let seconds = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let path = PathBuf::from(format!("recording-{seconds}.a121rec"));
        self.session.send(Command::StartRecording(path.clone()));
        self.recording = Some(path);
    }

    /// Reconfigures a live sensor with a preset. Replays report an error.
    ///
    /// The distance detector calibrates first, which takes a moment.
    fn select_preset(&mut self, preset: Preset) {
        self.preset = preset;
        self.recording = None;
        self.session.send(Command::Reconfigure(preset.mode()));
    }

    /// Changes the CFAR threshold.
    fn change_threshold(&mut self, delta_db: f32) {
        self.pipeline.cfar.threshold_db =
            (self.pipeline.cfar.threshold_db + delta_db).clamp(0.0, 40.0);
        self.apply_pipeline();
    }

    /// Switches the non-coherent integration between off and the default.
    fn toggle_integration(&mut self) {
        let default = PipelineConfig::default().integration_frames;
        self.pipeline.integration_frames = if self.pipeline.integration_frames > 0.0 {
            0.0
        } else {
            default
        };
        self.apply_pipeline();
    }

    /// Switches between hiding and showing targets near zero velocity.
    fn toggle_static_targets(&mut self) {
        let default = PipelineConfig::default().min_speed_mps;
        self.pipeline.min_speed_mps = if self.pipeline.min_speed_mps > 0.0 {
            0.0
        } else {
            default
        };
        self.apply_pipeline();
    }

    /// Sends the pipeline parameters to the session.
    fn apply_pipeline(&self) {
        self.session
            .send(Command::SetPipeline(self.pipeline.clone()));
    }
}
