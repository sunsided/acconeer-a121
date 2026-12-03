//! App state and window layout.

use std::path::PathBuf;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use eframe::egui::{self, Color32, ComboBox, RichText, Slider, Ui};
use radar::presets::Preset;
use radar::{Command, DetectorView, Event, Mode, PipelineConfig, Session, Setup, View};

use crate::config_editor::ConfigEditor;
use crate::plots::{self, PlotTextures};

/// Redraw interval while waiting for frames.
const REPAINT_INTERVAL: Duration = Duration::from_millis(16);

/// The GUI state.
pub struct App {
    /// The running session.
    session: Session,
    /// The current setup. `None` until the session starts.
    setup: Option<Setup>,
    /// The latest view of the range-Doppler pipeline.
    view: Option<View>,
    /// The latest view of the detector, in a detector mode.
    detector: Option<DetectorView>,
    /// The selected preset.
    preset: Preset,
    /// The pipeline parameters.
    pipeline: PipelineConfig,
    /// The sensor config editor.
    editor: ConfigEditor,
    /// The active recording file.
    recording: Option<PathBuf>,
    /// Status line text.
    status: String,
    /// The last error.
    error: Option<String>,
    /// Keeps the shown view while new views arrive.
    paused: bool,
    /// Color range of the heatmaps below their largest value, in dB.
    dynamic_range_db: f32,
    /// Heatmap textures.
    textures: PlotTextures,
}

impl App {
    /// Creates the app state for a started session.
    pub fn new(
        session: Session,
        preset: Preset,
        recording: Option<PathBuf>,
        pipeline: PipelineConfig,
    ) -> Self {
        Self {
            status: session.description().to_owned(),
            session,
            setup: None,
            view: None,
            detector: None,
            preset,
            pipeline,
            editor: ConfigEditor::new(preset.sensor_config().unwrap_or_default()),
            recording,
            error: None,
            paused: false,
            dynamic_range_db: 40.0,
            textures: PlotTextures::new(),
        }
    }

    /// Applies all waiting session events.
    fn handle_events(&mut self) {
        for event in self.session.poll() {
            match event {
                Event::Started(setup) => {
                    self.editor.load(setup.config().clone());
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

    /// Draws the top bar: preset, pause, recording and status.
    fn top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            self.preset_selector(ui);
            ui.toggle_value(&mut self.paused, "⏸ pause");
            self.record_button(ui);
            ui.separator();
            self.frame_status(ui);
            ui.separator();

            match &self.error {
                Some(error) => ui.colored_label(ui.visuals().error_fg_color, error),
                None => ui.weak(&self.status),
            };
        });
    }

    /// Draws the preset selector and reconfigures the sensor on a change.
    fn preset_selector(&mut self, ui: &mut Ui) {
        let before = self.preset;

        ComboBox::from_id_salt("preset")
            .selected_text(self.preset.name())
            .show_ui(ui, |ui| {
                for preset in Preset::ALL {
                    ui.selectable_value(&mut self.preset, preset, preset.name());
                }
            });

        if self.preset != before {
            self.reconfigure(self.preset.mode());
        }
    }

    /// Draws the record button and starts or stops a recording.
    fn record_button(&mut self, ui: &mut Ui) {
        let label = if self.recording.is_some() {
            "⏹ stop recording"
        } else {
            "⏺ record"
        };
        if !ui.button(label).clicked() {
            return;
        }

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

    /// Draws frame rate, temperature and sensor warnings.
    fn frame_status(&self, ui: &mut Ui) {
        let status = match (&self.detector, &self.view) {
            (Some(view), _) => (view.frame_rate_hz, view.info, view.frame_index),
            (None, Some(view)) => (view.frame_rate_hz, view.info, view.frame_index),
            (None, None) => {
                ui.label("waiting for frames …");
                return;
            }
        };
        let (rate_hz, info, index) = status;

        ui.label(format!(
            "{rate_hz:5.1} Hz · {} °C · frame {index}",
            info.temperature
        ));
        if info.data_saturated {
            ui.label(RichText::new("SATURATED").color(Color32::RED).strong());
        }
        if info.calibration_needed {
            ui.label(RichText::new("RECALIBRATE").color(Color32::YELLOW).strong());
        }
        if self.recording.is_some() {
            ui.label(RichText::new("● REC").color(Color32::RED).strong());
        }
    }

    /// Draws the side panel: presence, processing, display and sensor config. In a
    /// detector mode, it shows the detector setup instead.
    fn side_panel(&mut self, ui: &mut Ui) {
        if let Some(detector) = self.setup.as_ref().and_then(|s| s.detector.as_ref()) {
            detector_info(ui, detector);
            return;
        }

        egui::ScrollArea::vertical().show(ui, |ui| {
            self.presence(ui);
            ui.separator();

            if crate::controls::pipeline(ui, &mut self.pipeline) {
                self.session
                    .send(Command::SetPipeline(self.pipeline.clone()));
            }

            ui.separator();
            ui.heading("Display");
            ui.add(Slider::new(&mut self.dynamic_range_db, 10.0..=80.0).text("dynamic range [dB]"));
            ui.separator();

            if let Some(config) = self.editor.show(ui) {
                self.reconfigure(Mode::Sensor(config));
            }

            if let Some(setup) = &self.setup {
                ui.separator();
                ui.weak(format!(
                    "sensor: {} points/sweep · max sweep rate {:.0} Hz · step {:.2} mm",
                    setup.metadata.sweep_data_length,
                    setup.metadata.max_sweep_rate,
                    setup.metadata.base_step_length_m * 1000.0
                ));
            }
        });
    }

    /// Draws the presence detector state.
    fn presence(&self, ui: &mut Ui) {
        ui.heading("Presence");
        let Some(presence) = self.view.as_ref().and_then(|v| v.presence.as_ref()) else {
            ui.weak("needs a frame rate and > 3 sweeps per frame");
            return;
        };

        if presence.presence_detected {
            ui.label(
                RichText::new(format!("PRESENT at {:.2} m", presence.presence_distance_m))
                    .color(Color32::from_rgb(80, 220, 120))
                    .strong(),
            );
        } else {
            ui.weak("no presence");
        }

        ui.label(format!(
            "intra (fast motion): {:.2}",
            presence.intra_presence_score
        ));
        ui.label(format!(
            "inter (slow motion): {:.2}",
            presence.inter_presence_score
        ));
    }

    /// Draws the plots and the target list, or the detector view.
    fn central(&mut self, ui: &mut Ui) {
        if let Some(view) = &self.detector {
            crate::detector::show(ui, view);
            return;
        }

        let Some(view) = &self.view else {
            ui.centered_and_justified(|ui| ui.label("waiting for frames …"));
            return;
        };

        let height = (ui.available_height() / 2.0 - 8.0).max(120.0);
        ui.columns(2, |columns| {
            plots::range_profile(&mut columns[0], view, height);
            plots::range_doppler(
                &mut columns[0],
                view,
                &mut self.textures,
                self.dynamic_range_db,
                height,
            );
            match &view.bilateration {
                Some(bilateration) => {
                    plots::bilateration(&mut columns[1], view, bilateration, height);
                }
                None => plots::waterfall(
                    &mut columns[1],
                    view,
                    &mut self.textures,
                    self.dynamic_range_db,
                    height,
                ),
            }
            target_list(&mut columns[1], view);
        });
    }

    /// Sends a new sensor config or detector and stops a recording, which belongs to the
    /// old setup.
    fn reconfigure(&mut self, mode: Mode) {
        self.recording = None;
        self.session.send(Command::Reconfigure(mode));
    }
}

/// Draws the setup of a detector mode in the side panel.
fn detector_info(ui: &mut Ui, detector: &radar::detector::DetectorSetup) {
    use radar::detector::DetectorSetup;

    match detector {
        DetectorSetup::Distance { config, .. } => {
            ui.heading("Distance detector");
            ui.label(format!(
                "range {:.2} m to {:.2} m",
                config.start_m, config.end_m
            ));
            ui.label(format!("max profile {:?}", config.max_profile));
            ui.label(format!("threshold {:?}", config.threshold_method));
            ui.weak(
                "Calibrated at start (offset, noise). Select the preset again to \
                 calibrate again, with a still scene.",
            );
        }
        DetectorSetup::Speed { config } => {
            ui.heading("Speed detector");
            ui.label(format!("max speed {:.1} m/s", config.max_speed));
            ui.label(format!(
                "{} points from point {}",
                config.num_points, config.start_point
            ));
            ui.label(format!("threshold {:.0} × median", config.threshold));
        }
    }
}

/// Draws the confirmed tracks and the CFAR targets as lists.
fn target_list(ui: &mut Ui, view: &View) {
    let confirmed: Vec<_> = view.tracks.iter().filter(|t| t.confirmed).collect();
    ui.heading(format!("Tracks ({})", confirmed.len()));
    egui::Grid::new("tracks").striped(true).show(ui, |ui| {
        ui.strong("ID");
        ui.strong("distance");
        ui.strong("velocity");
        ui.end_row();

        for track in confirmed {
            ui.label(format!("#{}", track.id));
            ui.label(format!("{:.2} m", track.distance_m));
            ui.label(format!("{:+.2} m/s", track.velocity_mps));
            ui.end_row();
        }
    });
    ui.separator();

    ui.heading(format!("Targets ({})", view.targets.len()));
    egui::Grid::new("targets").striped(true).show(ui, |ui| {
        ui.strong("distance");
        ui.strong("velocity");
        ui.strong("SNR");
        ui.end_row();

        for target in view.targets.iter().take(12) {
            ui.label(format!("{:.2} m", target.distance_m));
            ui.label(format!("{:+.2} m/s", target.velocity_mps));
            ui.label(format!("{:.1} dB", target.snr_db));
            ui.end_row();
        }
    });
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.handle_events();

        egui::Panel::top("top").show(ui, |ui| self.top_bar(ui));
        egui::Panel::left("side")
            .resizable(true)
            .show(ui, |ui| self.side_panel(ui));
        egui::CentralPanel::default().show(ui, |ui| self.central(ui));

        ui.ctx().request_repaint_after(REPAINT_INTERVAL);
    }
}
