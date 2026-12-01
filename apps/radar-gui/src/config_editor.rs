//! Editor for the sensor configuration, like the RSS `acc_config_*` setters.

use a121::{IdleState, MAX_SUBSWEEPS, Prf, Profile, SensorConfig, SubsweepConfig};
use eframe::egui::{Checkbox, CollapsingHeader, ComboBox, DragValue, Ui};

/// A draft sensor configuration that the user edits before it is applied.
pub struct ConfigEditor {
    /// The draft.
    draft: SensorConfig,
    /// Validation error of the draft, if any.
    error: Option<String>,
}

impl ConfigEditor {
    /// Creates an editor with `config` as the draft.
    pub fn new(config: SensorConfig) -> Self {
        Self {
            draft: config,
            error: None,
        }
    }

    /// Replaces the draft, for example after a preset change.
    pub fn load(&mut self, config: SensorConfig) {
        self.draft = config;
        self.error = None;
    }

    /// Draws the editor. Returns the config to apply when the user presses Apply and the
    /// draft is valid.
    pub fn show(&mut self, ui: &mut Ui) -> Option<SensorConfig> {
        ui.heading("Sensor config");
        frame_fields(ui, &mut self.draft);
        self.subsweeps(ui);

        let apply = ui.button("Apply to sensor").clicked();
        if let Some(error) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
        }

        if !apply {
            return None;
        }

        match self.draft.validate() {
            Ok(()) => {
                self.error = None;
                Some(self.draft.clone())
            }
            Err(error) => {
                self.error = Some(error.to_string());
                None
            }
        }
    }

    /// Draws one section per subsweep, plus add and remove buttons.
    fn subsweeps(&mut self, ui: &mut Ui) {
        let mut remove = None;
        let count = self.draft.subsweeps.len();

        for (index, subsweep) in self.draft.subsweeps.iter_mut().enumerate() {
            CollapsingHeader::new(format!("subsweep {index}"))
                .default_open(index == 0)
                .show(ui, |ui| {
                    subsweep_fields(ui, subsweep);
                    if count > 1 && ui.button("remove").clicked() {
                        remove = Some(index);
                    }
                });
        }

        if let Some(index) = remove {
            self.draft.subsweeps.remove(index);
        }

        if self.draft.subsweeps.len() < MAX_SUBSWEEPS && ui.button("add subsweep").clicked() {
            let last = self.draft.subsweeps.last().copied().unwrap_or_default();
            // Capacity is checked by the condition above.
            self.draft.subsweeps.push(last).ok();
        }
    }
}

/// Draws the frame-level fields.
fn frame_fields(ui: &mut Ui, config: &mut SensorConfig) {
    ui.horizontal(|ui| {
        ui.add(DragValue::new(&mut config.sweeps_per_frame).range(1..=4095));
        ui.label("sweeps per frame");
    });
    optional_rate(ui, "sweep rate [Hz]", &mut config.sweep_rate);
    optional_rate(ui, "frame rate [Hz]", &mut config.frame_rate);
    ui.add(Checkbox::new(
        &mut config.continuous_sweep_mode,
        "continuous sweep mode",
    ));
    ui.add(Checkbox::new(
        &mut config.double_buffering,
        "double buffering",
    ));
    idle_state(ui, "inter frame idle", &mut config.inter_frame_idle_state);
    idle_state(ui, "inter sweep idle", &mut config.inter_sweep_idle_state);
}

/// Draws the fields of one subsweep.
fn subsweep_fields(ui: &mut Ui, subsweep: &mut SubsweepConfig) {
    let distance = |p: i32| f64::from(p) * f64::from(a121::APPROX_BASE_STEP_LENGTH_M);

    ui.horizontal(|ui| {
        ui.add(DragValue::new(&mut subsweep.start_point).range(-275..=10_000));
        ui.label(format!(
            "start point ({:.3} m)",
            distance(subsweep.start_point)
        ));
    });
    ui.horizontal(|ui| {
        ui.add(DragValue::new(&mut subsweep.num_points).range(1..=4095));
        ui.label("points");
    });
    ui.horizontal(|ui| {
        ComboBox::from_id_salt(ui.next_auto_id())
            .selected_text(subsweep.step_length.to_string())
            .show_ui(ui, |ui| {
                for step in [1_u16, 2, 3, 4, 6, 8, 12, 24, 48, 72] {
                    ui.selectable_value(&mut subsweep.step_length, step, step.to_string());
                }
            });
        ui.label(format!("step length (end {:.3} m)", end_m(subsweep)));
    });
    enum_combo(ui, "profile", &mut subsweep.profile, &Profile::ALL, |p| {
        format!("profile {}", p.number())
    });
    enum_combo(ui, "PRF", &mut subsweep.prf, &Prf::ALL, |p| {
        format!(
            "{:.1} MHz (≤ {:.1} m)",
            f64::from(p.frequency_hz()) / 1e6,
            p.max_measurable_distance_m()
        )
    });
    ui.horizontal(|ui| {
        ui.add(DragValue::new(&mut subsweep.hwaas).range(1..=511));
        ui.label("HWAAS");
    });
    ui.horizontal(|ui| {
        ui.add(DragValue::new(&mut subsweep.receiver_gain).range(0..=23));
        ui.label("receiver gain");
    });
    ui.checkbox(&mut subsweep.enable_tx, "TX enabled");
    ui.checkbox(&mut subsweep.phase_enhancement, "phase enhancement");
    ui.checkbox(
        &mut subsweep.iq_imbalance_compensation,
        "IQ imbalance compensation",
    );
    ui.checkbox(&mut subsweep.enable_loopback, "loopback");
}

/// Returns the approximate end of a subsweep, in meters.
#[expect(clippy::cast_precision_loss, reason = "end points stay far below 2^52")]
fn end_m(subsweep: &SubsweepConfig) -> f64 {
    subsweep.end_point() as f64 * f64::from(a121::APPROX_BASE_STEP_LENGTH_M)
}

/// Draws an optional rate: a checkbox to set it and a value when set.
fn optional_rate(ui: &mut Ui, label: &str, rate: &mut Option<f32>) {
    ui.horizontal(|ui| {
        let mut enabled = rate.is_some();
        if ui.checkbox(&mut enabled, label).changed() {
            *rate = enabled.then_some(10.0);
        }

        if let Some(value) = rate {
            ui.add(DragValue::new(value).range(0.1..=10_000.0).speed(1.0));
        }
    });
}

/// Draws an idle state selector.
fn idle_state(ui: &mut Ui, label: &str, state: &mut IdleState) {
    enum_combo(
        ui,
        label,
        state,
        &[IdleState::DeepSleep, IdleState::Sleep, IdleState::Ready],
        |s| format!("{s:?}"),
    );
}

/// Draws a combo box over a fixed list of values.
fn enum_combo<T: Copy + PartialEq>(
    ui: &mut Ui,
    label: &str,
    value: &mut T,
    options: &[T],
    name: impl Fn(T) -> String,
) {
    ComboBox::from_label(label)
        .selected_text(name(*value))
        .show_ui(ui, |ui| {
            for &option in options {
                ui.selectable_value(value, option, name(option));
            }
        });
}
