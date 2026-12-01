//! Pipeline and display controls.

use eframe::egui::{ComboBox, DragValue, Slider, Ui};
use radar_core::{AmplitudeMethod, PipelineConfig};

/// Draws the pipeline controls. Returns `true` if a value changed.
pub fn pipeline(ui: &mut Ui, config: &mut PipelineConfig) -> bool {
    let mut changed = false;

    ui.heading("Processing");
    changed |= amplitude_method(ui, &mut config.amplitude);
    changed |= ui
        .add(Slider::new(&mut config.integration_frames, 0.0..=20.0).text("integration [frames]"))
        .on_hover_text(
            "Time constant of the non-coherent integration of the range-Doppler map. 0 is off.",
        )
        .changed();
    changed |= ui
        .add(Slider::new(&mut config.min_speed_mps, 0.0..=0.5).text("min. speed [m/s]"))
        .on_hover_text("Targets slower than this are dropped. 0 keeps static targets.")
        .changed();

    ui.separator();
    ui.heading("CFAR");
    let cfar = &mut config.cfar;
    changed |= ui
        .add(Slider::new(&mut cfar.threshold_db, 0.0..=40.0).text("threshold [dB]"))
        .changed();
    changed |= cell_counts(ui, "guard", &mut cfar.guard_rows, &mut cfar.guard_cols);
    changed |= cell_counts(ui, "training", &mut cfar.train_rows, &mut cfar.train_cols);
    changed |= ui
        .checkbox(&mut cfar.peaks_only, "local peaks only")
        .changed();

    changed
}

/// Draws the amplitude method selector. Returns `true` if it changed.
fn amplitude_method(ui: &mut Ui, method: &mut AmplitudeMethod) -> bool {
    let before = *method;

    ComboBox::from_label("amplitude")
        .selected_text(method_name(*method))
        .show_ui(ui, |ui| {
            for option in [
                AmplitudeMethod::Coherent,
                AmplitudeMethod::Noncoherent,
                AmplitudeMethod::FftMax,
            ] {
                ui.selectable_value(method, option, method_name(option));
            }
        });

    *method != before
}

/// Returns the display name of an amplitude method.
fn method_name(method: AmplitudeMethod) -> &'static str {
    match method {
        AmplitudeMethod::Coherent => "coherent",
        AmplitudeMethod::Noncoherent => "non-coherent",
        AmplitudeMethod::FftMax => "FFT max",
    }
}

/// Draws a pair of cell counts (velocity rows, distance columns). Returns `true` on change.
fn cell_counts(ui: &mut Ui, label: &str, rows: &mut usize, cols: &mut usize) -> bool {
    ui.horizontal(|ui| {
        let rows_changed = ui
            .add(DragValue::new(rows).range(0..=8).prefix("v "))
            .changed();
        let cols_changed = ui
            .add(DragValue::new(cols).range(0..=16).prefix("d "))
            .changed();
        ui.label(format!("{label} cells"));

        rows_changed || cols_changed
    })
    .inner
}
