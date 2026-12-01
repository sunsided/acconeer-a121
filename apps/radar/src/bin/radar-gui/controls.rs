//! Pipeline and display controls.

use eframe::egui::{ComboBox, Slider, Ui};
use radar::{AmplitudeMethod, PipelineConfig};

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
        .on_hover_text("Power above the median power of the map.")
        .changed();
    changed |= ui
        .checkbox(&mut cfar.peaks_only, "local peaks only")
        .changed();

    ui.separator();
    ui.heading("Clustering");
    let cluster = &mut config.cluster;
    changed |= ui
        // Capped near the tested plateau: larger gates chain separate objects into one.
        .add(Slider::new(&mut cluster.range_gate_m, 0.0..=0.5).text("range gate [m]"))
        .on_hover_text(
            "Targets closer than this in distance, and closer than the velocity gate in \
             velocity, form one object.",
        )
        .changed();
    changed |= ui
        .add(Slider::new(&mut cluster.velocity_gate_mps, 0.0..=1.0).text("velocity gate [m/s]"))
        .on_hover_text(
            "Targets closer than this in velocity, and closer than the range gate in \
             distance, form one object. A gate of 0 gives one track per target.",
        )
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
