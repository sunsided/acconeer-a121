//! Views of the detector modes: distance detector and speed detector.

use a121_dsp::distance::DetectorResult;
use eframe::egui::{self, Color32, RichText, Ui};
use egui_plot::{HLine, Line, MarkerShape, Plot, PlotPoints, Points, VLine};
use radar::detector::{SpeedOutput, distance_profile};
use radar::{DetectorOutput, DetectorView};

/// Color of the envelope.
const ENVELOPE_COLOR: Color32 = Color32::LIGHT_BLUE;

/// Color of the threshold.
const THRESHOLD_COLOR: Color32 = Color32::from_rgb(255, 200, 40);

/// Color of the distance markers and the speed points.
const MARKER_COLOR: Color32 = Color32::from_rgb(255, 80, 80);

/// Draws the detector view.
pub fn show(ui: &mut Ui, view: &DetectorView) {
    let height = (ui.available_height() * 0.6).max(160.0);

    match &view.output {
        DetectorOutput::Distance(result) => {
            distance_plot(ui, result, height);
            ui.separator();
            distance_table(ui, result);
        }
        DetectorOutput::Speed(output) => {
            speed_summary(ui, output);
            ui.separator();
            speed_plot(ui, output, height);
        }
    }
}

/// Draws the envelope and the threshold with a vertical marker per distance.
fn distance_plot(ui: &mut Ui, result: &DetectorResult, height: f32) {
    let profile = distance_profile(result);
    let envelope: PlotPoints<'_> = profile.iter().map(|p| [p[0], p[1]]).collect();
    let threshold: PlotPoints<'_> = profile.iter().map(|p| [p[0], p[2]]).collect();

    Plot::new("distance-detector")
        .height(height)
        .x_axis_label("distance [m]")
        .y_axis_label("amplitude")
        .include_y(0.0)
        .allow_scroll(false)
        .show(ui, |plot| {
            plot.line(Line::new("envelope", envelope).color(ENVELOPE_COLOR));
            plot.line(Line::new("threshold", threshold).color(THRESHOLD_COLOR));
            for &distance in &result.distances {
                plot.vline(
                    VLine::new("distances", distance)
                        .color(MARKER_COLOR)
                        .width(2.0),
                );
            }
        });
}

/// Draws the distances and strengths, in the detector order.
fn distance_table(ui: &mut Ui, result: &DetectorResult) {
    ui.heading(format!("Distances ({})", result.distances.len()));
    if result.near_edge_status {
        ui.label(RichText::new("object close to the start of the range").color(THRESHOLD_COLOR));
    }

    egui::Grid::new("distances").striped(true).show(ui, |ui| {
        ui.strong("#");
        ui.strong("distance");
        ui.strong("strength");
        ui.end_row();

        for (i, (distance, strength)) in result.distances.iter().zip(&result.strengths).enumerate()
        {
            ui.label(format!("{}", i + 1));
            ui.label(format!("{distance:.3} m"));
            ui.label(format!("{strength:.1} dB"));
            ui.end_row();
        }
    });
}

/// Draws the current and the largest speed.
fn speed_summary(ui: &mut Ui, output: &SpeedOutput) {
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("speed {:+.2} m/s", output.result.max_speed))
                .size(28.0)
                .strong(),
        );
        ui.separator();
        ui.label(
            RichText::new(format!("max since start {:+.2} m/s", output.max_speed_mps)).size(20.0),
        );
    });
    ui.weak("Positive speeds move away from the sensor. 0 means no peak above the threshold.");
}

/// Draws the speed of each point over the distance.
fn speed_plot(ui: &mut Ui, output: &SpeedOutput, height: f32) {
    let points: Vec<[f64; 2]> = output
        .distances_m
        .iter()
        .zip(&output.result.speed_per_depth)
        .map(|(&d, &v)| [f64::from(d), v])
        .collect();
    let limit = output.result.velocities.last().copied().unwrap_or(1.0);

    Plot::new("speed-detector")
        .height(height)
        .x_axis_label("distance [m]")
        .y_axis_label("speed [m/s]")
        .include_y(-limit)
        .include_y(limit)
        .allow_scroll(false)
        .show(ui, |plot| {
            plot.hline(HLine::new("zero", 0.0).color(Color32::GRAY));
            plot.line(Line::new("speed", PlotPoints::from(points.clone())).color(ENVELOPE_COLOR));
            plot.points(
                Points::new("speed", points)
                    .shape(MarkerShape::Circle)
                    .radius(4.0)
                    .color(MARKER_COLOR),
            );
        });
}
