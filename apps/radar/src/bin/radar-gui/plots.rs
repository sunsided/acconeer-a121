//! The radar plots on physical axes: range profile, waterfall, range-Doppler map, and the
//! bilateration plane of a two-sensor session.

use a121_dsp::bilateration::Side;
use eframe::egui::{Color32, Ui, Vec2};
use egui_plot::{Line, MarkerShape, Plot, PlotImage, PlotPoint, PlotPoints, Points, Text, VLine};
use radar::View;
use radar::pipeline::Bilateration;

use crate::texture::HeatmapTexture;

/// Color of CFAR target markers.
const TARGET_COLOR: Color32 = Color32::from_rgb(255, 80, 80);

/// Color of confirmed tracks.
const TRACK_COLOR: Color32 = Color32::from_rgb(255, 200, 40);

/// Color of the presence distance marker.
const PRESENCE_COLOR: Color32 = Color32::from_rgb(80, 220, 120);

/// Color of the objects that only the left sensor (sensor 1) sees.
const LEFT_COLOR: Color32 = Color32::from_rgb(90, 140, 255);

/// Color of the objects that only the right sensor (sensor 2) sees.
const RIGHT_COLOR: Color32 = Color32::from_rgb(220, 100, 220);

/// Textures of the heatmap plots, kept between frames.
pub struct PlotTextures {
    /// Waterfall texture.
    waterfall: HeatmapTexture,
    /// Range-Doppler texture.
    range_doppler: HeatmapTexture,
}

impl PlotTextures {
    /// Creates empty texture slots.
    pub fn new() -> Self {
        Self {
            waterfall: HeatmapTexture::new("waterfall"),
            range_doppler: HeatmapTexture::new("range-doppler"),
        }
    }
}

/// Distance span of a view: first and last point, and the step between points.
struct DistanceSpan {
    /// First distance, in meters.
    start: f64,
    /// Last distance, in meters.
    end: f64,
    /// Distance between two points, in meters. Never zero.
    step: f64,
}

impl DistanceSpan {
    /// Computes the span of a view.
    fn of(view: &View) -> Self {
        let start = f64::from(view.distances_m.first().copied().unwrap_or(0.0));
        let end = f64::from(view.distances_m.last().copied().unwrap_or(1.0));
        let step = view
            .distances_m
            .get(1)
            .map_or(0.01, |&d| (f64::from(d) - start).abs())
            .max(1e-4);

        Self { start, end, step }
    }

    /// Center of the span, for image placement.
    fn center(&self) -> f64 {
        f64::midpoint(self.start, self.end)
    }

    /// Width of the image: one step per point, so each pixel is centered on its point.
    fn width(&self) -> f64 {
        self.end - self.start + self.step
    }
}

/// Draws the range profile with target and presence markers.
pub fn range_profile(ui: &mut Ui, view: &View, height: f32) {
    let points: PlotPoints<'_> = view
        .distances_m
        .iter()
        .zip(&view.amplitudes)
        .map(|(&d, &a)| [f64::from(d), f64::from(a)])
        .collect();

    Plot::new("range-profile")
        .height(height)
        .x_axis_label("distance [m]")
        .y_axis_label("amplitude")
        .include_y(0.0)
        .allow_scroll(false)
        .show(ui, |plot| {
            plot.line(Line::new("amplitude", points).color(Color32::LIGHT_BLUE));
            for target in &view.targets {
                plot.vline(VLine::new("targets", f64::from(target.distance_m)).color(TARGET_COLOR));
            }

            if let Some(presence) = view.presence.as_ref().filter(|p| p.presence_detected) {
                plot.vline(
                    VLine::new("presence", f64::from(presence.presence_distance_m))
                        .color(PRESENCE_COLOR)
                        .width(2.0),
                );
            }
        });
}

/// Draws the waterfall: distance on x, seconds into the past on y (now at the top).
pub fn waterfall(
    ui: &mut Ui,
    view: &View,
    textures: &mut PlotTextures,
    dynamic_range_db: f32,
    height: f32,
) {
    let span = DistanceSpan::of(view);
    let rate = f64::from(view.frame_rate_hz).max(1e-3);
    #[expect(
        clippy::cast_precision_loss,
        reason = "at most a few hundred rows, exact in f64"
    )]
    let duration = view.waterfall.rows() as f64 / rate;
    let texture = textures
        .waterfall
        .update(ui.ctx(), &view.waterfall, dynamic_range_db, false);
    let image = PlotImage::new(
        "waterfall",
        texture.id(),
        PlotPoint::new(span.center(), -duration / 2.0),
        size(span.width(), duration),
    );

    Plot::new("waterfall")
        .height(height)
        .x_axis_label("distance [m]")
        .y_axis_label("time [s]")
        .allow_scroll(false)
        .show(ui, |plot| {
            plot.image(image);
            for track in view.tracks.iter().filter(|t| t.confirmed) {
                plot.line(track_trail(track).color(TRACK_COLOR).width(2.0));
            }
        });
}

/// Returns the distance history of a track as a line, with time relative to its newest point.
fn track_trail(track: &radar::tracking::Track) -> Line<'static> {
    let now = track.history.last().map_or(0.0, |&(t, _)| t);
    let points: PlotPoints<'_> = track
        .history
        .iter()
        .map(|&(t, d)| [f64::from(d), f64::from(t - now)])
        .collect();

    Line::new(format!("track #{}", track.id), points)
}

/// Draws the objects of a two-sensor session in the plane: points that both sensors see,
/// and an arc for each object that one sensor sees. The sensors sit at `y` = 0.
pub fn bilateration(ui: &mut Ui, view: &View, bilateration: &Bilateration, height: f32) {
    let range = DistanceSpan::of(view).end;
    let result = &bilateration.result;
    let points: PlotPoints<'_> = result
        .points
        .iter()
        .map(|p| [p.x_coord, p.y_coord])
        .filter(|[x, y]| x.is_finite() && y.is_finite())
        .collect();
    let sensors: PlotPoints<'_> = [Side::Left, Side::Right]
        .map(|side| [bilateration.sensor_x(side), 0.0])
        .into_iter()
        .collect();

    Plot::new("bilateration")
        .height(height)
        .data_aspect(1.0)
        .include_x(-range)
        .include_x(range)
        .include_y(0.0)
        .include_y(range)
        .x_axis_label("x [m] (sensor 1 → sensor 2)")
        .y_axis_label("y [m]")
        .allow_scroll(false)
        .show(ui, |plot| {
            for object in &result.objects_without_counterpart {
                let (name, color) = match object.sensor_position {
                    Side::Left => ("sensor 1 only", LEFT_COLOR),
                    Side::Right => ("sensor 2 only", RIGHT_COLOR),
                };
                let arc: PlotPoints<'_> = bilateration.arc(object).into_iter().collect();
                plot.line(Line::new(name, arc).color(color));
            }
            plot.points(
                Points::new("sensors", sensors)
                    .shape(MarkerShape::Square)
                    .radius(4.0)
                    .color(Color32::GRAY),
            );
            plot.points(
                Points::new("objects", points)
                    .shape(MarkerShape::Circle)
                    .filled(true)
                    .radius(6.0)
                    .color(TARGET_COLOR),
            );
        });
}

/// Draws the range-Doppler map with CFAR targets. Positive velocity (away) is up.
pub fn range_doppler(
    ui: &mut Ui,
    view: &View,
    textures: &mut PlotTextures,
    dynamic_range_db: f32,
    height: f32,
) {
    let span = DistanceSpan::of(view);
    let velocities = &view.velocities.velocities_mps;
    let v_min = f64::from(velocities.first().copied().unwrap_or(0.0));
    let v_max = f64::from(velocities.last().copied().unwrap_or(0.0));
    let v_step = f64::from(view.velocities.resolution_mps).max(1e-4);
    let texture =
        textures
            .range_doppler
            .update(ui.ctx(), &view.range_doppler, dynamic_range_db, true);
    let image = PlotImage::new(
        "range-doppler",
        texture.id(),
        PlotPoint::new(span.center(), f64::midpoint(v_min, v_max)),
        size(span.width(), v_max - v_min + v_step),
    );
    let targets: PlotPoints<'_> = view
        .targets
        .iter()
        .map(|t| [f64::from(t.distance_m), f64::from(t.velocity_mps)])
        .collect();

    Plot::new("range-doppler")
        .height(height)
        .x_axis_label("distance [m]")
        .y_axis_label("velocity [m/s]")
        .allow_scroll(false)
        .show(ui, |plot| {
            plot.image(image);
            plot.points(
                Points::new("targets", targets)
                    .shape(MarkerShape::Circle)
                    .filled(false)
                    .radius(7.0)
                    .color(TARGET_COLOR),
            );
            for track in view.tracks.iter().filter(|t| t.confirmed) {
                let position = PlotPoint::new(track.distance_m, track.velocity_mps);
                plot.points(
                    Points::new("tracks", vec![[position.x, position.y]])
                        .shape(MarkerShape::Diamond)
                        .radius(5.0)
                        .color(TRACK_COLOR),
                );
                plot.text(
                    Text::new("tracks", position, format!("  #{}", track.id)).color(TRACK_COLOR),
                );
            }
        });
}

/// Converts a plot-space size to the `Vec2` that `PlotImage` takes.
#[expect(
    clippy::cast_possible_truncation,
    reason = "plot sizes are small; f32 precision is enough for drawing"
)]
fn size(width: f64, height: f64) -> Vec2 {
    Vec2::new(width as f32, height as f32)
}
