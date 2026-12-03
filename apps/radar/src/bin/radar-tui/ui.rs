//! Screen layout and panels.
//!
//! ```text
//! ┌ status ───────────────────────────────────────┐
//! │ range profile            │ waterfall          │
//! ├──────────────────────────┼────────────────────┤
//! │ range-Doppler + targets  │ targets, presence  │
//! └───────────────────────────────────────────────┘
//! ```
//!
//! A two-sensor session shows the bilateration plane instead of the waterfall.

use a121::ResultInfo;
use a121_dsp::bilateration::Side;
use radar::View;
use radar::pipeline::Bilateration;
use ratatui::Frame;
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Modifier, Style, Stylize};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::{Axis, Block, Chart, Dataset, GraphType, Paragraph, Row, Table};

use crate::app::App;
use crate::heatmap::Heatmap;

/// Color range of the heatmaps below their largest value, in dB.
const DYNAMIC_RANGE_DB: f32 = 40.0;

/// Number of targets in the table.
const MAX_TABLE_TARGETS: usize = 8;

/// Draws the whole screen.
pub fn draw(frame: &mut Frame, app: &App) {
    let [status, top, bottom] = Layout::vertical([
        Constraint::Length(1),
        Constraint::Percentage(40),
        Constraint::Fill(1),
    ])
    .areas(frame.area());
    let [profile, waterfall] =
        Layout::horizontal([Constraint::Percentage(60), Constraint::Fill(1)]).areas(top);
    let [range_doppler, side] =
        Layout::horizontal([Constraint::Percentage(60), Constraint::Fill(1)]).areas(bottom);

    draw_status(frame, status, app);

    if let Some(view) = &app.detector {
        crate::detector::draw(frame, top.union(bottom), view);
        return;
    }

    let Some(view) = &app.view else {
        frame.render_widget(
            Paragraph::new("waiting for frames …").block(Block::bordered()),
            top.union(bottom),
        );
        return;
    };

    draw_profile(frame, profile, view);
    match &view.bilateration {
        Some(bilateration) => draw_bilateration(frame, waterfall, view, bilateration),
        None => draw_waterfall(frame, waterfall, view),
    }
    draw_range_doppler(frame, range_doppler, view, app);
    draw_side(frame, side, view);
}

/// Draws the status line: source, rate, sensor state, recording and messages.
fn draw_status(frame: &mut Frame, area: Rect, app: &App) {
    let mut spans = vec![Span::from(format!(" {} ", app.preset.name())).reversed()];

    if let Some((rate_hz, info, index)) = frame_status(app) {
        spans.push(Span::from(format!(
            " {rate_hz:5.1} Hz · {:3} °C · frame {index} ",
            info.temperature
        )));
        if info.data_saturated {
            spans.push(Span::from(" SATURATED ").on_red());
        }
        if info.calibration_needed {
            spans.push(Span::from(" RECALIBRATE ").on_yellow());
        }
    }

    if app.paused {
        spans.push(Span::from(" PAUSED ").on_blue());
    }

    if let Some(path) = &app.recording {
        spans.push(
            Span::from(format!(" ● REC {} ", path.display()))
                .red()
                .bold(),
        );
    }

    match &app.error {
        Some(error) => spans.push(Span::from(format!(" {error}")).red()),
        None => spans.push(Span::from(format!(" {}", app.status)).dark_gray()),
    }

    frame.render_widget(Line::from(spans), area);
}

/// Returns frame rate, status and index of the latest view of either kind.
fn frame_status(app: &App) -> Option<(f32, ResultInfo, u64)> {
    if let Some(view) = &app.detector {
        return Some((view.frame_rate_hz, view.info, view.frame_index));
    }

    app.view
        .as_ref()
        .map(|view| (view.frame_rate_hz, view.info, view.frame_index))
}

/// Draws the range profile as a line chart.
fn draw_profile(frame: &mut Frame, area: Rect, view: &View) {
    let points: Vec<(f64, f64)> = view
        .distances_m
        .iter()
        .zip(&view.amplitudes)
        .map(|(&d, &a)| (f64::from(d), f64::from(a)))
        .collect();
    let (start, end) = distance_bounds(view);
    let max = view.amplitudes.iter().copied().fold(1.0_f32, f32::max);

    let chart = Chart::new(vec![
        Dataset::default()
            .graph_type(GraphType::Line)
            .marker(Marker::Braille)
            .style(Style::new().fg(Color::Cyan))
            .data(&points),
    ])
    .block(Block::bordered().title(" range profile "))
    .x_axis(
        Axis::default()
            .bounds([start, end])
            .labels([format!("{start:.2} m"), format!("{end:.2} m")]),
    )
    .y_axis(
        Axis::default()
            .bounds([0.0, f64::from(max) * 1.1])
            .labels(["0".to_owned(), format!("{max:.0}")]),
    );

    frame.render_widget(chart, area);
}

/// Draws the waterfall: range profiles over time, newest on top.
fn draw_waterfall(frame: &mut Frame, area: Rect, view: &View) {
    let block = Block::bordered().title(" waterfall · newest on top ");
    let inner = block.inner(area);

    frame.render_widget(block, area);
    frame.render_widget(Heatmap::new(&view.waterfall, DYNAMIC_RANGE_DB), inner);
}

/// Draws the objects of a two-sensor session in the plane: points that both sensors see,
/// and an arc for each object that one sensor sees. The sensors sit at `y` = 0.
fn draw_bilateration(frame: &mut Frame, area: Rect, view: &View, bilateration: &Bilateration) {
    let (_, range) = distance_bounds(view);
    let result = &bilateration.result;
    let sensors = [Side::Left, Side::Right].map(|side| (bilateration.sensor_x(side), 0.0));
    let points: Vec<(f64, f64)> = result
        .points
        .iter()
        .map(|p| (p.x_coord, p.y_coord))
        .filter(|(x, y)| x.is_finite() && y.is_finite())
        .collect();
    let arcs: Vec<(Side, Vec<(f64, f64)>)> = result
        .objects_without_counterpart
        .iter()
        .map(|object| {
            let arc = bilateration.arc(object).into_iter().map(|[x, y]| (x, y));
            (object.sensor_position, arc.collect())
        })
        .collect();

    let mut datasets: Vec<Dataset<'_>> = arcs
        .iter()
        .map(|(side, arc)| {
            let color = match side {
                Side::Left => Color::Blue,
                Side::Right => Color::Magenta,
            };
            dataset(arc, GraphType::Line, Marker::Braille, color)
        })
        .collect();
    datasets.push(dataset(
        &sensors,
        GraphType::Scatter,
        Marker::Block,
        Color::White,
    ));
    datasets.push(dataset(
        &points,
        GraphType::Scatter,
        Marker::Block,
        Color::Red,
    ));

    let title = format!(
        " bilateration · spacing {:.2} m · {} points · one sensor: {} ",
        bilateration.sensor_spacing_m,
        points.len(),
        arcs.len()
    );
    let chart = Chart::new(datasets)
        .block(Block::bordered().title(title))
        .x_axis(Axis::default().bounds([-range, range]).labels([
            format!("{:.1} m", -range),
            "x".to_owned(),
            format!("{range:.1} m"),
        ]))
        .y_axis(
            Axis::default()
                .bounds([0.0, range])
                .labels(["0".to_owned(), format!("y {range:.1} m")]),
        );

    frame.render_widget(chart, area);
}

/// Returns a chart dataset of `data` in one color.
fn dataset(data: &[(f64, f64)], kind: GraphType, marker: Marker, color: Color) -> Dataset<'_> {
    Dataset::default()
        .graph_type(kind)
        .marker(marker)
        .style(Style::new().fg(color))
        .data(data)
}

/// Draws the range-Doppler map with CFAR targets. Away from the sensor is up.
fn draw_range_doppler(frame: &mut Frame, area: Rect, view: &View, app: &App) {
    let velocities = &view.velocities.velocities_mps;
    let v_min = velocities.first().copied().unwrap_or(0.0);
    let v_max = velocities.last().copied().unwrap_or(0.0);
    let (start, end) = distance_bounds(view);
    let markers: Vec<(usize, usize)> = view.targets.iter().map(|t| (t.row, t.col)).collect();

    let title = format!(
        " range-Doppler · {v_min:+.2}…{v_max:+.2} m/s × {start:.2}…{end:.2} m · CFAR {:.0} dB · integration {} ",
        app.pipeline.cfar.threshold_db,
        if app.pipeline.integration_frames > 0.0 {
            "on"
        } else {
            "off"
        },
    );
    let block = Block::bordered().title(title);
    let inner = block.inner(area);

    frame.render_widget(block, area);
    frame.render_widget(
        Heatmap::new(&view.range_doppler, DYNAMIC_RANGE_DB)
            .flip_rows()
            .markers(&markers),
        inner,
    );
}

/// Draws the target table and the presence panel.
fn draw_side(frame: &mut Frame, area: Rect, view: &View) {
    let [targets, presence] =
        Layout::vertical([Constraint::Fill(1), Constraint::Length(6)]).areas(area);

    let confirmed: Vec<_> = view.tracks.iter().filter(|t| t.confirmed).collect();
    let rows = confirmed.iter().take(MAX_TABLE_TARGETS).map(|t| {
        Row::new([
            format!("#{}", t.id),
            format!("{:5.2} m", t.distance_m),
            format!("{:+5.2} m/s", t.velocity_mps),
        ])
    });
    let table = Table::new(
        rows,
        [
            Constraint::Length(5),
            Constraint::Length(8),
            Constraint::Length(11),
        ],
    )
    .header(Row::new(["track", "distance", "velocity"]).add_modifier(Modifier::BOLD))
    .block(Block::bordered().title(format!(
        " tracks ({}) · CFAR targets {} ",
        confirmed.len(),
        view.targets.len()
    )));

    frame.render_widget(table, targets);
    frame.render_widget(presence_panel(view), presence);
}

/// Returns the presence panel.
fn presence_panel(view: &View) -> Paragraph<'static> {
    let block = Block::bordered().title(" presence ");

    let Some(presence) = &view.presence else {
        return Paragraph::new("needs a frame rate and > 3 sweeps").block(block);
    };

    let state = if presence.presence_detected {
        Span::from(format!(
            " PRESENT at {:.2} m ",
            presence.presence_distance_m
        ))
        .on_green()
        .black()
    } else {
        Span::from(" no presence ").dark_gray()
    };

    Paragraph::new(vec![
        Line::from(state),
        Line::from(format!(
            "intra (fast) {:6.2}",
            presence.intra_presence_score
        )),
        Line::from(format!(
            "inter (slow) {:6.2}",
            presence.inter_presence_score
        )),
    ])
    .block(block)
}

/// Returns the first and last distance of the view, in meters.
fn distance_bounds(view: &View) -> (f64, f64) {
    let start = view.distances_m.first().copied().unwrap_or(0.0);
    let end = view.distances_m.last().copied().unwrap_or(1.0);

    (
        f64::from(start),
        f64::from(end).max(f64::from(start) + 1e-3),
    )
}
