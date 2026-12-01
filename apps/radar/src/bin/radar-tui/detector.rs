//! Panels of the detector modes: distance detector and speed detector.
//!
//! ```text
//! ┌ envelope, threshold, distance markers ─┐┌ distances ─────┐
//! └────────────────────────────────────────┘└────────────────┘
//! ┌ speed per depth ───────────────────────┐┌ speed ─────────┐
//! └────────────────────────────────────────┘└────────────────┘
//! ```

use a121_dsp::distance::DetectorResult;
use radar::detector::{SpeedOutput, distance_profile};
use radar::{DetectorOutput, DetectorView};
use ratatui::Frame;
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Modifier, Style, Stylize};
use ratatui::symbols::Marker;
use ratatui::text::Line;
use ratatui::widgets::{Axis, Block, Chart, Dataset, GraphType, Paragraph, Row, Table};

/// Number of distances in the table.
const MAX_TABLE_DISTANCES: usize = 10;

/// Draws the detector view into `area`.
pub fn draw(frame: &mut Frame, area: Rect, view: &DetectorView) {
    let [plot, side] =
        Layout::horizontal([Constraint::Percentage(65), Constraint::Fill(1)]).areas(area);

    match &view.output {
        DetectorOutput::Distance(result) => {
            draw_distance_chart(frame, plot, result);
            frame.render_widget(distance_table(result), side);
        }
        DetectorOutput::Speed(output) => {
            draw_speed_chart(frame, plot, output);
            frame.render_widget(speed_panel(output), side);
        }
    }
}

/// Draws the envelope and the threshold with a vertical marker per distance.
fn draw_distance_chart(frame: &mut Frame, area: Rect, result: &DetectorResult) {
    let profile = distance_profile(result);
    let envelope: Vec<(f64, f64)> = profile.iter().map(|p| (p[0], p[1])).collect();
    let threshold: Vec<(f64, f64)> = profile.iter().map(|p| (p[0], p[2])).collect();
    let max = profile
        .iter()
        .flat_map(|p| [p[1], p[2]])
        .filter(|v| v.is_finite())
        .fold(1.0_f64, f64::max);
    let start = profile.first().map_or(0.0, |p| p[0]);
    let end = profile.last().map_or(1.0, |p| p[0]).max(start + 1e-3);
    let markers: Vec<[(f64, f64); 2]> = result
        .distances
        .iter()
        .map(|&d| [(d, 0.0), (d, max)])
        .collect();

    let mut datasets = vec![
        line(&envelope, Color::Cyan).name("envelope"),
        line(&threshold, Color::Yellow).name("threshold"),
    ];
    datasets.extend(markers.iter().map(|m| line(m, Color::Red)));

    let chart = Chart::new(datasets)
        .block(Block::bordered().title(" distance detector · envelope, threshold, distances "))
        .x_axis(
            Axis::default()
                .bounds([start, end])
                .labels([format!("{start:.2} m"), format!("{end:.2} m")]),
        )
        .y_axis(
            Axis::default()
                .bounds([0.0, max * 1.1])
                .labels(["0".to_owned(), format!("{max:.0}")]),
        );

    frame.render_widget(chart, area);
}

/// Returns the table of distances and strengths, in the detector order.
fn distance_table(result: &DetectorResult) -> Table<'static> {
    let rows = result
        .distances
        .iter()
        .zip(&result.strengths)
        .take(MAX_TABLE_DISTANCES)
        .enumerate()
        .map(|(i, (d, s))| {
            Row::new([
                format!("{}", i + 1),
                format!("{d:6.3} m"),
                format!("{s:6.1} dB"),
            ])
        });
    let near_edge = if result.near_edge_status {
        " · object before the range"
    } else {
        ""
    };

    Table::new(
        rows,
        [
            Constraint::Length(3),
            Constraint::Length(9),
            Constraint::Length(9),
        ],
    )
    .header(Row::new(["#", "distance", "strength"]).add_modifier(Modifier::BOLD))
    .block(Block::bordered().title(format!(
        " distances ({}){near_edge} ",
        result.distances.len()
    )))
}

/// Draws the speed per point over the distance.
fn draw_speed_chart(frame: &mut Frame, area: Rect, output: &SpeedOutput) {
    let points: Vec<(f64, f64)> = output
        .distances_m
        .iter()
        .zip(&output.result.speed_per_depth)
        .map(|(&d, &v)| (f64::from(d), v))
        .collect();
    let limit = output
        .result
        .velocities
        .last()
        .copied()
        .unwrap_or(1.0)
        .max(1e-3);
    let start = points.first().map_or(0.0, |p| p.0);
    let end = points.last().map_or(1.0, |p| p.0).max(start + 1e-3);

    let chart = Chart::new(vec![
        Dataset::default()
            .graph_type(GraphType::Scatter)
            .marker(Marker::Block)
            .style(Style::new().fg(Color::Cyan))
            .data(&points),
    ])
    .block(Block::bordered().title(" speed per depth · positive moves away "))
    .x_axis(
        Axis::default()
            .bounds([start, end])
            .labels([format!("{start:.2} m"), format!("{end:.2} m")]),
    )
    .y_axis(
        Axis::default()
            .bounds([-limit, limit])
            .labels([format!("{:+.1} m/s", -limit), format!("{limit:+.1} m/s")]),
    );

    frame.render_widget(chart, area);
}

/// Returns the panel with the current and the largest speed.
fn speed_panel(output: &SpeedOutput) -> Paragraph<'static> {
    let mut lines = vec![
        Line::from(format!(" speed {:+6.2} m/s ", output.result.max_speed)).bold(),
        Line::from(format!(
            " max   {:+6.2} m/s (since start)",
            output.max_speed_mps
        )),
        Line::from(""),
    ];
    lines.extend(
        output
            .distances_m
            .iter()
            .zip(&output.result.speed_per_depth)
            .map(|(d, v)| Line::from(format!(" {d:5.2} m  {v:+6.2} m/s"))),
    );

    Paragraph::new(lines).block(Block::bordered().title(" speed "))
}

/// Returns a line dataset over `points`.
fn line(points: &[(f64, f64)], color: Color) -> Dataset<'_> {
    Dataset::default()
        .graph_type(GraphType::Line)
        .marker(Marker::Braille)
        .style(Style::new().fg(color))
        .data(points)
}
