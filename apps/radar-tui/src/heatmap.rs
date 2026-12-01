//! Heatmap widget with two cells per character (upper half-block).

use radar_core::colormap::{DbScale, viridis};
use ratatui::buffer::Buffer;
use ratatui::layout::Rect;
use ratatui::style::{Color, Style};
use ratatui::widgets::Widget;

use radar_core::Grid;

/// Character that shows the upper cell in the foreground and the lower in the background.
const UPPER_HALF: &str = "▀";

/// Draws a grid as colored cells, scaled to the area by nearest neighbor.
pub struct Heatmap<'a> {
    /// The values (magnitudes).
    grid: &'a Grid,
    /// Maps magnitudes to colors.
    scale: DbScale,
    /// Shows grid row 0 at the bottom instead of the top.
    flip_rows: bool,
    /// Cells to mark, as `(row, col)` grid coordinates.
    markers: &'a [(usize, usize)],
}

impl<'a> Heatmap<'a> {
    /// Creates a heatmap with `dynamic_range_db` of color range below the largest value.
    pub fn new(grid: &'a Grid, dynamic_range_db: f32) -> Self {
        Self {
            grid,
            scale: DbScale::new(grid.max().unwrap_or(1.0), dynamic_range_db),
            flip_rows: false,
            markers: &[],
        }
    }

    /// Shows grid row 0 at the bottom.
    pub fn flip_rows(mut self) -> Self {
        self.flip_rows = true;
        self
    }

    /// Marks cells with a white diamond.
    pub fn markers(mut self, markers: &'a [(usize, usize)]) -> Self {
        self.markers = markers;
        self
    }

    /// Returns the grid row for pixel row `y` of `height` pixel rows.
    fn source_row(&self, y: usize, height: usize) -> usize {
        let rows = self.grid.rows();
        let row = (y * rows / height.max(1)).min(rows.saturating_sub(1));
        if self.flip_rows { rows - 1 - row } else { row }
    }

    /// Returns the grid column for character column `x` of `width` columns.
    fn source_col(&self, x: usize, width: usize) -> usize {
        (x * self.grid.cols() / width.max(1)).min(self.grid.cols().saturating_sub(1))
    }

    /// Returns the color of the grid cell under pixel `(x, y)`.
    fn color(&self, x: usize, y: usize, width: usize, height: usize) -> Color {
        let value = self
            .grid
            .get(self.source_row(y, height), self.source_col(x, width))
            .unwrap_or(0.0);
        let [red, green, blue] = viridis(self.scale.normalize(value));

        Color::Rgb(red, green, blue)
    }

    /// Returns `true` if a marker falls on the character at `(x, y_char)`.
    fn is_marked(&self, x: usize, y_char: usize, width: usize, height: usize) -> bool {
        let rows = [
            self.source_row(2 * y_char, height),
            self.source_row(2 * y_char + 1, height),
        ];
        let col = self.source_col(x, width);

        self.markers
            .iter()
            .any(|&(r, c)| c == col && rows.contains(&r))
    }
}

impl Widget for Heatmap<'_> {
    fn render(self, area: Rect, buf: &mut Buffer) {
        if self.grid.rows() == 0 || self.grid.cols() == 0 {
            return;
        }

        let width = usize::from(area.width);
        let height = usize::from(area.height) * 2;

        for (y_char, screen_y) in (area.top()..area.bottom()).enumerate() {
            for (x, screen_x) in (area.left()..area.right()).enumerate() {
                let upper = self.color(x, 2 * y_char, width, height);
                let lower = self.color(x, 2 * y_char + 1, width, height);
                let cell = &mut buf[(screen_x, screen_y)];

                if self.is_marked(x, y_char, width, height) {
                    cell.set_symbol("◆")
                        .set_style(Style::new().fg(Color::White).bg(lower));
                } else {
                    cell.set_symbol(UPPER_HALF)
                        .set_style(Style::new().fg(upper).bg(lower));
                }
            }
        }
    }
}
