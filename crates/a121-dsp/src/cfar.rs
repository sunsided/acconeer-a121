//! Two-dimensional cell-averaging CFAR (constant false alarm rate) detection.
//!
//! For each cell under test, the noise level is the mean power of the training cells
//! around it. A guard band keeps the target's own spread out of the noise estimate:
//!
//! ```text
//!  T T T T T T T
//!  T G G G G G T      T: training cell (noise estimate)
//!  T G G X G G T      G: guard cell (ignored)
//!  T G G G G G T      X: cell under test
//!  T T T T T T T
//! ```
//!
//! Rows (velocity) wrap around, because the FFT axis is circular. Columns (distance)
//! stop at the edge, so edge cells have fewer training cells.

use crate::Grid;

/// Parameters of [`ca_cfar_2d`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarConfig {
    /// Guard cells on each side along the velocity axis (rows).
    pub guard_rows: usize,
    /// Guard cells on each side along the distance axis (columns).
    pub guard_cols: usize,
    /// Training cells on each side along the velocity axis, outside the guard cells.
    pub train_rows: usize,
    /// Training cells on each side along the distance axis, outside the guard cells.
    pub train_cols: usize,
    /// A cell is a detection if its power is this many dB above the noise estimate.
    pub threshold_db: f32,
    /// Keep only cells that are the largest in their 3×3 neighborhood.
    pub peaks_only: bool,
}

impl Default for CfarConfig {
    fn default() -> Self {
        Self {
            guard_rows: 1,
            guard_cols: 2,
            train_rows: 2,
            train_cols: 6,
            threshold_db: 12.0,
            peaks_only: true,
        }
    }
}

/// One CFAR detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    /// Row (velocity bin) of the cell.
    pub row: usize,
    /// Column (distance point) of the cell.
    pub col: usize,
    /// Magnitude of the cell.
    pub magnitude: f32,
    /// Power of the cell above the noise estimate, in dB.
    pub snr_db: f32,
}

/// Runs a two-dimensional CA-CFAR on a magnitude map.
///
/// The map holds magnitudes. The detector works on power (magnitude squared).
/// Cells without training cells, and cells with a noise estimate of zero, are never
/// detections. Detections are sorted by descending SNR.
#[must_use]
pub fn ca_cfar_2d(map: &Grid, config: &CfarConfig) -> Vec<Detection> {
    let scale = 10.0_f32.powf(config.threshold_db / 10.0);
    let mut detections = Vec::new();

    for row in 0..map.rows() {
        for col in 0..map.cols() {
            if let Some(detection) = test_cell(map, config, scale, row, col) {
                detections.push(detection);
            }
        }
    }

    detections.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
    detections
}

/// Tests one cell. Returns a detection if the cell passes the threshold (and the peak test).
fn test_cell(
    map: &Grid,
    config: &CfarConfig,
    scale: f32,
    row: usize,
    col: usize,
) -> Option<Detection> {
    let magnitude = map.get(row, col)?;
    let power = magnitude * magnitude;
    let noise = noise_estimate(map, config, row, col)?;

    if noise <= 0.0 || power <= noise * scale {
        return None;
    }

    if config.peaks_only && !is_local_max(map, row, col, magnitude) {
        return None;
    }

    Some(Detection {
        row,
        col,
        magnitude,
        snr_db: 10.0 * (power / noise).log10(),
    })
}

/// Returns the mean power of the training cells around a cell, or `None` if it has none.
fn noise_estimate(map: &Grid, config: &CfarConfig, row: usize, col: usize) -> Option<f32> {
    let reach_rows = config.guard_rows + config.train_rows;
    let reach_cols = config.guard_cols + config.train_cols;
    let mut sum = 0.0_f32;
    let mut count = 0_u32;

    for dr in 0..=2 * reach_rows {
        let in_guard_rows = dr.abs_diff(reach_rows) <= config.guard_rows;
        let r = wrap_row(row, dr, reach_rows, map.rows());

        for c in col.saturating_sub(reach_cols)..=col.saturating_add(reach_cols) {
            if in_guard_rows && c.abs_diff(col) <= config.guard_cols {
                continue;
            }

            if let Some(m) = map.get(r, c) {
                sum += m * m;
                count += 1;
            }
        }
    }

    #[expect(
        clippy::cast_precision_loss,
        reason = "training cell count is far below 2^24, so f32 is exact"
    )]
    (count > 0).then(|| sum / count as f32)
}

/// Returns the row `offset - reach` steps away from `row`, wrapped into `0..rows`.
fn wrap_row(row: usize, offset: usize, reach: usize, rows: usize) -> usize {
    (row + offset % rows + rows - reach % rows) % rows
}

/// Returns `true` if no cell in the 3×3 neighborhood is larger. Rows wrap around.
fn is_local_max(map: &Grid, row: usize, col: usize, magnitude: f32) -> bool {
    for dr in 0..3 {
        let r = wrap_row(row, dr, 1, map.rows());

        for c in col.saturating_sub(1)..=col.saturating_add(1) {
            if (r, c) != (row, col) && map.get(r, c).is_some_and(|m| m > magnitude) {
                return false;
            }
        }
    }

    true
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a map of constant noise with one strong cell.
    fn map_with_target(row: usize, col: usize) -> Grid {
        let mut map = Grid::zeros(16, 40);
        for v in map.data_mut() {
            *v = 1.0;
        }
        map.set(row, col, 20.0);
        map
    }

    #[test]
    fn finds_single_target() {
        let detections = ca_cfar_2d(&map_with_target(3, 20), &CfarConfig::default());
        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (3, 20));
        assert!(detections[0].snr_db > 20.0);
    }

    #[test]
    fn wraps_velocity_axis() {
        let detections = ca_cfar_2d(&map_with_target(0, 0), &CfarConfig::default());
        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (0, 0));
    }

    #[test]
    fn flat_map_has_no_detections() {
        let mut map = Grid::zeros(8, 8);
        for v in map.data_mut() {
            *v = 5.0;
        }
        assert_eq!(ca_cfar_2d(&map, &CfarConfig::default()), Vec::new());
    }

    #[test]
    fn wrap_row_steps_both_ways() {
        assert_eq!(wrap_row(0, 0, 1, 8), 7);
        assert_eq!(wrap_row(7, 2, 1, 8), 0);
        assert_eq!(wrap_row(3, 1, 1, 8), 3);
    }
}
