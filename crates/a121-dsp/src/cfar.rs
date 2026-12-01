//! Two-dimensional order-statistic CFAR (constant false alarm rate) detection.
//!
//! The noise estimate is the median power of all cells of the map. A cell is a detection
//! if its power is a fixed factor above this estimate.
//!
//! A local cell-averaging window does not work on a range-Doppler map of the A121. A person
//! fills 10 to 20 distance points and 10 or more velocity bins. The training cells of a small
//! window then lie inside the person and raise the noise estimate by 6 to 10 dB. The person
//! masks itself. The median of the full map ignores targets and clutter while they cover
//! less than half of the cells. The noise of the sensor is thermal and has the same level in
//! all cells, so one estimate for the map is sufficient.
//!
//! Rows (velocity) wrap around in the peak test, because the FFT axis is circular.

use crate::Grid;
use crate::prelude::*;

/// Parameters of [`os_cfar_2d`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarConfig {
    /// A cell is a detection if its power is this many dB above the median power of the map.
    pub threshold_db: f32,
    /// Keep only cells that are the largest in their 3×3 neighborhood.
    pub peaks_only: bool,
}

impl Default for CfarConfig {
    fn default() -> Self {
        Self {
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

/// Runs a two-dimensional order-statistic CFAR on a magnitude map.
///
/// The map holds magnitudes. The detector works on power (magnitude squared). The noise
/// estimate is the median power of all finite cells. An empty map, a map without finite
/// cells, or a map with a noise estimate of zero has no detections. NaN cells are never
/// detections. Detections are sorted by descending SNR.
///
/// Every cell, also the cell under test, is part of the median. If more than half of the
/// cells are above the threshold, the median is above the noise and the detector misses
/// targets. On the A121 range-Doppler map, static clutter stays in the 3 rows around zero
/// velocity and a person covers about 10 % of the cells, so this does not occur.
#[must_use]
pub fn os_cfar_2d(map: &Grid, config: &CfarConfig) -> Vec<Detection> {
    let Some(noise) = median_power(map).filter(|&n| n > 0.0) else {
        return Vec::new();
    };

    let scale = 10.0_f32.powf(config.threshold_db / 10.0);
    let mut detections = Vec::new();

    for row in 0..map.rows() {
        for col in 0..map.cols() {
            if let Some(detection) =
                test_cell(map, config.peaks_only, noise * scale, noise, row, col)
            {
                detections.push(detection);
            }
        }
    }

    detections.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
    detections
}

/// Tests one cell against the power `threshold`. Returns a detection if the cell passes
/// the threshold (and the peak test, if `peaks_only` is set). `noise` is the noise power
/// for the SNR.
fn test_cell(
    map: &Grid,
    peaks_only: bool,
    threshold: f32,
    noise: f32,
    row: usize,
    col: usize,
) -> Option<Detection> {
    let magnitude = map.get(row, col)?;
    let power = magnitude * magnitude;

    if power.is_nan() || power <= threshold {
        return None;
    }

    if peaks_only && !is_local_max(map, row, col, magnitude) {
        return None;
    }

    Some(Detection {
        row,
        col,
        magnitude,
        snr_db: 10.0 * (power / noise).log10(),
    })
}

/// Returns the median power (magnitude squared) of the finite cells, or `None` if the map
/// has no finite cell.
///
/// Cells with NaN or infinite power do not count. For an even cell count, this is the
/// upper of the two middle values.
fn median_power(map: &Grid) -> Option<f32> {
    let mut powers: Vec<f32> = map
        .data()
        .iter()
        .map(|m| m * m)
        .filter(|p| p.is_finite())
        .collect();
    let middle = powers.len() / 2;

    if powers.is_empty() {
        return None;
    }

    let (_, median, _) = powers.select_nth_unstable_by(middle, f32::total_cmp);

    Some(*median)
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

    /// Returns a 16 × 40 map of constant noise with magnitude 1.
    fn noise_map() -> Grid {
        let mut map = Grid::zeros(16, 40);
        for v in map.data_mut() {
            *v = 1.0;
        }
        map
    }

    /// Returns a map of constant noise with one strong cell.
    fn map_with_target(row: usize, col: usize) -> Grid {
        let mut map = noise_map();
        map.set(row, col, 20.0);
        map
    }

    #[test]
    fn finds_single_target() {
        let detections = os_cfar_2d(&map_with_target(3, 20), &CfarConfig::default());
        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (3, 20));
        assert!((detections[0].snr_db - 26.02).abs() < 0.01);
    }

    #[test]
    fn wraps_velocity_axis() {
        let mut map = map_with_target(0, 0);
        map.set(15, 0, 19.0);
        let detections = os_cfar_2d(&map, &CfarConfig::default());
        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (0, 0));
    }

    #[test]
    fn flat_map_has_no_detections() {
        let mut map = Grid::zeros(8, 8);
        for v in map.data_mut() {
            *v = 5.0;
        }
        assert_eq!(os_cfar_2d(&map, &CfarConfig::default()), Vec::new());
    }

    #[test]
    fn empty_and_zero_maps_have_no_detections() {
        assert_eq!(
            os_cfar_2d(&Grid::zeros(0, 0), &CfarConfig::default()),
            Vec::new()
        );
        assert_eq!(
            os_cfar_2d(&Grid::zeros(4, 4), &CfarConfig::default()),
            Vec::new()
        );
    }

    /// A person on the range-Doppler map: 11 velocity rows × 21 distance columns, 18 to
    /// 22 dB above the noise, with the peak in the middle. A local window of 7 × 17 cells
    /// lies inside the target, so cell averaging finds nothing here.
    #[test]
    #[expect(
        clippy::cast_precision_loss,
        reason = "cell offsets are below 20, exact in f32"
    )]
    fn finds_extended_target() {
        let mut map = noise_map();
        for row in 3..14_usize {
            for col in 10..31_usize {
                let offset = row.abs_diff(8) + col.abs_diff(20);
                map.set(row, col, 12.6 - 0.1 * offset as f32);
            }
        }

        let detections = os_cfar_2d(&map, &CfarConfig::default());

        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (8, 20));
        assert!((detections[0].snr_db - 22.0).abs() < 0.1);
    }

    #[test]
    fn median_ignores_non_finite_cells() {
        let mut map = noise_map();
        for col in 0..40 {
            map.set(8, col, f32::NAN);
            map.set(9, col, f32::INFINITY);
        }
        assert_eq!(median_power(&map), Some(1.0));

        for v in map.data_mut() {
            *v = f32::NAN;
        }
        assert_eq!(median_power(&map), None);
        assert_eq!(os_cfar_2d(&map, &CfarConfig::default()), Vec::new());
    }

    /// Strong static clutter close to the sensor: the zero-velocity row and its two
    /// neighbors, 40 dB above the noise in every column. A moving target 20 dB above the
    /// noise is still found, and the clutter rows do not raise the noise estimate.
    #[test]
    fn finds_target_next_to_static_clutter() {
        let mut map = noise_map();
        for col in 0..40 {
            map.set(7, col, 50.0);
            map.set(8, col, 100.0);
            map.set(9, col, 50.0);
        }
        map.set(3, 20, 10.0);

        let detections: Vec<_> = os_cfar_2d(&map, &CfarConfig::default())
            .into_iter()
            .filter(|d| d.row != 8)
            .collect();

        assert_eq!(median_power(&map), Some(1.0));
        assert_eq!(detections.len(), 1);
        assert_eq!((detections[0].row, detections[0].col), (3, 20));
    }

    #[test]
    fn median_ignores_strong_minority() {
        let mut map = noise_map();
        for col in 0..40 {
            map.set(8, col, 1000.0);
        }
        assert_eq!(median_power(&map), Some(1.0));
    }

    #[test]
    fn wrap_row_steps_both_ways() {
        assert_eq!(wrap_row(0, 0, 1, 8), 7);
        assert_eq!(wrap_row(7, 2, 1, 8), 0);
        assert_eq!(wrap_row(3, 1, 1, 8), 3);
    }
}
