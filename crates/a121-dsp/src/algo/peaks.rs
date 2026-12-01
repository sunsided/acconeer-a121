//! Peak search above a threshold and quadratic peak interpolation.
//!
//! Port of `find_peaks` and `interpolate_peaks` of `acconeer.exptool.a121.algo._utils`
//! (Clear BSD, Copyright Acconeer AB).

use super::count_to_f64;

use crate::prelude::*;

/// Returns the indexes of the peaks of `abs_sweep` above `threshold`.
///
/// A peak is a point that is larger than its two neighbors, where all three points are
/// above the threshold. On a plateau, the first point of the plateau is the peak. A NaN
/// threshold marks points without a valid threshold: the search starts after leading NaN
/// points and stops at the first NaN point after them.
///
/// Both slices must have the same length; extra points of the longer slice are ignored.
#[must_use]
pub fn find_peaks(abs_sweep: &[f64], threshold: &[f64]) -> Vec<usize> {
    let n = abs_sweep.len().min(threshold.len());
    let mut peaks = Vec::new();
    let mut d = 1;

    while d + 1 < n {
        if threshold[d - 1].is_nan() {
            d += 1;
            continue;
        }

        if threshold[d + 1].is_nan() {
            break;
        }

        if abs_sweep[d] <= threshold[d] {
            d += 2;
            continue;
        }

        if abs_sweep[d - 1] <= threshold[d - 1] || abs_sweep[d - 1] >= abs_sweep[d] {
            d += 1;
            continue;
        }

        let (next, peak) = scan_plateau(abs_sweep, threshold, d, n);

        peaks.extend(peak);
        d = next;
    }

    peaks
}

/// Follows the rising edge at `d` to the right until the sweep falls, rises or leaves the
/// threshold.
///
/// Returns the index where the search goes on, and the peak if the sweep falls.
fn scan_plateau(
    abs_sweep: &[f64],
    threshold: &[f64],
    d: usize,
    n: usize,
) -> (usize, Option<usize>) {
    let mut upper = d + 1;

    while upper < n - 1 && !threshold[upper].is_nan() && abs_sweep[upper] > threshold[upper] {
        if abs_sweep[upper] > abs_sweep[d] {
            break;
        }

        if abs_sweep[upper] < abs_sweep[d] {
            // The plateau d..upper holds equal values; the Python argmax picks its first point.
            return (upper, Some(d));
        }

        upper += 1;
    }

    (upper, None)
}

/// Interpolates each peak with a parabola through the peak and its two neighbors.
///
/// Returns the distance of each peak in meters and its interpolated amplitude. The
/// distance of point `i` is `(start_point + i * step_length) * step_length_m`.
///
/// Peaks without two neighbors are skipped. [`find_peaks`] never returns such peaks.
#[must_use]
pub fn interpolate_peaks(
    abs_sweep: &[f64],
    peaks: &[usize],
    start_point: i32,
    step_length: u16,
    step_length_m: f64,
) -> (Vec<f64>, Vec<f64>) {
    let mut distances = Vec::with_capacity(peaks.len());
    let mut amplitudes = Vec::with_capacity(peaks.len());

    for &peak in peaks {
        let Some(&[y0, y1, y2]) = peak
            .checked_sub(1)
            .and_then(|start| abs_sweep.get(start..start + 3))
        else {
            continue;
        };

        let (location, amplitude) = parabola_vertex(count_to_f64(peak), [y0, y1, y2]);
        let point = f64::from(start_point) + location * f64::from(step_length);
        distances.push(point * step_length_m);
        amplitudes.push(amplitude);
    }

    (distances, amplitudes)
}

/// Returns the vertex of the parabola through `(x - 1, y0)`, `(x, y1)` and `(x + 1, y2)`.
///
/// The formula is the one of the Python tool, so the rounding is the same.
fn parabola_vertex(x1: f64, [y0, y1, y2]: [f64; 3]) -> (f64, f64) {
    let (x0, x2) = (x1 - 1.0, x1 + 1.0);
    let a =
        (x0 * (y2 - y1) + x1 * (y0 - y2) + x2 * (y1 - y0)) / ((x0 - x1) * (x0 - x2) * (x1 - x2));
    let b = (y1 - y0) / (x1 - x0) - a * (x0 + x1);
    let c = y0 - a * x0 * x0 - b * x0;
    let location = -b / (2.0 * a);

    (location, a * location * location + b * location + c)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_single_peak() {
        let sweep = [0.0, 1.0, 5.0, 9.0, 5.0, 1.0, 0.0];
        assert_eq!(find_peaks(&sweep, &[2.0; 7]), vec![3]);
        assert_eq!(find_peaks(&sweep, &[10.0; 7]), Vec::<usize>::new());
    }

    #[test]
    fn plateau_peak_is_its_first_point() {
        let sweep = [0.0, 5.0, 9.0, 9.0, 9.0, 5.0, 0.0];
        assert_eq!(find_peaks(&sweep, &[1.0; 7]), vec![2]);
    }

    #[test]
    fn nan_threshold_limits_search() {
        let sweep = [9.0, 1.0, 5.0, 9.0, 5.0, 1.0, 9.0];
        let threshold = [f64::NAN, 0.5, 0.5, 0.5, 0.5, f64::NAN, f64::NAN];
        assert_eq!(find_peaks(&sweep, &threshold), vec![3]);
    }

    #[test]
    fn interpolates_symmetric_peak() {
        let sweep = [0.0, 4.0, 5.0, 4.0, 0.0];
        let (distances, amplitudes) = interpolate_peaks(&sweep, &[2, 0], 100, 2, 0.0025);
        assert_eq!(distances.len(), 1);
        assert!((distances[0] - 104.0 * 0.0025).abs() < 1e-12);
        assert!((amplitudes[0] - 5.0).abs() < 1e-12);
    }
}
