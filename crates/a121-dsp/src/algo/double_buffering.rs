//! The double-buffering frame filter: removes the outliers that double buffering adds to
//! some sweeps.
//!
//! Port of `double_buffering_frame_filter` of `acconeer.exptool.a121.algo._utils`
//! (Clear BSD, Copyright Acconeer AB).
//!
//! The filter computes the 2nd order difference along the sweeps of each point. A sweep is
//! an outlier where the magnitude of this difference is more than 5 times the mean. The
//! filter replaces an outlier with `(2 * previous + second_next) / 3`, or with a median
//! close to the ends of the frame.

use a121::{Frame, Iq};

use crate::prelude::*;

/// Smallest number of sweeps for a reliable outlier detection.
const MIN_NUM_SWEEPS: usize = 32;

/// Factor above the mean absolute difference that marks an outlier.
const MEAN_ABS_DEV_OUTLIER_TH: i64 = 5;

/// Removes the double-buffering outliers from a frame.
///
/// Returns the filtered frame in the layout of `frame` (sweep-major), or `None` if the
/// frame has fewer than 32 sweeps.
///
/// The arithmetic follows the Python tool with `numpy` 1.x: the differences wrap in
/// `i16`, the interpolation does not.
#[must_use]
pub fn double_buffering_frame_filter(frame: &Frame<'_>) -> Option<Vec<Iq>> {
    let num_sweeps = frame.num_sweeps();

    if num_sweeps < MIN_NUM_SWEEPS {
        return None;
    }

    let points = frame.sweep_len();
    let mut filtered = frame.data().to_vec();

    for point in 0..points {
        let column: Vec<Iq> = frame.sweeps().map(|sweep| sweep[point]).collect();
        let outliers = outliers(&column);
        let mut re: Vec<i16> = column.iter().map(|iq| iq.re).collect();
        let mut im: Vec<i16> = column.iter().map(|iq| iq.im).collect();

        for index in outliers {
            replace_outlier(&mut re, index);
            replace_outlier(&mut im, index);
        }

        for (sweep, (&re, &im)) in re.iter().zip(&im).enumerate() {
            filtered[sweep * points + point] = Iq::new(re, im);
        }
    }

    Some(filtered)
}

/// Returns the sweep indexes of the outliers in the sweeps of one point, ascending.
///
/// `column` has [`MIN_NUM_SWEEPS`] values or more.
fn outliers(column: &[Iq]) -> Vec<usize> {
    let n = column.len();
    let mut magnitudes = vec![0_i16; n];

    for (i, w) in column.windows(3).enumerate() {
        let re = second_difference(w[0].re, w[1].re, w[2].re);
        let im = second_difference(w[0].im, w[1].im, w[2].im);
        magnitudes[i + 1] = re.wrapping_abs().wrapping_add(im.wrapping_abs());
    }

    let sum: i64 = magnitudes.iter().map(|&m| i64::from(m)).sum();
    let divisor = i64::try_from(n - 2).expect("sweep count fits into i64");
    let threshold = MEAN_ABS_DEV_OUTLIER_TH * sum.div_euclid(divisor);

    magnitudes
        .iter()
        .enumerate()
        .filter(|&(_, &m)| i64::from(m) > threshold)
        .map(|(i, _)| i)
        .collect()
}

/// Returns `x2 - 2 x1 + x0`, wrapped to `i16` as `numpy.diff(n=2)` on `int16` data.
fn second_difference(x0: i16, x1: i16, x2: i16) -> i16 {
    x2.wrapping_sub(x1).wrapping_sub(x1.wrapping_sub(x0))
}

/// Replaces the value at `index` in place, with a median at the ends and an
/// interpolation elsewhere.
fn replace_outlier(values: &mut [i16], index: usize) {
    let n = values.len();

    values[index] = if index <= 1 {
        median(&values[index..(index + 4).min(n)])
    } else if index >= n - 2 {
        median(&values[index - 3..index])
    } else {
        let previous = i32::from(values[index - 1]);
        let second_next = i32::from(values[(index + 2).min(n - 1)]);
        i16::try_from((2 * previous + second_next) / 3)
            .expect("a weighted mean of i16 values fits into i16")
    };
}

/// Returns the median of a non-empty slice, truncated toward zero like the cast of the
/// `numpy.median` result to `int16`.
fn median(values: &[i16]) -> i16 {
    let mut sorted = values.to_vec();
    sorted.sort_unstable();
    let middle = sorted.len() / 2;

    if sorted.len() % 2 == 1 {
        return sorted[middle];
    }

    let sum = i32::from(sorted[middle - 1]) + i32::from(sorted[middle]);

    i16::try_from(sum / 2).expect("the mean of two i16 values fits into i16")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn removes_a_single_outlier() {
        let mut data: Vec<Iq> = (0..40).map(|i| Iq::new(100 + i, -50)).collect();
        data[10] = Iq::new(3000, -50);
        let frame = Frame::new(&data, 1).unwrap();
        let filtered = double_buffering_frame_filter(&frame).unwrap();
        // (2 * 109 + 112) / 3 = 110
        assert_eq!(filtered[10], Iq::new(110, -50));
        assert_eq!(filtered[20], data[20]);
    }

    #[test]
    fn magnitude_wraps_like_numpy_int16() {
        // numpy: abs(diff([0, -16000, 0], n=2)) + abs(diff([0, -1000, 0], n=2)) on int16
        // gives 32000 + 2000, wrapped to -31536.
        let re = second_difference(0, -16000, 0);
        let im = second_difference(0, -1000, 0);
        assert_eq!(re.wrapping_abs().wrapping_add(im.wrapping_abs()), -31536);
    }

    #[test]
    fn needs_32_sweeps() {
        let data = vec![Iq::default(); 31];
        let frame = Frame::new(&data, 1).unwrap();
        assert!(double_buffering_frame_filter(&frame).is_none());
    }

    #[test]
    fn median_truncates() {
        assert_eq!(median(&[1, 2, 4, 9]), 3);
        assert_eq!(median(&[-1, -2, -4, -9]), -3);
        assert_eq!(median(&[5, 1, 3]), 3);
    }
}
