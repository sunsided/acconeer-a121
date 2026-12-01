//! Value-to-color mapping for heatmaps, shared by the TUI and the GUI.

/// Viridis color stops, from low to high.
const VIRIDIS: [[u8; 3]; 6] = [
    [68, 1, 84],
    [65, 68, 135],
    [42, 120, 142],
    [34, 168, 132],
    [122, 209, 81],
    [253, 231, 37],
];

/// Returns the viridis color for `t` in `0.0..=1.0`. Values outside are clamped, NaN is 0.
#[must_use]
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "values are clamped to 0..=255 before the conversion"
)]
pub fn viridis(t: f32) -> [u8; 3] {
    let t = if t.is_nan() { 0.0 } else { t.clamp(0.0, 1.0) };
    let last = VIRIDIS.len() - 1;
    #[expect(clippy::cast_precision_loss, reason = "6 stops, exact in f32")]
    let position = t * last as f32;
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "0 <= position <= 5"
    )]
    let index = (position.floor() as usize).min(last - 1);
    #[expect(clippy::cast_precision_loss, reason = "index below 6, exact in f32")]
    let fraction = position - index as f32;

    let (a, b) = (VIRIDIS[index], VIRIDIS[index + 1]);
    core::array::from_fn(|i| {
        let value = f32::from(a[i]) + (f32::from(b[i]) - f32::from(a[i])) * fraction;
        value.round().clamp(0.0, 255.0) as u8
    })
}

/// Maps magnitudes to `0.0..=1.0` on a dB scale.
///
/// The largest magnitude maps to 1, magnitudes `dynamic_range_db` or more below it map to 0.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DbScale {
    /// 20·log10 of the largest magnitude.
    top_db: f32,
    /// Range in dB that maps to `0.0..=1.0`. Always positive.
    range_db: f32,
}

impl DbScale {
    /// Creates a scale for values up to `max` with `dynamic_range_db` of range.
    #[must_use]
    pub fn new(max: f32, dynamic_range_db: f32) -> Self {
        Self {
            top_db: to_db(max),
            range_db: dynamic_range_db.max(1.0),
        }
    }

    /// Returns the position of `magnitude` on the scale, in `0.0..=1.0`.
    #[must_use]
    pub fn normalize(&self, magnitude: f32) -> f32 {
        ((to_db(magnitude) - self.top_db) / self.range_db + 1.0).clamp(0.0, 1.0)
    }
}

/// Returns 20·log10 of a magnitude, with a floor of -200 dB for zero and negative values.
fn to_db(magnitude: f32) -> f32 {
    20.0 * magnitude.max(1e-10).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viridis_ends() {
        assert_eq!(viridis(0.0), VIRIDIS[0]);
        assert_eq!(viridis(1.0), VIRIDIS[5]);
        assert_eq!(viridis(f32::NAN), VIRIDIS[0]);
    }

    #[test]
    fn db_scale() {
        let scale = DbScale::new(100.0, 40.0);
        assert!((scale.normalize(100.0) - 1.0).abs() < 1e-6);
        assert!((scale.normalize(10.0) - 0.5).abs() < 1e-6);
        assert_eq!(scale.normalize(0.0), 0.0);
    }
}
