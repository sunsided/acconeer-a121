//! Recording of the mean envelope and its deviation for the recorded threshold.
//!
//! Port of the recorded threshold calibration of
//! `acconeer.exptool.a121.algo.distance._processors` (Clear BSD, Copyright Acconeer AB).

use super::Geometry;

use crate::prelude::*;

/// Frames that a valid deviation needs.
const MIN_FRAMES: f64 = 2.0;

/// Sums of the envelopes of the recorded threshold calibration.
#[derive(Debug, Clone)]
pub(super) struct RecordedThresholdAccumulator {
    /// Sum of the envelopes.
    sum: Vec<f64>,
    /// Sum of the squared envelopes.
    sum_squares: Vec<f64>,
    /// Number of frames including the next one. Starts at 1.
    count: f64,
    /// Noise deviation with the transmitter off, per range subsweep.
    bg_noise_std: Vec<f64>,
}

impl RecordedThresholdAccumulator {
    /// Creates empty sums for envelopes of `points` points.
    pub(super) fn new(points: usize, bg_noise_std: Vec<f64>) -> Self {
        Self {
            sum: vec![0.0; points],
            sum_squares: vec![0.0; points],
            count: 1.0,
            bg_noise_std,
        }
    }

    /// Adds one envelope. Returns the mean envelope and, from the second frame on, the
    /// relative signal deviation per range subsweep.
    ///
    /// The relative deviation is the deviation of the envelope over frames, without the
    /// transmitter-off noise, divided by the mean envelope and averaged over the subsweep.
    pub(super) fn update(
        &mut self,
        abs_sweep: &[f64],
        geometry: &Geometry,
    ) -> (Vec<f64>, Option<Vec<f64>>) {
        for ((s, q), &a) in self
            .sum
            .iter_mut()
            .zip(&mut self.sum_squares)
            .zip(abs_sweep)
        {
            *s += a;
            *q += a * a;
        }

        let mean: Vec<f64> = self.sum.iter().map(|s| s / self.count).collect();
        let noise_std =
            (self.count >= MIN_FRAMES).then(|| self.relative_deviation(&mean, geometry));
        self.count += 1.0;

        (mean, noise_std)
    }

    /// Returns the relative signal deviation per range subsweep.
    fn relative_deviation(&self, mean: &[f64], geometry: &Geometry) -> Vec<f64> {
        let n = self.count;
        let std: Vec<f64> = self
            .sum_squares
            .iter()
            .zip(mean)
            .map(|(q, m)| ((q / n - m * m).abs() * n / (n - 1.0)).sqrt())
            .collect();
        let breakpoints = &geometry.subsweep_breakpoints;
        let margin = geometry.filter_margin;

        self.bg_noise_std
            .iter()
            .zip(breakpoints.windows(2))
            .map(|(&tx_off, bounds)| {
                let end = bounds[1].saturating_sub(margin).min(mean.len());
                let start = bounds[0].saturating_sub(margin).min(end);
                let values: Vec<f64> = (start..end)
                    .map(|i| (std[i] * std[i] - tx_off * tx_off).max(0.0).sqrt() / mean[i])
                    .collect();

                values.iter().sum::<f64>() / crate::algo::count_to_f64(values.len())
            })
            .collect()
    }
}
