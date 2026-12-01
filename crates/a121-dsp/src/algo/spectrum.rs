//! Magnitude spectra of real signals, as `numpy.fft.rfft` and `numpy.fft.rfftfreq`.

use std::fmt;
use std::sync::Arc;

use num_complex::Complex64;
use rustfft::{Fft, FftPlanner};

use super::count_to_f64;

/// A planned FFT of a fixed length for real input.
#[derive(Clone)]
pub struct RealSpectrum {
    /// The complex FFT. The imaginary input parts are zero.
    fft: Arc<dyn Fft<f64>>,
}

impl fmt::Debug for RealSpectrum {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RealSpectrum")
            .field("len", &self.fft.len())
            .finish()
    }
}

impl RealSpectrum {
    /// Plans an FFT of `len` points.
    #[must_use]
    pub fn new(len: usize) -> Self {
        Self {
            fft: FftPlanner::new().plan_fft_forward(len),
        }
    }

    /// Returns `|rfft(x, n=len)|`: `len / 2 + 1` magnitudes.
    ///
    /// The input is padded with zeros or cut to the FFT length.
    #[must_use]
    pub fn magnitudes(&self, x: impl IntoIterator<Item = f64>) -> Vec<f64> {
        let len = self.fft.len();
        let mut buffer: Vec<Complex64> = x
            .into_iter()
            .chain(std::iter::repeat(0.0))
            .take(len)
            .map(|v| Complex64::new(v, 0.0))
            .collect();

        self.fft.process(&mut buffer);

        buffer.iter().take(len / 2 + 1).map(|z| z.norm()).collect()
    }
}

/// Returns the frequencies of the `n / 2 + 1` bins of a real FFT of `n` points at `fs`
/// hertz, as `numpy.fft.rfftfreq(n, 1 / fs)`.
#[must_use]
pub fn rfft_frequencies(n: usize, fs: f64) -> Vec<f64> {
    let step = 1.0 / (count_to_f64(n) * (1.0 / fs));

    (0..=n / 2).map(|k| count_to_f64(k) * step).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn magnitudes_of_a_cosine() {
        let x = (0..8).map(|i| (std::f64::consts::PI / 2.0 * count_to_f64(i)).cos());
        let m = RealSpectrum::new(8).magnitudes(x);
        assert_eq!(m.len(), 5);
        assert!((m[2] - 4.0).abs() < 1e-12);
        assert!(m[1].abs() < 1e-12);
    }

    #[test]
    fn frequencies_match_numpy() {
        // numpy.fft.rfftfreq(5, 1 / 10) = [0, 2, 4]
        assert_eq!(rfft_frequencies(5, 10.0), vec![0.0, 2.0, 4.0]);
    }
}
