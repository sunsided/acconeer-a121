//! Magnitude spectra of real signals, as `numpy.fft.rfft` and `numpy.fft.rfftfreq`, and the
//! Welch power spectral density of complex signals, as `scipy.signal.welch`.

use std::f64::consts::PI;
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

/// The two-sided Welch power spectral density of complex signals.
///
/// This is `scipy.signal.welch` with a periodic Hann window, no overlap, constant detrend,
/// density scaling and the mean over the segments, followed by `fftshift`. The zero
/// frequency is at index `segment_length / 2`.
#[derive(Clone)]
pub struct Welch {
    /// Samples per segment. Never 0.
    segment_length: usize,
    /// Sample rate, in hertz.
    fs: f64,
    /// Periodic Hann window of one segment.
    window: Vec<f64>,
    /// `1 / (fs * sum(window²))`: the density scale of the PSD.
    scale: f64,
    /// FFT over one segment.
    fft: Arc<dyn Fft<f64>>,
}

impl fmt::Debug for Welch {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Welch")
            .field("segment_length", &self.segment_length)
            .field("fs", &self.fs)
            .finish_non_exhaustive()
    }
}

impl Welch {
    /// Plans a Welch PSD with segments of `segment_length` samples at `fs` hertz.
    ///
    /// A segment length of 0 becomes 1.
    #[must_use]
    pub fn new(segment_length: usize, fs: f64) -> Self {
        let segment_length = segment_length.max(1);
        let n = count_to_f64(segment_length);
        let window: Vec<f64> = (0..segment_length)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * count_to_f64(i) / n).cos())
            .collect();
        let scale = 1.0 / (fs * window.iter().map(|w| w * w).sum::<f64>());

        Self {
            fft: FftPlanner::new().plan_fft_forward(segment_length),
            segment_length,
            fs,
            window,
            scale,
        }
    }

    /// Returns the number of samples per segment.
    #[must_use]
    pub fn segment_length(&self) -> usize {
        self.segment_length
    }

    /// Returns the frequency of each PSD bin, in hertz, ascending.
    #[must_use]
    pub fn frequencies(&self) -> Vec<f64> {
        fftshift(&fft_frequencies(self.segment_length, self.fs))
    }

    /// Returns the shifted PSD of `samples`: the mean over the whole segments.
    ///
    /// Samples after the last whole segment are ignored. Without a whole segment, the PSD
    /// is NaN.
    #[must_use]
    pub fn psd(&self, samples: &[Complex64]) -> Vec<f64> {
        let n = self.segment_length;
        let mut power = vec![0.0; n];
        let mut buffer = vec![Complex64::default(); n];

        for segment in samples.chunks_exact(n) {
            let mean = segment.iter().sum::<Complex64>() / count_to_f64(n);

            for ((b, &s), &w) in buffer.iter_mut().zip(segment).zip(&self.window) {
                *b = (s - mean) * w;
            }

            self.fft.process(&mut buffer);

            for (p, b) in power.iter_mut().zip(&buffer) {
                *p += b.norm_sqr() * self.scale;
            }
        }

        let segments = count_to_f64(samples.len() / n);

        fftshift(&power).iter().map(|p| p / segments).collect()
    }
}

/// Returns the FFT bin frequencies for `n` bins at `fs` hertz, as `numpy.fft.fftfreq`.
#[must_use]
pub fn fft_frequencies(n: usize, fs: f64) -> Vec<f64> {
    let step = 1.0 / (count_to_f64(n) * (1.0 / fs));
    let positive = n.div_ceil(2);

    (0..n)
        .map(|k| {
            if k < positive {
                count_to_f64(k) * step
            } else {
                -(count_to_f64(n - k)) * step
            }
        })
        .collect()
}

/// Moves the zero frequency to the middle, as `numpy.fft.fftshift`.
#[must_use]
pub fn fftshift(values: &[f64]) -> Vec<f64> {
    let mut shifted = values.to_vec();
    shifted.rotate_right(values.len() / 2);
    shifted
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_frequencies_match_numpy() {
        // numpy.fft.fftfreq(5, 1 / 10) = [0, 2, 4, -4, -2]
        assert_eq!(fft_frequencies(5, 10.0), vec![0.0, 2.0, 4.0, -4.0, -2.0]);
        assert_eq!(
            fftshift(&[0.0, 1.0, 2.0, -2.0, -1.0]),
            vec![-2.0, -1.0, 0.0, 1.0, 2.0]
        );
    }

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
