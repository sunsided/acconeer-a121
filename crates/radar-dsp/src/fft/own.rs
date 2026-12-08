//! FFT that needs only `alloc`: iterative radix-2 for powers of two, Bluestein's algorithm
//! for other lengths.
//!
//! Bluestein writes the DFT of length `n` as a convolution with the chirp
//! `w[k] = exp(-πi k² / n)` and does the convolution with radix-2 FFTs of length
//! `m >= 2n - 1`. The twiddles and chirps are computed in `f64` and rounded once to the
//! sample type, so `f32` plans do not lose precision during planning.

use core::f64::consts::PI;

use num_complex::Complex;
use num_traits::Float;

use super::Sample;
use crate::prelude::*;

/// Converts a count or an index to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "FFT lengths and indexes stay far below 2^53, which is exact in f64"
)]
const fn count_to_f64(n: usize) -> f64 {
    n as f64
}

/// A planned forward FFT of a fixed length.
#[derive(Clone)]
pub(super) struct Plan<T> {
    /// Number of points.
    len: usize,
    /// The algorithm for this length.
    kind: Kind<T>,
}

/// The algorithm of a [`Plan`].
#[derive(Clone)]
enum Kind<T> {
    /// The length is a power of two (or 0).
    Radix2(Radix2<T>),
    /// Any other length.
    Bluestein(Bluestein<T>),
}

impl<T: Sample> Plan<T> {
    /// Plans a forward FFT of `len` points.
    pub(super) fn new(len: usize) -> Self {
        let kind = if len <= 1 || len.is_power_of_two() {
            Kind::Radix2(Radix2::new(len))
        } else {
            Kind::Bluestein(Bluestein::new(len))
        };

        Self { len, kind }
    }

    /// Returns the number of points.
    pub(super) fn len(&self) -> usize {
        self.len
    }

    /// Returns the scratch length that [`Plan::process_with_scratch`] needs.
    pub(super) fn scratch_len(&self) -> usize {
        match &self.kind {
            Kind::Radix2(_) => 0,
            Kind::Bluestein(b) => b.inner.len(),
        }
    }

    /// Transforms `buffer` in place with the scratch space `scratch`.
    ///
    /// # Panics
    ///
    /// Panics if the length of `buffer` is not [`Plan::len`] or `scratch` is shorter than
    /// [`Plan::scratch_len`].
    pub(super) fn process_with_scratch(
        &self,
        buffer: &mut [Complex<T>],
        scratch: &mut [Complex<T>],
    ) {
        assert_eq!(
            buffer.len(),
            self.len,
            "buffer length must be the FFT length"
        );
        assert!(
            scratch.len() >= self.scratch_len(),
            "scratch must hold scratch_len() values"
        );

        match &self.kind {
            Kind::Radix2(r) => r.forward(buffer),
            Kind::Bluestein(b) => b.process(buffer, &mut scratch[..b.inner.len()]),
        }
    }
}

/// Iterative radix-2 decimation-in-time FFT.
#[derive(Clone)]
struct Radix2<T> {
    /// `exp(-2πi k / n)` for `k < n / 2`.
    twiddles: Vec<Complex<T>>,
}

impl<T: Sample> Radix2<T> {
    /// Plans an FFT of `len` points. `len` is 0 or a power of two.
    fn new(len: usize) -> Self {
        let n = count_to_f64(len);
        let twiddles = (0..len / 2)
            .map(|k| unit(-2.0 * PI * count_to_f64(k) / n))
            .collect();

        Self { twiddles }
    }

    /// Returns the number of points.
    fn len(&self) -> usize {
        (self.twiddles.len() * 2).max(1)
    }

    /// Computes the unnormalized forward FFT of `buffer` in place.
    fn forward(&self, buffer: &mut [Complex<T>]) {
        let n = buffer.len();
        if n <= 1 {
            return;
        }

        bit_reverse(buffer);

        let mut size = 2;
        while size <= n {
            self.butterflies(buffer, size);
            size *= 2;
        }
    }

    /// Computes the unnormalized inverse FFT of `buffer` in place.
    fn inverse(&self, buffer: &mut [Complex<T>]) {
        conjugate(buffer);
        self.forward(buffer);
        conjugate(buffer);
    }

    /// Combines the transforms of length `size / 2` into transforms of length `size`.
    fn butterflies(&self, buffer: &mut [Complex<T>], size: usize) {
        let half = size / 2;
        let stride = buffer.len() / size;

        for block in buffer.chunks_exact_mut(size) {
            let (low, high) = block.split_at_mut(half);
            for (k, (a, b)) in low.iter_mut().zip(high).enumerate() {
                let t = *b * self.twiddles[k * stride];
                *b = *a - t;
                *a = *a + t;
            }
        }
    }
}

/// Bluestein (chirp-z) FFT for lengths that are not a power of two.
#[derive(Clone)]
struct Bluestein<T> {
    /// The chirp `exp(-πi k² / n)` for `k < n`.
    chirp: Vec<Complex<T>>,
    /// FFT of the conjugate chirp, extended symmetrically to the inner length, divided by
    /// the inner length to normalize the inverse FFT.
    kernel: Vec<Complex<T>>,
    /// Radix-2 FFT of length `m`: the smallest power of two `>= 2n - 1`.
    inner: Radix2<T>,
}

impl<T: Sample> Bluestein<T> {
    /// Plans an FFT of `len >= 2` points.
    ///
    /// # Panics
    ///
    /// Panics if `len` exceeds `usize::MAX / 4`, where the inner length would overflow.
    /// The plan needs far more memory than exists long before that.
    fn new(len: usize) -> Self {
        assert!(len <= usize::MAX / 4, "FFT length too large");
        let inner = Radix2::new((2 * len - 1).next_power_of_two());
        let m = inner.len();
        let chirp = chirp(len);

        let mut kernel = vec![Complex::new(T::zero(), T::zero()); m];
        for (k, w) in chirp.iter().enumerate() {
            kernel[k] = w.conj();
            if k > 0 {
                kernel[m - k] = w.conj();
            }
        }

        inner.forward(&mut kernel);
        let scale = cast::<T>(1.0 / count_to_f64(m));
        for z in &mut kernel {
            *z = *z * scale;
        }

        Self {
            chirp,
            kernel,
            inner,
        }
    }

    /// Transforms `buffer` in place. `scratch` has the inner length.
    fn process(&self, buffer: &mut [Complex<T>], scratch: &mut [Complex<T>]) {
        scratch.fill(Complex::new(T::zero(), T::zero()));
        for ((s, &x), &w) in scratch.iter_mut().zip(buffer.iter()).zip(&self.chirp) {
            *s = x * w;
        }

        self.inner.forward(scratch);
        for (s, &k) in scratch.iter_mut().zip(&self.kernel) {
            *s = *s * k;
        }
        self.inner.inverse(scratch);

        for ((x, &s), &w) in buffer.iter_mut().zip(scratch.iter()).zip(&self.chirp) {
            *x = s * w;
        }
    }
}

/// Returns the chirp `exp(-πi k² / n)` for `k < n`.
///
/// The exponent uses `k² mod 2n`, so the angle stays below `2π` and keeps its precision.
/// The residue `r < 2n` and the step `2k + 1 < 2n` fit `usize`: a plan of `n` complex
/// values needs `16n` bytes, so `n <= isize::MAX / 16`.
fn chirp<T: Sample>(len: usize) -> Vec<Complex<T>> {
    let n = count_to_f64(len);
    let modulus = 2 * len;
    let mut residue = 0;

    (0..len)
        .map(|k| {
            let w = unit(-PI * count_to_f64(residue) / n);
            residue = (residue + 2 * k + 1) % modulus;
            w
        })
        .collect()
}

/// Returns `exp(i angle)`, computed in `f64` and rounded to `T`.
fn unit<T: Sample>(angle: f64) -> Complex<T> {
    Complex::new(cast(Float::cos(angle)), cast(Float::sin(angle)))
}

/// Rounds an `f64` to the sample type.
fn cast<T: Sample>(x: f64) -> T {
    num_traits::cast(x).expect("every f64 converts to f32 or f64")
}

/// Replaces every value with its complex conjugate.
fn conjugate<T: Sample>(buffer: &mut [Complex<T>]) {
    for z in buffer {
        *z = z.conj();
    }
}

/// Puts the values in bit-reversed index order. The length is a power of two.
fn bit_reverse<T>(buffer: &mut [Complex<T>]) {
    let n = buffer.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;

        if i < j {
            buffer.swap(i, j);
        }
    }
}

#[cfg(test)]
mod tests {
    use num_complex::Complex64;

    use super::*;

    /// Returns the DFT of `x` by the definition.
    fn naive_dft(x: &[Complex64]) -> Vec<Complex64> {
        let n = count_to_f64(x.len());
        (0..x.len())
            .map(|k| {
                x.iter()
                    .enumerate()
                    .map(|(j, &v)| {
                        let angle = -2.0 * PI * count_to_f64((j * k) % x.len()) / n;
                        v * Complex64::from_polar(1.0, angle)
                    })
                    .sum()
            })
            .collect()
    }

    /// Returns a test signal of `len` points.
    fn signal(len: usize) -> Vec<Complex64> {
        (0..len)
            .map(|i| {
                let t = count_to_f64(i);
                Complex64::new((0.7 * t).sin() + 0.1 * t, (1.3 * t).cos() - 0.05 * t)
            })
            .collect()
    }

    /// Transforms `x` with an own plan.
    fn own_fft(x: &[Complex64]) -> Vec<Complex64> {
        let plan = Plan::new(x.len());
        assert_eq!(plan.len(), x.len());
        let mut buffer = x.to_vec();
        let mut scratch = vec![Complex64::default(); plan.scratch_len()];
        plan.process_with_scratch(&mut buffer, &mut scratch);
        buffer
    }

    /// Asserts that two spectra agree to `tolerance` relative to the largest magnitude.
    fn assert_close(actual: &[Complex64], expected: &[Complex64], tolerance: f64) {
        let scale = expected.iter().map(|z| z.norm()).fold(1.0, f64::max);
        for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
            assert!(
                (a - e).norm() <= tolerance * scale,
                "bin {k}: {a} differs from {e}"
            );
        }
    }

    #[test]
    fn matches_naive_dft() {
        for len in [1, 2, 3, 4, 5, 7, 8, 12, 16, 17, 31, 64, 100, 129] {
            let x = signal(len);
            assert_close(&own_fft(&x), &naive_dft(&x), 1e-12);
        }
    }

    #[cfg(feature = "std")]
    #[test]
    fn matches_rustfft() {
        for len in [6, 16, 24, 50, 64, 100, 256, 1000, 1024] {
            let x = signal(len);
            let mut expected = x.clone();
            crate::fft::Fft::<f64>::new(len).process(&mut expected);
            assert_close(&own_fft(&x), &expected, 1e-12);
        }
    }

    #[test]
    fn f32_plan_matches_f64() {
        let x = signal(48);
        let mut single: Vec<Complex<f32>> = x
            .iter()
            .map(|z| {
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "rounding to f32 is the test"
                )]
                Complex::new(z.re as f32, z.im as f32)
            })
            .collect();

        let plan = Plan::<f32>::new(48);
        let mut scratch = vec![Complex::default(); plan.scratch_len()];
        plan.process_with_scratch(&mut single, &mut scratch);

        let widened: Vec<Complex64> = single
            .iter()
            .map(|z| Complex64::new(f64::from(z.re), f64::from(z.im)))
            .collect();
        assert_close(&widened, &naive_dft(&x), 1e-5);
    }
}
