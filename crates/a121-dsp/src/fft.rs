//! Forward complex FFT of a fixed length.
//!
//! With the `std` feature, [`Fft`] uses `rustfft`. Without it, [`Fft`] uses the radix-2 and
//! Bluestein FFT in `own`, which needs only `alloc`. Both compute the unnormalized forward
//! transform `X[k] = sum_j x[j] * exp(-2πi jk / n)`.

#[cfg(any(not(feature = "std"), test))]
mod own;

use num_complex::Complex;

use crate::prelude::*;

/// Float types that the FFT supports: `f32` and `f64`.
#[cfg(feature = "std")]
pub(crate) trait Sample: num_traits::Float + rustfft::FftNum {}

/// Float types that the FFT supports: `f32` and `f64`.
#[cfg(not(feature = "std"))]
pub(crate) trait Sample: num_traits::Float {}

impl Sample for f32 {}
impl Sample for f64 {}

/// A planned forward FFT of a fixed length.
#[derive(Clone)]
pub(crate) struct Fft<T: Sample> {
    /// The `rustfft` plan.
    #[cfg(feature = "std")]
    plan: alloc::sync::Arc<dyn rustfft::Fft<T>>,
    /// The own plan.
    #[cfg(not(feature = "std"))]
    plan: own::Plan<T>,
}

impl<T: Sample> Fft<T> {
    /// Plans a forward FFT of `len` points.
    #[must_use]
    pub(crate) fn new(len: usize) -> Self {
        Self {
            #[cfg(feature = "std")]
            plan: rustfft::FftPlanner::new().plan_fft_forward(len),
            #[cfg(not(feature = "std"))]
            plan: own::Plan::new(len),
        }
    }

    /// Returns the number of points.
    #[must_use]
    pub(crate) fn len(&self) -> usize {
        self.plan.len()
    }

    /// Returns the scratch length that [`Fft::process_with_scratch`] needs.
    #[must_use]
    pub(crate) fn scratch_len(&self) -> usize {
        #[cfg(feature = "std")]
        let len = self.plan.get_inplace_scratch_len();
        #[cfg(not(feature = "std"))]
        let len = self.plan.scratch_len();

        len
    }

    /// Transforms `buffer` in place. Allocates the scratch space.
    ///
    /// # Panics
    ///
    /// Panics if the length of `buffer` is not [`Fft::len`].
    pub(crate) fn process(&self, buffer: &mut [Complex<T>]) {
        let mut scratch = vec![Complex::new(T::zero(), T::zero()); self.scratch_len()];
        self.process_with_scratch(buffer, &mut scratch);
    }

    /// Transforms `buffer` in place with the scratch space `scratch`.
    ///
    /// # Panics
    ///
    /// Panics if the length of `buffer` is not [`Fft::len`] or `scratch` is shorter than
    /// [`Fft::scratch_len`].
    pub(crate) fn process_with_scratch(
        &self,
        buffer: &mut [Complex<T>],
        scratch: &mut [Complex<T>],
    ) {
        self.plan.process_with_scratch(buffer, scratch);
    }
}
