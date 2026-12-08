//! Hardware-independent radar signal processing.
//!
//! Building blocks that do not depend on a particular sensor, shared by the Acconeer A121
//! crates (`a121-dsp`) and the 24 GHz FMCW drivers (`ld2413`, `s5km312cl`):
//!
//! - [`fft`]: forward complex FFT of a fixed length, `f32` or `f64`.
//! - [`grid`]: a dense two-dimensional array of `f32` values, such as a range-Doppler map.
//! - [`cfar`]: two-dimensional order-statistic CFAR (map median) on a [`Grid`].
//! - [`integrate`]: non-coherent integration of maps over frames.
//!
//! # Features
//!
//! The crate is `no_std` and needs `alloc`. The `std` feature (default) uses the float
//! math of `std` and `rustfft`. Without `std`, the float math comes from `libm` and the FFT
//! is a radix-2 FFT with Bluestein's algorithm for other lengths. The results agree to
//! the rounding error of the float type.
//!
//! ```mermaid
//! flowchart LR
//!     Samples --> Fft[FFT]
//!     Fft --> Map[range-Doppler map]
//!     Map --> Integrator[non-coherent integration over frames]
//!     Integrator --> Cfar[2D OS-CFAR]
//!     Cfar --> Detections
//! ```
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod cfar;
pub mod fft;
pub mod grid;
pub mod integrate;
mod prelude;

pub use grid::Grid;
