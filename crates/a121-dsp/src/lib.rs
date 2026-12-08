//! Signal processing for Acconeer A121 IQ frames.
//!
//! The algorithms are ports of the Acconeer Python Exploration Tool
//! (`acconeer.exptool.a121.algo`, Clear BSD license, Copyright Acconeer AB):
//!
//! - [`sparse_iq`]: amplitude and phase per distance, and the distance-velocity
//!   (range-Doppler) map from an FFT over the sweeps of a frame.
//! - [`presence`]: the presence detector with its intra-frame (fast motion) and
//!   inter-frame (slow motion) scores, and the detector config with automatic subsweeps.
//! - [`distance`]: the distance detector: config translation, processors, aggregation and
//!   calibration.
//! - [`speed`]: the speed detector: Welch power spectrum over the sweeps of each point.
//! - [`phase_tracking`]: relative motion of the strongest reflector from its phase.
//! - [`breathing`]: breathing rate from the phase of the chest motion, with the presence
//!   detector to find the person.
//! - [`vibration`]: displacement spectrum of one point and the peaks above a CFAR threshold.
//! - [`touchless_button`]: hand detection close to the sensor against a background.
//! - [`tank_level`]: liquid level from the distance detector, with level tracking.
//! - [`waste_level`]: fill level of a bin from the phase stability over the sweeps.
//! - [`smart_presence`]: presence per distance zone, with a low power wake up config.
//! - [`parking`]: a car in front of the sensor from the signature of the range, with an
//!   obstruction check.
//! - [`hand_motion`]: hands under a faucet, with a low power presence wake up.
//! - [`surface_velocity`]: speed of a water surface from the Welch spectrum of a time
//!   series.
//! - [`cargo`]: utilization level and presence in a container, with alternating
//!   detectors.
//! - [`obstacle`]: distance and radial speed of obstacles in front of a moving robot, from
//!   range-Doppler maps with Kalman tracking, and an optional close proximity alarm.
//! - [`bilateration`]: positions in the plane from the distances of two sensors, with
//!   Kalman tracking per sensor, and time pairing for two independent sources.
//! - [`algo`]: helpers that the detectors share: profile constants, PRF selection, peak
//!   search and interpolation, the distance filter, the double-buffering frame filter,
//!   phase unwrapping, real and Welch spectra, strength and temperature models.
//! - [`compensation`]: temperature and distance offset compensation, loopback phase
//!   reference, phase jitter compensation and coherent subtraction of the direct leakage.
//!
//! The crate adds what the Python tool does not have, re-exported from the
//! hardware-independent `radar-dsp` crate:
//!
//! - [`cfar`]: two-dimensional order-statistic CFAR (map median) on a distance-velocity map.
//! - [`integrate`]: non-coherent integration of maps over frames.
//! - [`grid`]: the dense two-dimensional [`Grid`] that holds the maps.
//!
//! # Features
//!
//! The crate is `no_std` and needs `alloc`. The `std` feature (default) uses the float
//! math of `std` and the `rustfft`-backed FFT from `radar-dsp`. Without `std`, the float
//! math comes from `libm` and the FFT is a radix-2 FFT with Bluestein's algorithm for other lengths. The results agree to
//! the rounding error of the float type. The `serde` feature adds (de)serialization of the
//! configs and the calibration context.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> SparseIq
//!     SparseIq -- coherent FFT over sweeps --> Map[distance-velocity map]
//!     Map --> Integrator[non-coherent integration over frames]
//!     Integrator --> Cfar[2D OS-CFAR]
//!     Cfar --> Detections
//!     Frame --> Presence[presence detector]
//! ```
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod algo;
pub mod axes;
pub mod bilateration;
pub mod breathing;
pub mod cargo;
pub mod compensation;
pub mod distance;
pub mod hand_motion;
pub mod obstacle;
pub mod parking;
pub mod phase_tracking;
mod prelude;
pub mod presence;
pub mod smart_presence;
pub mod sparse_iq;
pub mod speed;
pub mod surface_velocity;
pub mod tank_level;
pub mod touchless_button;
pub mod vibration;
pub mod waste_level;

pub use radar_dsp::Grid;
/// The FFT that the detectors share, from `radar-dsp`.
use radar_dsp::fft;
pub use radar_dsp::{cfar, grid, integrate};
