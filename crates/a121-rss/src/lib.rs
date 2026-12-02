//! Rust bindings to Acconeer's A121 RSS library (Radar System Software) for firmware.
//!
//! The crate drives an A121 sensor directly over SPI with the RSS library from the Acconeer
//! SDK. It uses the [`a121`] types for configs, metadata and frames, and `embedded-hal` 1.0
//! for SPI, pins and delays.
//!
//! # The SDK is not included
//!
//! The RSS library and its headers are licensed by Acconeer and are not part of this
//! repository. Get the SDK from Acconeer and accept its license. Then set
//! `ACCONEER_SDK_DIR` to the SDK directory (the one with `Inc/` and `lib/`) and build for
//! an ARM target such as `thumbv7em-none-eabihf`. The build script generates the bindings
//! with bindgen and links `libacconeer_a121.a`.
//!
//! Without the SDK, or for a host target, the crate builds without the `a121_rss_sdk` cfg.
//! Then only the parts that do not call the library are available: [`SensorPins`],
//! [`Calibration`] storage, [`AlignedBuffer`], [`Error`], and the configs, calibration
//! storage and result types of the [`distance`] and [`presence`] detectors. This keeps
//! `cargo check` and `cargo doc` working on machines without the SDK.
//!
//! # Detectors
//!
//! The [`distance`] and [`presence`] modules wrap Acconeer's detector libraries
//! (`libacc_detector_distance_a121.a`, `libacc_detector_presence_a121.a`). Their
//! `Detector` types drive a `Sensor` in the `Idle` state: the detector prepares the
//! sensor with the settings it chose. The build links these libraries too; the linker
//! takes only the parts that the firmware calls.
//!
//! # Memory
//!
//! - The RSS library allocates its internal state through the HAL. This crate forwards
//!   these calls to the Rust global allocator, so the firmware must define a
//!   `#[global_allocator]` (for example with `embedded-alloc`).
//! - The radar data buffer comes from the caller as `&mut [u8]`, aligned to 8 bytes. Use
//!   [`AlignedBuffer`] to get one. Its size must be at least `Rss::buffer_size` for the
//!   config, also during calibration.
//!
//! # Lifecycle
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Idle: Sensor::create
//!     Idle --> Idle: calibrate
//!     Idle --> Prepared: prepare(config, calibration)
//!     Prepared --> Prepared: measure, wait, read
//!     Prepared --> Hibernating: hibernate
//!     Hibernating --> Prepared: wake
//!     Prepared --> Idle: into_idle
//! ```
#![no_std]

extern crate alloc;

mod buffer;
mod calibration;
#[cfg(any(a121_rss_sdk, test))]
mod complex_math;
#[cfg(any(a121_rss_sdk, test))]
mod config;
mod detector_config;
pub mod distance;
mod error;
mod pins;
pub mod presence;

#[cfg(a121_rss_sdk)]
mod assembly_test;
#[cfg(a121_rss_sdk)]
#[expect(
    unsafe_code,
    reason = "the C library boundary; every unsafe block has a SAFETY comment"
)]
mod ffi;
#[cfg(a121_rss_sdk)]
#[expect(
    unsafe_code,
    reason = "C callbacks of the HAL; every unsafe block has a SAFETY comment"
)]
mod hal;
#[cfg(a121_rss_sdk)]
mod rss;
#[cfg(a121_rss_sdk)]
mod sensor;

pub use buffer::{AlignedBuffer, BUFFER_ALIGN};
pub use calibration::{CALIBRATION_SIZE, Calibration};
pub use error::{Error, Operation};
pub use pins::SensorPins;

#[cfg(a121_rss_sdk)]
pub use assembly_test::{AssemblyTestResult, MAX_ASSEMBLY_TESTS};
#[cfg(a121_rss_sdk)]
pub use hal::{LogFn, LogLevel};
#[cfg(a121_rss_sdk)]
pub use rss::{Rss, version, version_hex};
#[cfg(a121_rss_sdk)]
pub use sensor::{Hibernating, Idle, Prepared, Sensor};
