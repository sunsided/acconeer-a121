//! Model of the Acconeer A121 radar SDK, free of transport details.
//!
//! The crate is `no_std` by default. The `exploration` feature (needs `std`) adds a client for
//! the Exploration Server in [`exploration`]; `serde` adds (de)serialization.
//!
//! This crate holds the types that the Acconeer C SDK (RSS) calls `acc_config_t`,
//! `acc_processing_metadata_t` and `acc_processing_result_t`. Every transport uses these
//! types: the Exploration Server client, the I²C register driver, and firmware that links
//! the RSS library.
//!
//! The validation rules mirror the Acconeer Python Exploration Tool
//! (`acconeer.exptool.a121`, Clear BSD license, Copyright Acconeer AB).
//!
//! ```mermaid
//! flowchart LR
//!     SessionConfig -- groups --> SensorConfig
//!     SensorConfig --> SubsweepConfig
//!     SensorConfig -- setup --> Metadata
//!     Metadata -- shape --> Frame
//!     ResultInfo --- Frame
//! ```
#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]

pub mod config;
#[cfg(feature = "exploration")]
#[cfg_attr(docsrs, doc(cfg(feature = "exploration")))]
pub mod exploration;
pub mod iq;
pub mod metadata;
pub mod result;
pub mod tick;

pub use config::{
    ConfigError, IdleState, MAX_GROUPS, MAX_SENSORS_PER_GROUP, MAX_SUBSWEEPS, Prf, Profile,
    SensorConfig, SensorEntry, SensorGroup, SessionConfig, SessionError, SubsweepConfig,
};
pub use iq::Iq;
pub use metadata::Metadata;
pub use result::{Frame, ResultInfo};
pub use tick::TickUnwrapper;

/// Approximate distance between two adjacent base points, in meters.
///
/// The exact value comes from the sensor in [`Metadata::base_step_length_m`]. Use this
/// constant only before a session is set up.
pub const APPROX_BASE_STEP_LENGTH_M: f32 = 2.5e-3;

/// Number of points the sensor measures in one sparse IQ batch ("points per chunk").
///
/// A step length must be a divisor or a multiple of this value.
pub const SPARSE_IQ_PPC: u16 = 24;

/// Size of the sensor buffer, in IQ points.
pub const SENSOR_BUFFER_POINTS: u32 = 4096;
