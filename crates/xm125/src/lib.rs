//! # Acconeer XM125 radar module driver
//!
//! A platform-agnostic [`embedded-hal`] 1.0 driver for the Acconeer XM125 radar module,
//! talking to the Acconeer I²C applications over their register protocol
//! ([`xm125-registers`]).
//!
//! The module runs one application at a time. [`Xm125`] reads the application ID and
//! hands out a typed handle for it:
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> Xm125: new(i2c)
//!     Xm125 --> DistanceDetector: into_distance_detector()
//!     DistanceDetector --> DistanceDetector: configure() / measure() / recalibrate()
//!     DistanceDetector --> Xm125: reset_module()
//!     Xm125 --> PresenceDetector: into_presence_detector()
//!     PresenceDetector --> PresenceDetector: configure() / start() / read_result() / stop()
//!     PresenceDetector --> Xm125: reset_module()
//!     Xm125 --> BreathingApp: into_breathing_app()
//!     BreathingApp --> BreathingApp: configure() / start() / read_result() / stop()
//!     BreathingApp --> Xm125: reset_module()
//!     Xm125 --> CargoApp: into_cargo_app()
//!     CargoApp --> CargoApp: configure() / measure_utilization() / measure_presence()
//!     CargoApp --> Xm125: reset_module()
//! ```
//!
//! ## Example
//!
//! ```no_run
//! # fn demo<I: embedded_hal::i2c::I2c, D: embedded_hal::delay::DelayNs>(i2c: I, mut delay: D) -> Result<(), xm125::Error<I::Error>> {
//! use xm125::{DistanceConfig, Xm125};
//!
//! let mut detector = Xm125::new(i2c).into_distance_detector()?;
//! let config = DistanceConfig::new(200, 2000).with_threshold_sensitivity(0.8);
//! detector.configure(&config, &mut delay)?;
//!
//! let measurement = detector.measure(&mut delay)?;
//! for peak in &measurement.peaks {
//!     // peak.distance_mm, peak.strength_mdb
//! }
//! # Ok(()) }
//! ```
//!
//! The presence detector runs on its own after [`PresenceDetector::start`]; the host reads
//! the last result when it wants:
//!
//! ```no_run
//! # fn demo<I: embedded_hal::i2c::I2c, D: embedded_hal::delay::DelayNs>(i2c: I, mut delay: D) -> Result<(), xm125::Error<I::Error>> {
//! use xm125::{PresenceConfig, Xm125};
//!
//! let mut detector = Xm125::new(i2c).into_presence_detector()?;
//! detector.reconfigure(&PresenceConfig::new(300, 2500).with_frame_rate_hz(10.0), &mut delay)?;
//! detector.start(&mut delay)?;
//!
//! let result = detector.read_result()?;
//! if result.detected {
//!     // result.distance_mm
//! }
//! # Ok(()) }
//! ```
//!
//! The breathing application also runs on its own after [`BreathingApp::start`]. The cargo
//! application measures on command: [`CargoApp::measure_utilization`] for the fill level
//! of a container, and [`CargoApp::measure_presence`] for a presence burst of about 5 s.
//!
//! ```no_run
//! # fn demo<I: embedded_hal::i2c::I2c, D: embedded_hal::delay::DelayNs>(i2c: I, mut delay: D) -> Result<(), xm125::Error<I::Error>> {
//! use xm125::registers::cargo::ContainerSize;
//! use xm125::{CargoConfig, Xm125};
//!
//! let mut cargo = Xm125::new(i2c).into_cargo_app()?;
//! cargo.reconfigure(&CargoConfig::new(ContainerSize::Feet20), &mut delay)?;
//!
//! let fill = cargo.measure_utilization(&mut delay)?;
//! // fill.level_percent, fill.distance_mm
//! # Ok(()) }
//! ```
//!
//! ## Pins
//!
//! The driver uses the bus only. The application needs `WAKE_UP` high and waits for
//! `MCU_INT` high before the first transfer; drive these pins in the application.
//!
//! [`embedded-hal`]: https://crates.io/crates/embedded-hal
//! [`xm125-registers`]: https://crates.io/crates/xm125-registers
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(docsrs, feature(doc_cfg))]

mod app;
mod breathing;
mod cargo;
mod distance;
mod error;
mod presence;
mod units;
#[cfg(kani)]
mod verification;

pub use breathing::{BreathingApp, BreathingConfig, BreathingResult};
pub use cargo::{CargoApp, CargoConfig, CargoPresence, Utilization};
pub use distance::{DistanceConfig, DistanceDetector, Measurement, Peak};
pub use error::Error;
pub use presence::{PresenceConfig, PresenceDetector, PresenceResult};
pub use units::{Sensitivity, SignalQuality};
pub use xm125_registers as registers;
pub use xm125_registers::{DEFAULT_DEVICE_ADDRESS, GND_DEVICE_ADDRESS, VIN_DEVICE_ADDRESS};

use embedded_hal::i2c::I2c;
use xm125_registers::common::{ApplicationId, ApplicationIdRegister, ProtocolStatus, Version};
use xm125_registers::prelude::*;

/// Bounds for waiting on a busy command.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PollLimits {
    /// Pause between two status reads, in microseconds.
    pub interval_us: u32,
    /// Largest number of status reads before [`Error::Timeout`].
    pub max_polls: u32,
}

impl Default for PollLimits {
    /// 1 ms between reads, at most 5 s in total. Calibration takes the longest.
    fn default() -> Self {
        Self {
            interval_us: 1_000,
            max_polls: 5_000,
        }
    }
}

/// An XM125 module whose application is not known yet.
#[derive(Debug)]
pub struct Xm125<I2C> {
    /// The bus.
    i2c: I2C,
    /// The 7-bit device address.
    address: u8,
}

impl<I2C: I2c> Xm125<I2C> {
    /// Creates a driver at the default address 0x52 (`I2C_ADDR` pin not connected).
    pub fn new(i2c: I2C) -> Self {
        Self::with_address(i2c, DEFAULT_DEVICE_ADDRESS)
    }

    /// Creates a driver at another address, see [`GND_DEVICE_ADDRESS`] and
    /// [`VIN_DEVICE_ADDRESS`].
    pub fn with_address(i2c: I2C, address: u8) -> Self {
        Self { i2c, address }
    }

    /// Returns the bus.
    pub fn release(self) -> I2C {
        self.i2c
    }

    /// Reads the application that runs on the module.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors and [`Error::UnknownValue`] for an
    /// application ID this crate does not know.
    pub fn application_id(&mut self) -> Result<ApplicationId, Error<I2C::Error>> {
        Ok(self.read_register::<ApplicationIdRegister>()?.0)
    }

    /// Reads the RSS version of the application.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn version(&mut self) -> Result<Version, Error<I2C::Error>> {
        self.read_register::<Version>()
    }

    /// Reads the protocol error flags.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn protocol_status(&mut self) -> Result<ProtocolStatus, Error<I2C::Error>> {
        self.read_register::<ProtocolStatus>()
    }

    /// Checks that the module runs the distance detector and returns its handle.
    ///
    /// # Errors
    ///
    /// Returns [`Error::WrongApplication`] if another application runs, and the errors
    /// of [`Xm125::application_id`].
    pub fn into_distance_detector(mut self) -> Result<DistanceDetector<I2C>, Error<I2C::Error>> {
        self.expect_application(ApplicationId::DistanceDetector)?;
        Ok(DistanceDetector::new(self))
    }

    /// Checks that the module runs the presence detector and returns its handle.
    ///
    /// # Errors
    ///
    /// Returns [`Error::WrongApplication`] if another application runs, and the errors
    /// of [`Xm125::application_id`].
    pub fn into_presence_detector(mut self) -> Result<PresenceDetector<I2C>, Error<I2C::Error>> {
        self.expect_application(ApplicationId::PresenceDetector)?;
        Ok(PresenceDetector::new(self))
    }

    /// Checks that the module runs the breathing reference application and returns its
    /// handle.
    ///
    /// # Errors
    ///
    /// Returns [`Error::WrongApplication`] if another application runs, and the errors
    /// of [`Xm125::application_id`].
    pub fn into_breathing_app(mut self) -> Result<BreathingApp<I2C>, Error<I2C::Error>> {
        self.expect_application(ApplicationId::RefAppBreathing)?;
        Ok(BreathingApp::new(self))
    }

    /// Checks that the module runs the cargo example application and returns its handle.
    ///
    /// # Errors
    ///
    /// Returns [`Error::WrongApplication`] if another application runs, and the errors
    /// of [`Xm125::application_id`].
    pub fn into_cargo_app(mut self) -> Result<CargoApp<I2C>, Error<I2C::Error>> {
        self.expect_application(ApplicationId::ExampleCargo)?;
        Ok(CargoApp::new(self))
    }

    /// Fails with [`Error::WrongApplication`] unless the module runs `expected`.
    fn expect_application(&mut self, expected: ApplicationId) -> Result<(), Error<I2C::Error>> {
        match self.application_id()? {
            id if id == expected => Ok(()),
            other => Err(Error::WrongApplication(other)),
        }
    }

    /// Reads one register.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors and [`Error::UnknownValue`] if the value does
    /// not decode.
    pub fn read_register<R>(&mut self) -> Result<R, Error<I2C::Error>>
    where
        R: ReadableRegister,
        R::Error: Into<Error<I2C::Error>>,
    {
        let mut value = [0];
        self.read_block(R::ADDRESS, &mut value)?;
        R::try_from_bits(value[0]).map_err(Into::into)
    }

    /// Writes one register.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn write_register<R: WritableRegister>(
        &mut self,
        register: R,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_raw(R::ADDRESS, register.to_bits())
    }

    /// Reads `values.len()` consecutive registers from `address` in one transaction.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn read_block(
        &mut self,
        address: u16,
        values: &mut [u32],
    ) -> Result<(), Error<I2C::Error>> {
        /// Registers per transfer. Bounds the stack buffer.
        const CHUNK: usize = 8;

        let mut address = address;
        for chunk in values.chunks_mut(CHUNK) {
            let mut bytes = [0_u8; CHUNK * 4];
            let bytes = &mut bytes[..chunk.len() * 4];
            self.i2c
                .write_read(self.address, &address.to_be_bytes(), bytes)
                .map_err(Error::I2c)?;

            for (value, raw) in chunk.iter_mut().zip(bytes.as_chunks::<4>().0) {
                *value = u32::from_be_bytes(*raw);
            }

            // Chunks are at most 8 registers, so the cast cannot truncate.
            address = address.wrapping_add(u16::try_from(chunk.len()).unwrap_or(u16::MAX));
        }

        Ok(())
    }

    /// Writes one register by address.
    ///
    /// # Errors
    ///
    /// Returns [`Error::I2c`] for bus errors.
    pub fn write_raw(&mut self, address: u16, value: u32) -> Result<(), Error<I2C::Error>> {
        let [a0, a1] = address.to_be_bytes();
        let [d0, d1, d2, d3] = value.to_be_bytes();

        self.i2c
            .write(self.address, &[a0, a1, d0, d1, d2, d3])
            .map_err(Error::I2c)
    }
}
