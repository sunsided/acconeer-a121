//! The Exploration Server protocol of the XM125 firmware, without hardware access.
//!
//! [`command`] decodes the command lines of the host, and [`response`] encodes the
//! answers. The firmware binary (`main.rs`) connects them to the UART and the sensor.
//! This library is `no_std` and has no target code, so its tests run on the host.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod command;
pub mod decimal;
pub mod response;

#[cfg(test)]
mod round_trip;
