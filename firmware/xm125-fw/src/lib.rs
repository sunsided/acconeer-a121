//! The Exploration Server protocol of the XM125 firmware, without hardware access.
//!
//! [`command`] decodes the command lines of the host, [`response`] encodes the
//! answers, and [`log`] encodes and buffers the log messages to the host. The firmware binary (`main.rs`) connects them to the UART and the sensor.
//! This library is `no_std` and has no target code, so its tests run on the host.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod command;
pub mod decimal;
pub mod log;
pub mod response;

#[cfg(test)]
mod round_trip;
