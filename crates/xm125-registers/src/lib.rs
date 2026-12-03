//! # Acconeer XM125 I²C application registers
//!
//! A typed map of the registers that the Acconeer I²C applications expose on the XM125
//! module, built on [`hardware-registers`](https://crates.io/crates/hardware-registers).
//!
//! The XM125 runs one application at a time. Each application has its own register map,
//! but all share the registers in [`common`]: read [`common::ApplicationIdRegister`] to find
//! out which map applies.
//!
//! - [`common`]: version, protocol status, measure counter and application ID.
//! - [`distance`]: the I²C Distance Detector application.
//! - [`presence`]: the I²C Presence Detector application.
//! - [`breathing`]: the I²C Breathing Reference Application.
//! - [`cargo`]: the I²C Cargo Example Application. Its status and command registers are
//!   at other addresses than in the other applications.
//!
//! ## Wire format
//!
//! Register addresses are 16 bits and register values 32 bits, both big endian. A write
//! sends two address bytes and four data bytes; a read writes two address bytes and reads
//! four data bytes. Longer transfers auto-increment the address by one per four bytes.
//!
//! The register maps follow the XM125 I²C user guides of the Distance Detector, the Presence
//! Detector, the Breathing Reference Application and the Cargo Example Application by
//! Acconeer AB.
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(docsrs, feature(doc_cfg))]

pub mod breathing;
pub mod cargo;
pub mod common;
pub mod distance;
pub mod presence;
#[cfg(kani)]
mod verification;

/// Re-exports of the `hardware-registers` items that the register types implement.
pub mod prelude {
    pub use crate::{ReadableRegister, Register, WritableRegister};
    pub use hardware_registers::i2c::{DeviceAddress7, I2CRegister, RegisterAddress16};
    pub use hardware_registers::sizes::R4;
    pub use hardware_registers::{
        FromBits, HardwareRegister, ToBits, TryFromBits, WritableHardwareRegister,
    };
}

/// I²C address with the `I2C_ADDR` pin not connected (default).
pub const DEFAULT_DEVICE_ADDRESS: u8 = 0x52;

/// I²C address with the `I2C_ADDR` pin connected to GND.
pub const GND_DEVICE_ADDRESS: u8 = 0x51;

/// I²C address with the `I2C_ADDR` pin connected to VIN.
pub const VIN_DEVICE_ADDRESS: u8 = 0x53;

/// A 32-bit XM125 register at a 16-bit address.
pub trait Register:
    prelude::I2CRegister<prelude::DeviceAddress7, prelude::RegisterAddress16, prelude::R4>
    + hardware_registers::Register<prelude::RegisterAddress16, prelude::R4, Backing = u32>
    + Copy
{
    /// The register address as a plain number.
    const ADDRESS: u16;
}

/// A register the host can read.
pub trait ReadableRegister: Register + prelude::TryFromBits<u32> {}

/// A register the host can write.
pub trait WritableRegister: Register + prelude::ToBits<Target = u32> {}

/// A register value that does not match any documented value.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UnknownValue(pub u32);

impl core::fmt::Display for UnknownValue {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "unknown register value {:#010x}", self.0)
    }
}

impl core::error::Error for UnknownValue {}

/// Implements the address traits for a register type.
macro_rules! register {
    ($type:ident, $addr:expr) => {
        impl $crate::prelude::HardwareRegister<$crate::prelude::R4> for $type {}

        impl hardware_registers::Register<$crate::prelude::RegisterAddress16, $crate::prelude::R4>
            for $type
        {
            type Backing = u32;

            const REGISTER_ADDRESS: $crate::prelude::RegisterAddress16 =
                $crate::prelude::RegisterAddress16::new($addr);
        }

        impl
            $crate::prelude::I2CRegister<
                $crate::prelude::DeviceAddress7,
                $crate::prelude::RegisterAddress16,
                $crate::prelude::R4,
            > for $type
        {
            const DEFAULT_DEVICE_ADDRESS: $crate::prelude::DeviceAddress7 =
                $crate::prelude::DeviceAddress7::new($crate::DEFAULT_DEVICE_ADDRESS);
        }

        impl $crate::Register for $type {
            const ADDRESS: u16 = $addr;
        }
    };
}

/// Implements reading for a type with an infallible `From<u32>`.
macro_rules! read_access {
    ($type:ident) => {
        impl $crate::prelude::FromBits<u32> for $type {
            #[inline]
            fn from_bits_ref(value: &u32) -> Self {
                Self::from(*value)
            }
        }

        impl $crate::ReadableRegister for $type {}
    };
}

/// Implements writing for a type with `From<Self> for u32`.
macro_rules! write_access {
    ($type:ident) => {
        impl $crate::prelude::ToBits for $type {
            type Target = u32;

            #[inline]
            fn to_bits(&self) -> u32 {
                u32::from(*self)
            }
        }

        impl $crate::prelude::WritableHardwareRegister<$crate::prelude::R4> for $type {}
        impl $crate::WritableRegister for $type {}
    };
}

/// Declares a register that holds one number: `u32`, `i32` or `bool`.
macro_rules! value_register {
    ($(#[$meta:meta])* $type:ident: u32 @ $addr:expr, $($access:ident),+) => {
        $(#[$meta])*
        #[derive(Debug, Copy, Clone, PartialEq, Eq, Default)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $type(pub u32);

        impl From<u32> for $type {
            fn from(value: u32) -> Self {
                Self(value)
            }
        }

        impl From<$type> for u32 {
            fn from(value: $type) -> Self {
                value.0
            }
        }

        $crate::register!($type, $addr);
        $($access!($type);)+
    };
    ($(#[$meta:meta])* $type:ident: i32 @ $addr:expr, $($access:ident),+) => {
        $(#[$meta])*
        #[derive(Debug, Copy, Clone, PartialEq, Eq, Default)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $type(pub i32);

        impl From<u32> for $type {
            fn from(value: u32) -> Self {
                Self(value.cast_signed())
            }
        }

        impl From<$type> for u32 {
            fn from(value: $type) -> Self {
                value.0.cast_unsigned()
            }
        }

        $crate::register!($type, $addr);
        $($access!($type);)+
    };
    ($(#[$meta:meta])* $type:ident: bool @ $addr:expr, $($access:ident),+) => {
        $(#[$meta])*
        #[derive(Debug, Copy, Clone, PartialEq, Eq, Default)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $type(pub bool);

        impl From<u32> for $type {
            fn from(value: u32) -> Self {
                Self(value != 0)
            }
        }

        impl From<$type> for u32 {
            fn from(value: $type) -> Self {
                u32::from(value.0)
            }
        }

        $crate::register!($type, $addr);
        $($access!($type);)+
    };
}

/// Declares an enum register type: a `#[repr(u32)]` enum plus its register wrapper.
///
/// Reading fails with [`UnknownValue`] for values outside the enum.
macro_rules! enum_register {
    (
        $(#[$meta:meta])* $register:ident($enum:ident) @ $addr:expr, $writable:tt,
        $($(#[$vmeta:meta])* $variant:ident = $value:expr),+ $(,)?
    ) => {
        #[doc = concat!("Values of [`", stringify!($register), "`].")]
        #[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        #[repr(u32)]
        pub enum $enum {
            $($(#[$vmeta])* $variant = $value,)+
        }

        impl TryFrom<u32> for $enum {
            type Error = $crate::UnknownValue;

            fn try_from(value: u32) -> Result<Self, Self::Error> {
                match value {
                    $(v if v == ($value) => Ok(Self::$variant),)+
                    other => Err($crate::UnknownValue(other)),
                }
            }
        }

        impl From<$enum> for u32 {
            fn from(value: $enum) -> Self {
                value as u32
            }
        }

        $(#[$meta])*
        #[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $register(pub $enum);

        impl From<$enum> for $register {
            fn from(value: $enum) -> Self {
                Self(value)
            }
        }

        impl From<$register> for u32 {
            fn from(value: $register) -> Self {
                u32::from(value.0)
            }
        }

        $crate::register!($register, $addr);
        $crate::enum_register!(@access $register, $enum, $writable);
    };
    (@access $register:ident, $enum:ident, read_write) => {
        $crate::enum_register!(@read $register, $enum);
        $crate::write_access!($register);
    };
    (@access $register:ident, $enum:ident, read_only) => {
        $crate::enum_register!(@read $register, $enum);
    };
    (@access $register:ident, $enum:ident, write_only) => {
        $crate::write_access!($register);
    };
    (@read $register:ident, $enum:ident) => {
        impl $crate::prelude::TryFromBits<u32> for $register {
            type Error = $crate::UnknownValue;

            fn try_from_bits_ref(value: &u32) -> Result<Self, Self::Error> {
                $enum::try_from(*value).map(Self)
            }
        }

        impl $crate::ReadableRegister for $register {}
    };
}

/// Implements the register traits for a `bitfield-struct` type over `u32`.
macro_rules! bitfield_register {
    ($type:ident @ $addr:expr, $($access:ident),+) => {
        $crate::register!($type, $addr);
        $($access!($type);)+
    };
}

pub(crate) use {
    bitfield_register, enum_register, read_access, register, value_register, write_access,
};
