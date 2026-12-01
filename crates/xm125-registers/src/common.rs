//! Registers that every XM125 I²C application has.

use bitfield_struct::bitfield;

use crate::{bitfield_register, enum_register, read_access, value_register};

/// Value of a `Command` register that restarts the module in every application.
///
/// It is the ASCII text `RST!` read as a big-endian number.
pub const RESET_MODULE_COMMAND: u32 = 0x5253_5421;

/// `0x0000`: Version of the RSS (radar system software) inside the application.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Version {
    /// Patch version.
    #[bits(8, access = RO)]
    pub patch: u8,
    /// Minor version.
    #[bits(8, access = RO)]
    pub minor: u8,
    /// Major version.
    #[bits(16, access = RO)]
    pub major: u16,
}

bitfield_register!(Version @ 0x0000, read_access);

/// `0x0001`: Errors of the register protocol itself. The bits stay set until a reset.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ProtocolStatus {
    /// The protocol state machine got an unexpected transfer.
    #[bits(1, access = RO)]
    pub protocol_state_error: bool,
    /// A transfer had a length that is not 2 + 4·n bytes.
    #[bits(1, access = RO)]
    pub packet_length_error: bool,
    /// A transfer named an address with no register.
    #[bits(1, access = RO)]
    pub address_error: bool,
    /// A register write failed.
    #[bits(1, access = RO)]
    pub write_failed: bool,
    /// The host wrote to a read-only register.
    #[bits(1, access = RO)]
    pub write_to_read_only: bool,
    /// Reserved.
    #[bits(27)]
    __: u32,
}

impl ProtocolStatus {
    /// Returns `true` if any error bit is set.
    #[must_use]
    pub const fn has_error(&self) -> bool {
        self.into_bits() & 0x1f != 0
    }
}

bitfield_register!(ProtocolStatus @ 0x0001, read_access);

value_register!(
    /// `0x0002`: Number of measurements since the module started.
    MeasureCounter: u32 @ 0x0002, read_access
);

enum_register!(
    /// `0xFFFF`: The application that runs on the module, and so the register map.
    ApplicationIdRegister(ApplicationId) @ 0xFFFF, read_only,
    /// I²C Distance Detector, see [`crate::distance`].
    DistanceDetector = 1,
    /// I²C Presence Detector, see [`crate::presence`].
    PresenceDetector = 2,
    /// I²C Breathing Reference Application, see [`crate::breathing`].
    RefAppBreathing = 3,
    /// I²C Cargo Example Application, see [`crate::cargo`].
    ExampleCargo = 4,
    /// I²C Door Open Detection Example Application.
    ExampleDoorOpenDetection = 5,
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;

    #[test]
    fn version_fields() {
        let version = Version::from_bits(0x0001_0e00);
        assert_eq!(
            (version.major(), version.minor(), version.patch()),
            (1, 14, 0)
        );
    }

    #[test]
    fn application_id() {
        let id = ApplicationIdRegister::try_from_bits(1).unwrap();
        assert_eq!(id.0, ApplicationId::DistanceDetector);
        assert_eq!(
            ApplicationIdRegister::try_from_bits(9),
            Err(crate::UnknownValue(9))
        );
        assert_eq!(ApplicationIdRegister::ADDRESS, 0xffff);
    }

    #[test]
    fn reset_command_is_rst() {
        assert_eq!(RESET_MODULE_COMMAND, 1_381_192_737);
        assert_eq!(&RESET_MODULE_COMMAND.to_be_bytes(), b"RST!");
    }
}
