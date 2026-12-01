//! Registers of the I²C Cargo Example Application ([`ApplicationId::ExampleCargo`]).
//!
//! The application measures on command only: [`Command::MeasureUtilizationLevel`] does one
//! fill level measurement, and [`Command::MeasurePresence`] does one presence burst of
//! about 5 s. Each command enables its kind of measurement only if the configuration
//! activated it.
//!
//! Values that the RSS API takes as floats are scaled by 1000 here: frequencies are in
//! millihertz, and signal quality, sensitivity and thresholds are milli-units.
//!
//! This map differs from the other applications: the status is at `0x0004`, the busy bit is
//! bit 18 and the command register is at `0x0030`. The user guide does not give power-up
//! values for the configuration registers.
//!
//! [`ApplicationId::ExampleCargo`]: crate::common::ApplicationId::ExampleCargo

use bitfield_struct::bitfield;

use crate::{bitfield_register, enum_register, read_access, value_register, write_access};

value_register!(
    /// `0x0003`: Frame rate that the presence burst achieves, in millihertz.
    ActualPresenceUpdateRate: u32 @ 0x0003, read_access
);

/// `0x0004`: Progress and errors of the application. Commands need `busy` cleared and no
/// error.
///
/// The bit layout is not the same as in the other applications.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ApplicationStatus {
    /// RSS register OK.
    #[bits(1, access = RO)]
    pub rss_register_ok: bool,
    /// Sensor create OK.
    #[bits(1, access = RO)]
    pub sensor_create_ok: bool,
    /// Sensor calibrate OK.
    #[bits(1, access = RO)]
    pub sensor_calibrate_ok: bool,
    /// Cargo create OK.
    #[bits(1, access = RO)]
    pub cargo_create_ok: bool,
    /// Cargo calibrate OK.
    #[bits(1, access = RO)]
    pub cargo_calibrate_ok: bool,
    /// Memory allocation of the sensor buffer OK.
    #[bits(1, access = RO)]
    pub sensor_buffer_ok: bool,
    /// Memory allocation of the cargo buffer OK.
    #[bits(1, access = RO)]
    pub cargo_buffer_ok: bool,
    /// Configuration apply OK.
    #[bits(1, access = RO)]
    pub config_apply_ok: bool,
    /// RSS register error.
    #[bits(1, access = RO)]
    pub rss_register_error: bool,
    /// Reserved. The cargo map has no configuration create step, so no bit 9.
    #[bits(1)]
    __: bool,
    /// Sensor create error.
    #[bits(1, access = RO)]
    pub sensor_create_error: bool,
    /// Sensor calibrate error.
    #[bits(1, access = RO)]
    pub sensor_calibrate_error: bool,
    /// Cargo create error.
    #[bits(1, access = RO)]
    pub cargo_create_error: bool,
    /// Cargo calibrate error.
    #[bits(1, access = RO)]
    pub cargo_calibrate_error: bool,
    /// Memory allocation of the sensor buffer failed.
    #[bits(1, access = RO)]
    pub sensor_buffer_error: bool,
    /// Memory allocation of the cargo buffer failed.
    #[bits(1, access = RO)]
    pub cargo_buffer_error: bool,
    /// Configuration apply error.
    #[bits(1, access = RO)]
    pub config_apply_error: bool,
    /// Application error. The module needs a restart.
    #[bits(1, access = RO)]
    pub application_error: bool,
    /// A command runs. Do not write a new command.
    #[bits(1, access = RO)]
    pub busy: bool,
    /// Reserved.
    #[bits(13)]
    __: u16,
}

impl ApplicationStatus {
    /// Mask of all error bits (8 and 10 to 17).
    pub const ERROR_MASK: u32 = 0x0003_fd00;

    /// Mask of all OK bits after a successful configuration (0 to 7).
    pub const ALL_OK_MASK: u32 = 0x0000_00ff;

    /// Returns `true` if any error bit is set.
    #[must_use]
    pub const fn has_error(&self) -> bool {
        self.into_bits() & Self::ERROR_MASK != 0
    }

    /// Returns `true` if all setup steps succeeded (all OK bits set) and no error is set.
    ///
    /// The setup example of the user guide accepts a configuration only with all eight OK
    /// bits, so `CONFIG_APPLY_OK` alone is not enough.
    #[must_use]
    pub const fn is_configured(&self) -> bool {
        self.into_bits() & Self::ALL_OK_MASK == Self::ALL_OK_MASK && !self.has_error()
    }
}

bitfield_register!(ApplicationStatus @ 0x0004, read_access);

enum_register!(
    /// `0x0010`: Size of the container, which sets the length of the fill level scale.
    ContainerSizeRegister(ContainerSize) @ 0x0010, read_write,
    /// A 10 ft container.
    Feet10 = 10,
    /// A 20 ft container.
    Feet20 = 20,
    /// A 40 ft container.
    Feet40 = 40,
);

value_register!(
    /// `0x0011`: Enables the fill level measurement. Without it,
    /// [`Command::MeasureUtilizationLevel`] does not succeed.
    ActivateUtilizationLevel: bool @ 0x0011, read_access, write_access
);

value_register!(
    /// `0x0012`: Signal quality of the fill level measurement, in milli-dB. Has the meaning
    /// of the distance detector's signal quality.
    UtilizationSignalQuality: u32 @ 0x0012, read_access, write_access
);

value_register!(
    /// `0x0013`: Threshold sensitivity of the fill level measurement, in milli-units. Has
    /// the meaning of the distance detector's threshold sensitivity.
    UtilizationThresholdSensitivity: u32 @ 0x0013, read_access, write_access
);

value_register!(
    /// `0x0014`: Enables the presence burst. Without it, [`Command::MeasurePresence`] does
    /// not succeed. Off unless written.
    ActivatePresence: bool @ 0x0014, read_access, write_access
);

value_register!(
    /// `0x0015`: Frame rate of the presence burst, in millihertz.
    PresenceUpdateRate: u32 @ 0x0015, read_access, write_access
);

value_register!(
    /// `0x0016`: Sweeps in each presence frame.
    PresenceSweepsPerFrame: u32 @ 0x0016, read_access, write_access
);

value_register!(
    /// `0x0017`: Signal quality of the presence burst, in milli-dB.
    PresenceSignalQuality: u32 @ 0x0017, read_access, write_access
);

value_register!(
    /// `0x0018`: Detection threshold for slow motion between frames, in milli-units.
    PresenceInterDetectionThreshold: u32 @ 0x0018, read_access, write_access
);

value_register!(
    /// `0x0019`: Detection threshold for fast motion inside a frame, in milli-units.
    PresenceIntraDetectionThreshold: u32 @ 0x0019, read_access, write_access
);

/// `0x0020`: Validity of the last results, and the sensor temperature.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResultHeader {
    /// Sensor temperature in degrees Celsius during the last measurement. Relative accuracy
    /// only.
    #[bits(16, access = RO)]
    pub temperature: i16,
    /// Reserved.
    #[bits(1)]
    __: bool,
    /// The fill level registers (`0x0021` to `0x0023`) hold a valid result.
    #[bits(1, access = RO)]
    pub utilization_level_valid: bool,
    /// The presence registers (`0x0024` to `0x0026`) hold a valid result.
    #[bits(1, access = RO)]
    pub presence_valid: bool,
    /// Reserved.
    #[bits(13)]
    __: u16,
}

bitfield_register!(ResultHeader @ 0x0020, read_access);

value_register!(
    /// `0x0021`: Distance from the sensor to the detected cargo, in millimeters.
    UtilizationDistance: u32 @ 0x0021, read_access
);

value_register!(
    /// `0x0022`: Fill level, in millimeters: the distance from the detected cargo to the
    /// back of the container.
    UtilizationLevelMm: u32 @ 0x0022, read_access
);

value_register!(
    /// `0x0023`: Fill level, in percent of the container length.
    UtilizationLevelPercent: u32 @ 0x0023, read_access
);

value_register!(
    /// `0x0024`: The last presence burst detected presence.
    PresenceDetected: bool @ 0x0024, read_access
);

value_register!(
    /// `0x0025`: Largest slow motion score of the last presence burst, in milli-units.
    MaxInterPresenceScore: u32 @ 0x0025, read_access
);

value_register!(
    /// `0x0026`: Largest fast motion score of the last presence burst, in milli-units.
    MaxIntraPresenceScore: u32 @ 0x0026, read_access
);

enum_register!(
    /// `0x0030`: Starts a command. The `busy` bit of [`ApplicationStatus`] is set until it
    /// ends.
    CommandRegister(Command) @ 0x0030, write_only,
    /// Applies the configuration.
    ApplyConfiguration = 1,
    /// Measures the fill level once.
    MeasureUtilizationLevel = 4,
    /// Runs one presence burst of about 5 s.
    MeasurePresence = 5,
    /// Debug: enables logs on the debug UART.
    EnableUartLogs = 32,
    /// Debug: disables logs on the debug UART.
    DisableUartLogs = 33,
    /// Debug: prints the configuration on the debug UART.
    LogConfiguration = 34,
    /// Restarts the module. Needed before a new configuration.
    ResetModule = crate::common::RESET_MODULE_COMMAND,
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;

    #[test]
    fn addresses_match_the_user_guide() {
        assert_eq!(ActualPresenceUpdateRate::ADDRESS, 0x0003);
        assert_eq!(ApplicationStatus::ADDRESS, 0x0004);
        assert_eq!(ContainerSizeRegister::ADDRESS, 0x0010);
        assert_eq!(PresenceIntraDetectionThreshold::ADDRESS, 0x0019);
        assert_eq!(ResultHeader::ADDRESS, 0x0020);
        assert_eq!(MaxIntraPresenceScore::ADDRESS, 0x0026);
        assert_eq!(CommandRegister::ADDRESS, 0x0030);
    }

    #[test]
    fn status_fields() {
        let status = ApplicationStatus::from_bits(ApplicationStatus::ALL_OK_MASK);
        assert!(status.is_configured());
        assert!(
            !ApplicationStatus::from_bits(0xfe).is_configured(),
            "RSS register OK missing"
        );
        assert!(status.cargo_calibrate_ok());
        assert!(ApplicationStatus::from_bits(1 << 8).rss_register_error());
        assert!(ApplicationStatus::from_bits(1 << 17).application_error());
        assert!(ApplicationStatus::from_bits(1 << 17).has_error());
        assert!(!ApplicationStatus::from_bits(1 << 9).has_error());
        assert!(ApplicationStatus::from_bits(1 << 18).busy());
    }

    #[test]
    fn result_header_fields() {
        let header = ResultHeader::from_bits(0x0006_ffe7);
        assert_eq!(header.temperature(), -25);
        assert!(header.utilization_level_valid());
        assert!(header.presence_valid());
    }

    #[test]
    fn enums() {
        assert_eq!(
            ContainerSizeRegister::try_from_bits(40).map(|r| r.0),
            Ok(ContainerSize::Feet40)
        );
        assert_eq!(
            ContainerSizeRegister::try_from_bits(30),
            Err(crate::UnknownValue(30))
        );
        assert_eq!(CommandRegister(Command::MeasurePresence).to_bits(), 5);
    }
}
