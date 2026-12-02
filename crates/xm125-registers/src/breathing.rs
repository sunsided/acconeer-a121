//! Registers of the I²C Breathing Reference Application ([`ApplicationId::RefAppBreathing`]).
//!
//! Values that the RSS API takes as floats are scaled by 1000 here: distances are in
//! millimeters, frequencies in millihertz, the breathing rate in whole breaths per minute
//! and the intra detection threshold in milli-units. The breathing rate limits are whole
//! breaths per minute, and the durations are whole seconds.
//!
//! The application runs continuously after [`Command::StartApp`]. It first looks for
//! presence, then finds the distance to the person, then estimates the breathing rate. The
//! result registers show the last state until [`Command::StopApp`].
//!
//! [`ApplicationId::RefAppBreathing`]: crate::common::ApplicationId::RefAppBreathing

use bitfield_struct::bitfield;

use crate::{bitfield_register, enum_register, read_access, value_register, write_access};

/// `0x0003`: Progress and errors of the application. Commands need `busy` cleared and no
/// error.
///
/// The bit layout is the same as in [`crate::presence::DetectorStatus`].
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AppStatus {
    /// RSS register OK.
    #[bits(1, access = RO)]
    pub rss_register_ok: bool,
    /// Configuration create OK.
    #[bits(1, access = RO)]
    pub config_create_ok: bool,
    /// Sensor create OK.
    #[bits(1, access = RO)]
    pub sensor_create_ok: bool,
    /// Sensor calibrate OK.
    #[bits(1, access = RO)]
    pub sensor_calibrate_ok: bool,
    /// Application create OK.
    #[bits(1, access = RO)]
    pub app_create_ok: bool,
    /// Application get buffer size OK.
    #[bits(1, access = RO)]
    pub app_buffer_ok: bool,
    /// Memory allocation of the sensor buffer OK.
    #[bits(1, access = RO)]
    pub sensor_buffer_ok: bool,
    /// Application configuration apply OK.
    #[bits(1, access = RO)]
    pub config_apply_ok: bool,
    /// Reserved.
    #[bits(8)]
    __: u8,
    /// RSS register error.
    #[bits(1, access = RO)]
    pub rss_register_error: bool,
    /// Configuration create error.
    #[bits(1, access = RO)]
    pub config_create_error: bool,
    /// Sensor create error.
    #[bits(1, access = RO)]
    pub sensor_create_error: bool,
    /// Sensor calibrate error.
    #[bits(1, access = RO)]
    pub sensor_calibrate_error: bool,
    /// Application create error.
    #[bits(1, access = RO)]
    pub app_create_error: bool,
    /// Application get buffer size error.
    #[bits(1, access = RO)]
    pub app_buffer_error: bool,
    /// Memory allocation of the sensor buffer failed.
    #[bits(1, access = RO)]
    pub sensor_buffer_error: bool,
    /// Application configuration apply error.
    #[bits(1, access = RO)]
    pub config_apply_error: bool,
    /// Reserved.
    #[bits(4)]
    __: u8,
    /// Application error. The module needs a restart.
    #[bits(1, access = RO)]
    pub app_error: bool,
    /// Reserved.
    #[bits(2)]
    __: u8,
    /// A command runs. Do not write a new command.
    #[bits(1, access = RO)]
    pub busy: bool,
}

impl AppStatus {
    /// Mask of all error bits (16 to 23 and 28).
    pub const ERROR_MASK: u32 = 0x1000_0000 | 0x00ff_0000;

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

bitfield_register!(AppStatus @ 0x0003, read_access);

/// `0x0010`: Summary of the last update of the application.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BreathingResult {
    /// The last update produced a new breathing rate.
    #[bits(1, access = RO)]
    pub result_ready: bool,
    /// An update produced a new breathing rate since the last read of this register. A read
    /// clears it.
    #[bits(1, access = RO)]
    pub result_ready_sticky: bool,
    /// Reserved.
    #[bits(14)]
    __: u16,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    #[bits(16, access = RO)]
    pub temperature: i16,
}

bitfield_register!(BreathingResult @ 0x0010, read_access);

value_register!(
    /// `0x0011`: Breathing rate in whole breaths per minute. 0 while no rate is known.
    ///
    /// The user guide says "a factor 1000 larger"; the module reports plain breaths per
    /// minute (checked on hardware on 2026-12-02).
    BreathingRate: u32 @ 0x0011, read_access
);

enum_register!(
    /// `0x0012`: The step that the application is in.
    AppStateRegister(AppState) @ 0x0012, read_only,
    /// The application starts up.
    Init = 0,
    /// The application sees nobody.
    NoPresence = 1,
    /// The person moves too much for a breathing estimate.
    IntraPresence = 2,
    /// The application finds the distance to the person.
    DetermineDistance = 3,
    /// The application estimates the breathing rate.
    EstimateBreathingRate = 4,
);

value_register!(
    /// `0x0040`: Start of the measured interval, in millimeters. Default 300.
    Start: u32 @ 0x0040, read_access, write_access
);

value_register!(
    /// `0x0041`: End of the measured interval, in millimeters. Default 1500.
    End: u32 @ 0x0041, read_access, write_access
);

value_register!(
    /// `0x0042`: Distance points around the person that the breathing analysis uses.
    /// Default 3.
    NumDistancesToAnalyze: u32 @ 0x0042, read_access, write_access
);

value_register!(
    /// `0x0043`: Time to find the distance to the person, in seconds. Default 5.
    DistanceDeterminationDurationS: u32 @ 0x0043, read_access, write_access
);

value_register!(
    /// `0x0044`: Finds the distance to the person with the presence processor. Default
    /// `true`.
    UsePresenceProcessor: bool @ 0x0044, read_access, write_access
);

value_register!(
    /// `0x0045`: Lowest expected breathing rate, in breaths per minute. Default 6.
    LowestBreathingRate: u32 @ 0x0045, read_access, write_access
);

value_register!(
    /// `0x0046`: Highest expected breathing rate, in breaths per minute. Default 60.
    HighestBreathingRate: u32 @ 0x0046, read_access, write_access
);

value_register!(
    /// `0x0047`: Length of the analysed time series, in seconds. Default 20.
    TimeSeriesLengthS: u32 @ 0x0047, read_access, write_access
);

value_register!(
    /// `0x0048`: Frame rate, in millihertz. Default 10000 (10 Hz).
    FrameRate: u32 @ 0x0048, read_access, write_access
);

value_register!(
    /// `0x0049`: Sweeps in each frame. Default 16.
    SweepsPerFrame: u32 @ 0x0049, read_access, write_access
);

value_register!(
    /// `0x004A`: Hardware accelerated average samples (HWAAS) per point. Default 32.
    Hwaas: u32 @ 0x004a, read_access, write_access
);

enum_register!(
    /// `0x004B`: Profile of the measurement. Default [`Profile::Profile3`].
    ProfileRegister(Profile) @ 0x004b, read_write,
    /// Profile 1.
    Profile1 = 1,
    /// Profile 2.
    Profile2 = 2,
    /// Profile 3.
    Profile3 = 3,
    /// Profile 4.
    Profile4 = 4,
    /// Profile 5.
    Profile5 = 5,
);

value_register!(
    /// `0x004C`: Detection threshold for fast motion inside a frame, in milli-units. Above
    /// it, the application reports [`AppState::IntraPresence`]. Default 6000.
    IntraDetectionThreshold: u32 @ 0x004c, read_access, write_access
);

enum_register!(
    /// `0x0100`: Starts a command. The `busy` bit of [`AppStatus`] is set until it ends.
    CommandRegister(Command) @ 0x0100, write_only,
    /// Applies the configuration.
    ApplyConfiguration = 1,
    /// Starts the application. It then measures frames at the configured frame rate.
    StartApp = 2,
    /// Stops the application.
    StopApp = 3,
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
        assert_eq!(AppStatus::ADDRESS, 0x0003);
        assert_eq!(BreathingResult::ADDRESS, 0x0010);
        assert_eq!(BreathingRate::ADDRESS, 0x0011);
        assert_eq!(AppStateRegister::ADDRESS, 0x0012);
        assert_eq!(Start::ADDRESS, 0x0040);
        assert_eq!(TimeSeriesLengthS::ADDRESS, 0x0047);
        assert_eq!(IntraDetectionThreshold::ADDRESS, 0x004c);
        assert_eq!(CommandRegister::ADDRESS, 0x0100);
    }

    #[test]
    fn status_and_result_fields() {
        assert!(AppStatus::from_bits(AppStatus::ALL_OK_MASK).is_configured());
        assert!(
            !AppStatus::from_bits(1 << 7).is_configured(),
            "apply OK only"
        );
        assert!(AppStatus::from_bits(1 << 28).app_error());
        assert!(AppStatus::from_bits(1 << 28).has_error());
        assert!(AppStatus::from_bits(1 << 31).busy());

        let result = BreathingResult::from_bits(0xffe7_0003);
        assert!(result.result_ready());
        assert!(result.result_ready_sticky());
        assert_eq!(result.temperature(), -25);
    }

    #[test]
    fn enums() {
        assert_eq!(
            AppStateRegister::try_from_bits(4).map(|r| r.0),
            Ok(AppState::EstimateBreathingRate)
        );
        assert_eq!(
            AppStateRegister::try_from_bits(5),
            Err(crate::UnknownValue(5))
        );
        assert_eq!(CommandRegister(Command::StartApp).to_bits(), 2);
        assert_eq!(ProfileRegister(Profile::Profile3).to_bits(), 3);
    }
}
