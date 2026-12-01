//! Registers of the I²C Presence Detector application ([`ApplicationId::PresenceDetector`]).
//!
//! Values that the RSS API takes as floats are scaled by 1000 here: distances are in
//! millimeters, frequencies in millihertz, time constants in milliseconds, and scores,
//! thresholds and signal quality are milli-units.
//!
//! The detector runs continuously after [`Command::StartDetector`]. The result registers
//! show the last frame until [`Command::StopDetector`].
//!
//! [`ApplicationId::PresenceDetector`]: crate::common::ApplicationId::PresenceDetector

use bitfield_struct::bitfield;

use crate::{bitfield_register, enum_register, read_access, value_register, write_access};

/// `0x0003`: Progress and errors of the detector. Commands need `busy` cleared and no error.
///
/// The bit layout is not the same as in [`crate::distance::DetectorStatus`].
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DetectorStatus {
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
    /// Detector create OK.
    #[bits(1, access = RO)]
    pub detector_create_ok: bool,
    /// Detector get buffer size OK.
    #[bits(1, access = RO)]
    pub detector_buffer_ok: bool,
    /// Memory allocation of the sensor buffer OK.
    #[bits(1, access = RO)]
    pub sensor_buffer_ok: bool,
    /// Detector configuration apply OK.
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
    /// Detector create error.
    #[bits(1, access = RO)]
    pub detector_create_error: bool,
    /// Detector get buffer size error.
    #[bits(1, access = RO)]
    pub detector_buffer_error: bool,
    /// Memory allocation of the sensor buffer failed.
    #[bits(1, access = RO)]
    pub sensor_buffer_error: bool,
    /// Detector configuration apply error.
    #[bits(1, access = RO)]
    pub config_apply_error: bool,
    /// Reserved.
    #[bits(4)]
    __: u8,
    /// Detector error. The module needs a restart.
    #[bits(1, access = RO)]
    pub detector_error: bool,
    /// Reserved.
    #[bits(2)]
    __: u8,
    /// A command runs. Do not write a new command.
    #[bits(1, access = RO)]
    pub busy: bool,
}

impl DetectorStatus {
    /// Mask of all error bits (16 to 23 and 28).
    pub const ERROR_MASK: u32 = 0x1000_0000 | 0x00ff_0000;

    /// Mask of all OK bits after a successful configuration (0 to 7).
    pub const ALL_OK_MASK: u32 = 0x0000_00ff;

    /// Returns `true` if any error bit is set.
    #[must_use]
    pub const fn has_error(&self) -> bool {
        self.into_bits() & Self::ERROR_MASK != 0
    }

    /// Returns `true` if the configuration was applied and no error is set.
    #[must_use]
    pub const fn is_configured(&self) -> bool {
        self.config_apply_ok() && !self.has_error()
    }
}

bitfield_register!(DetectorStatus @ 0x0003, read_access);

/// `0x0010`: Summary of the last frame.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PresenceResult {
    /// The last frame detected presence.
    #[bits(1, access = RO)]
    pub presence_detected: bool,
    /// A frame detected presence since the last read of this register. A read clears it.
    #[bits(1, access = RO)]
    pub presence_detected_sticky: bool,
    /// Reserved.
    #[bits(13)]
    __: u16,
    /// The detector failed. Restart the module.
    #[bits(1, access = RO)]
    pub detector_error: bool,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    #[bits(16, access = RO)]
    pub temperature: i16,
}

bitfield_register!(PresenceResult @ 0x0010, read_access);

value_register!(
    /// `0x0011`: Distance to the detected presence, in millimeters.
    PresenceDistance: u32 @ 0x0011, read_access
);

value_register!(
    /// `0x0012`: Amount of fast motion (inside a frame), in milli-units. Compare it with
    /// [`IntraDetectionThreshold`].
    IntraPresenceScore: u32 @ 0x0012, read_access
);

value_register!(
    /// `0x0013`: Amount of slow motion (between frames), in milli-units. Compare it with
    /// [`InterDetectionThreshold`].
    InterPresenceScore: u32 @ 0x0013, read_access
);

value_register!(
    /// `0x0020`: Frame rate that the detector achieves, in millihertz.
    PresenceActualFrameRate: u32 @ 0x0020, read_access
);

value_register!(
    /// `0x0040`: Sweeps in each frame. Default 16.
    SweepsPerFrame: u32 @ 0x0040, read_access, write_access
);

value_register!(
    /// `0x0041`: Seconds that the inter-frame score must fall before it falls faster,
    /// 0 to 30. 0 disables the timeout. Default 3.
    InterFramePresenceTimeout: u32 @ 0x0041, read_access, write_access
);

value_register!(
    /// `0x0043`: Enables the detection of fast motion inside a frame. Default `true`.
    IntraDetectionEnabled: bool @ 0x0043, read_access, write_access
);

value_register!(
    /// `0x0044`: Enables the detection of slow motion between frames. Default `true`.
    InterDetectionEnabled: bool @ 0x0044, read_access, write_access
);

value_register!(
    /// `0x0045`: Frame rate, in millihertz. Default 12000 (12 Hz).
    FrameRate: u32 @ 0x0045, read_access, write_access
);

value_register!(
    /// `0x0046`: Detection threshold for fast motion, in milli-units. Default 1300.
    IntraDetectionThreshold: u32 @ 0x0046, read_access, write_access
);

value_register!(
    /// `0x0047`: Detection threshold for slow motion, in milli-units. Default 1000.
    InterDetectionThreshold: u32 @ 0x0047, read_access, write_access
);

value_register!(
    /// `0x0048`: Time constant of the low pass filter on the deviation between the fast and
    /// slow inter-frame filters, in milliseconds. Default 500.
    InterFrameDeviationTimeConst: u32 @ 0x0048, read_access, write_access
);

value_register!(
    /// `0x0049`: Cutoff of the fast inter-frame low pass filter, in millihertz. Default 6000.
    InterFrameFastCutoff: u32 @ 0x0049, read_access, write_access
);

value_register!(
    /// `0x004A`: Cutoff of the slow inter-frame low pass filter, in millihertz. Default 200.
    InterFrameSlowCutoff: u32 @ 0x004a, read_access, write_access
);

value_register!(
    /// `0x004B`: Time constant of the filter along the distance in the intra-frame part, in
    /// milliseconds. Default 150.
    IntraFrameTimeConst: u32 @ 0x004b, read_access, write_access
);

value_register!(
    /// `0x004C`: Time constant of the intra-frame output filter, in milliseconds.
    /// Default 300.
    IntraOutputTimeConst: u32 @ 0x004c, read_access, write_access
);

value_register!(
    /// `0x004D`: Time constant of the inter-frame output filter, in milliseconds.
    /// Default 2000.
    InterOutputTimeConst: u32 @ 0x004d, read_access, write_access
);

value_register!(
    /// `0x004E`: Selects the profile from the start of the interval. When `false`, the
    /// detector uses [`ManualProfileRegister`]. Default `true`.
    AutoProfileEnabled: bool @ 0x004e, read_access, write_access
);

value_register!(
    /// `0x004F`: Selects the step length from the profile. When `false`, the detector uses
    /// [`ManualStepLength`]. Default `true`.
    AutoStepLengthEnabled: bool @ 0x004f, read_access, write_access
);

enum_register!(
    /// `0x0050`: Profile for a disabled [`AutoProfileEnabled`]. Default
    /// [`ManualProfile::Profile4`].
    ManualProfileRegister(ManualProfile) @ 0x0050, read_write,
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
    /// `0x0051`: Step length between two points, in base points, for a disabled
    /// [`AutoStepLengthEnabled`]. Default 72.
    ManualStepLength: u32 @ 0x0051, read_access, write_access
);

value_register!(
    /// `0x0052`: Start of the measured interval, in millimeters. Default 300.
    Start: u32 @ 0x0052, read_access, write_access
);

value_register!(
    /// `0x0053`: End of the measured interval, in millimeters. Default 2500.
    End: u32 @ 0x0053, read_access, write_access
);

value_register!(
    /// `0x0054`: Clears the presence filters when the detector starts. Default `true`.
    ResetFiltersOnPrepare: bool @ 0x0054, read_access, write_access
);

value_register!(
    /// `0x0055`: Hardware accelerated average samples (HWAAS) per point. Default 32.
    Hwaas: u32 @ 0x0055, read_access, write_access
);

value_register!(
    /// `0x0056`: Splits the interval into subsweeps with their own settings. Default `true`.
    AutomaticSubsweeps: bool @ 0x0056, read_access, write_access
);

value_register!(
    /// `0x0057`: Signal quality in milli-dB, used with automatic subsweeps. Default 15000.
    SignalQuality: i32 @ 0x0057, read_access, write_access
);

value_register!(
    /// `0x0080`: Drives `MISC_GPIO0` high while presence is detected, low otherwise.
    /// Default `false`.
    DetectionOnGpio: bool @ 0x0080, read_access, write_access
);

enum_register!(
    /// `0x0100`: Starts a command. The `busy` bit of [`DetectorStatus`] is set until it ends.
    CommandRegister(Command) @ 0x0100, write_only,
    /// Applies the configuration.
    ApplyConfiguration = 1,
    /// Starts the detector. It then measures frames at the configured frame rate.
    StartDetector = 2,
    /// Stops the detector.
    StopDetector = 3,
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
        assert_eq!(DetectorStatus::ADDRESS, 0x0003);
        assert_eq!(PresenceResult::ADDRESS, 0x0010);
        assert_eq!(InterPresenceScore::ADDRESS, 0x0013);
        assert_eq!(PresenceActualFrameRate::ADDRESS, 0x0020);
        assert_eq!(SweepsPerFrame::ADDRESS, 0x0040);
        assert_eq!(IntraDetectionEnabled::ADDRESS, 0x0043);
        assert_eq!(SignalQuality::ADDRESS, 0x0057);
        assert_eq!(DetectionOnGpio::ADDRESS, 0x0080);
        assert_eq!(CommandRegister::ADDRESS, 0x0100);
    }

    #[test]
    fn detector_status_masks() {
        let configured = DetectorStatus::from_bits(DetectorStatus::ALL_OK_MASK);
        assert!(configured.is_configured());
        assert!(configured.sensor_calibrate_ok());

        let failed = DetectorStatus::from_bits(0xff | 1 << 23);
        assert!(failed.config_apply_error());
        assert!(failed.has_error());
        assert!(!failed.is_configured());
        assert!(DetectorStatus::from_bits(1 << 28).detector_error());
        assert!(DetectorStatus::from_bits(1 << 31).busy());
    }

    #[test]
    fn presence_result_fields() {
        let result = PresenceResult::from_bits(0xffe7_8003);
        assert!(result.presence_detected());
        assert!(result.presence_detected_sticky());
        assert!(result.detector_error());
        assert_eq!(result.temperature(), -25);
    }

    #[test]
    fn commands_and_profiles() {
        assert_eq!(CommandRegister(Command::StopDetector).to_bits(), 3);
        assert_eq!(
            ManualProfileRegister::try_from_bits(4).map(|r| r.0),
            Ok(ManualProfile::Profile4)
        );
        assert_eq!(SignalQuality(-1).to_bits(), u32::MAX);
    }
}
