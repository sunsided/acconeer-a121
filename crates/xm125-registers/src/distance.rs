//! Registers of the I²C Distance Detector application ([`ApplicationId::DistanceDetector`]).
//!
//! Values that the RSS API takes as floats are scaled by 1000 here: distances are in
//! millimeters, and signal quality, thresholds and strengths are milli-units.
//!
//! [`ApplicationId::DistanceDetector`]: crate::common::ApplicationId::DistanceDetector

use bitfield_struct::bitfield;

use crate::{bitfield_register, enum_register, read_access, value_register, write_access};

/// Number of peak registers ([`Peak0Distance`] … [`Peak9Distance`]).
pub const MAX_PEAKS: usize = 10;

/// Address of [`Peak0Distance`]. Peak `n` is at this address plus `n`.
pub const PEAK_DISTANCE_BASE: u16 = 0x0011;

/// Address of [`Peak0Strength`]. Peak `n` is at this address plus `n`.
pub const PEAK_STRENGTH_BASE: u16 = 0x001b;

/// [`0x0003`] Progress and errors of the detector. Commands need `busy` cleared and no error.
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
    /// Detector create OK.
    #[bits(1, access = RO)]
    pub detector_create_ok: bool,
    /// Detector get buffer size OK.
    #[bits(1, access = RO)]
    pub detector_buffer_ok: bool,
    /// Memory allocation of the sensor buffer OK.
    #[bits(1, access = RO)]
    pub sensor_buffer_ok: bool,
    /// Memory allocation of the calibration buffer OK.
    #[bits(1, access = RO)]
    pub calibration_buffer_ok: bool,
    /// Detector configuration apply OK.
    #[bits(1, access = RO)]
    pub config_apply_ok: bool,
    /// Sensor calibrate OK.
    #[bits(1, access = RO)]
    pub sensor_calibrate_ok: bool,
    /// Detector calibrate OK.
    #[bits(1, access = RO)]
    pub detector_calibrate_ok: bool,
    /// Reserved.
    #[bits(6)]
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
    /// Detector create error.
    #[bits(1, access = RO)]
    pub detector_create_error: bool,
    /// Detector get buffer size error.
    #[bits(1, access = RO)]
    pub detector_buffer_error: bool,
    /// Memory allocation of the sensor buffer failed.
    #[bits(1, access = RO)]
    pub sensor_buffer_error: bool,
    /// Memory allocation of the calibration buffer failed.
    #[bits(1, access = RO)]
    pub calibration_buffer_error: bool,
    /// Detector configuration apply error.
    #[bits(1, access = RO)]
    pub config_apply_error: bool,
    /// Sensor calibrate error.
    #[bits(1, access = RO)]
    pub sensor_calibrate_error: bool,
    /// Detector calibrate error.
    #[bits(1, access = RO)]
    pub detector_calibrate_error: bool,
    /// Reserved.
    #[bits(2)]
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
    /// Mask of all error bits (16 to 25 and 28).
    pub const ERROR_MASK: u32 = 0x1000_0000 | 0x03ff_0000;

    /// Mask of all OK bits after a successful configuration and calibration (0 to 9).
    pub const ALL_OK_MASK: u32 = 0x0000_03ff;

    /// Returns `true` if any error bit is set.
    #[must_use]
    pub const fn has_error(&self) -> bool {
        self.into_bits() & Self::ERROR_MASK != 0
    }

    /// Returns `true` if all setup steps reported OK and no error is set.
    #[must_use]
    pub const fn is_configured(&self) -> bool {
        self.into_bits() & !(1 << 31) == Self::ALL_OK_MASK
    }
}

bitfield_register!(DetectorStatus @ 0x0003, read_access);

/// [`0x0010`] Summary of the last measurement.
#[bitfield(u32, order = Lsb)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DistanceResult {
    /// Number of detected distances (0 to 10).
    #[bits(4, access = RO)]
    pub num_distances: u8,
    /// Reserved.
    #[bits(4)]
    __: u8,
    /// An object can be near the start of the measured range.
    #[bits(1, access = RO)]
    pub near_start_edge: bool,
    /// The sensor needs a new calibration: write [`Command::Recalibrate`].
    #[bits(1, access = RO)]
    pub calibration_needed: bool,
    /// The measure command failed.
    #[bits(1, access = RO)]
    pub measure_distance_error: bool,
    /// Reserved.
    #[bits(5)]
    __: u8,
    /// Sensor temperature in degrees Celsius. Relative accuracy only.
    #[bits(16, access = RO)]
    pub temperature: i16,
}

bitfield_register!(DistanceResult @ 0x0010, read_access);

/// Declares the ten peak registers of one kind.
macro_rules! peak_registers {
    ($kind:ident, $doc:literal, $($type:ident @ $addr:expr),+ $(,)?) => {
        $(
            value_register!(
                #[doc = concat!("[`", stringify!($addr), "`] ", $doc)]
                $type: $kind @ $addr, read_access
            );
        )+
    };
}

peak_registers!(
    u32,
    "Distance to a peak, in millimeters.",
    Peak0Distance @ 0x0011,
    Peak1Distance @ 0x0012,
    Peak2Distance @ 0x0013,
    Peak3Distance @ 0x0014,
    Peak4Distance @ 0x0015,
    Peak5Distance @ 0x0016,
    Peak6Distance @ 0x0017,
    Peak7Distance @ 0x0018,
    Peak8Distance @ 0x0019,
    Peak9Distance @ 0x001a,
);

peak_registers!(
    i32,
    "Reflective strength of a peak, in milli-dB.",
    Peak0Strength @ 0x001b,
    Peak1Strength @ 0x001c,
    Peak2Strength @ 0x001d,
    Peak3Strength @ 0x001e,
    Peak4Strength @ 0x001f,
    Peak5Strength @ 0x0020,
    Peak6Strength @ 0x0021,
    Peak7Strength @ 0x0022,
    Peak8Strength @ 0x0023,
    Peak9Strength @ 0x0024,
);

value_register!(
    /// [`0x0040`] Start of the measured interval, in millimeters. Default 250.
    Start: u32 @ 0x0040, read_access, write_access
);

value_register!(
    /// [`0x0041`] End of the measured interval, in millimeters. Default 3000.
    End: u32 @ 0x0041, read_access, write_access
);

value_register!(
    /// [`0x0042`] Largest step length, in base points. 0 (default) derives it from the profile.
    MaxStepLength: u32 @ 0x0042, read_access, write_access
);

value_register!(
    /// [`0x0043`] Enables the close range leakage cancellation. Default `true`.
    CloseRangeLeakageCancellation: bool @ 0x0043, read_access, write_access
);

value_register!(
    /// [`0x0044`] Signal quality in milli-dB. Higher means more HWAAS, better SNR and more
    /// power. Default 20800.
    SignalQuality: i32 @ 0x0044, read_access, write_access
);

enum_register!(
    /// [`0x0045`] Longest pulse profile the detector may use. Default [`MaxProfile::Profile5`].
    MaxProfileRegister(MaxProfile) @ 0x0045, read_write,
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

enum_register!(
    /// [`0x0046`] How the detector separates peaks from noise. Default [`ThresholdMethod::Cfar`].
    ThresholdMethodRegister(ThresholdMethod) @ 0x0046, read_write,
    /// A fixed amplitude, see [`FixedAmplitudeThresholdValue`].
    FixedAmplitude = 1,
    /// A threshold recorded without targets, see [`NumFramesRecordedThreshold`].
    Recorded = 2,
    /// Constant false alarm rate.
    Cfar = 3,
    /// A fixed strength, see [`FixedStrengthThresholdValue`].
    FixedStrength = 4,
);

enum_register!(
    /// [`0x0047`] Order of the peak registers. Default [`PeakSorting::Strongest`].
    PeakSortingRegister(PeakSorting) @ 0x0047, read_write,
    /// Closest peak first.
    Closest = 1,
    /// Strongest peak first.
    Strongest = 2,
);

value_register!(
    /// [`0x0048`] Frames to record for [`ThresholdMethod::Recorded`]. Default 100.
    NumFramesRecordedThreshold: u32 @ 0x0048, read_access, write_access
);

value_register!(
    /// [`0x0049`] Threshold for [`ThresholdMethod::FixedAmplitude`], in milli-units.
    /// Default 100000.
    FixedAmplitudeThresholdValue: u32 @ 0x0049, read_access, write_access
);

value_register!(
    /// [`0x004A`] Threshold sensitivity, 0 to 1000 (milli-units of 0.0 to 1.0). Default 500.
    ThresholdSensitivity: u32 @ 0x004a, read_access, write_access
);

enum_register!(
    /// [`0x004B`] Expected shape of the reflector. Default [`ReflectorShape::Generic`].
    ReflectorShapeRegister(ReflectorShape) @ 0x004b, read_write,
    /// Generic reflector.
    Generic = 1,
    /// Planar reflector, for example a wall or a liquid surface.
    Planar = 2,
);

value_register!(
    /// [`0x004C`] Threshold for [`ThresholdMethod::FixedStrength`], in milli-dB. Default 0.
    FixedStrengthThresholdValue: i32 @ 0x004c, read_access, write_access
);

value_register!(
    /// [`0x0080`] Measures each time the `WAKE_UP` pin wakes the module. Default `false`.
    MeasureOnWakeup: bool @ 0x0080, read_access, write_access
);

enum_register!(
    /// [`0x0100`] Starts a command. The `busy` bit of [`DetectorStatus`] is set until it ends.
    CommandRegister(Command) @ 0x0100, write_only,
    /// Applies the configuration and calibrates sensor and detector.
    ApplyConfigAndCalibrate = 1,
    /// Measures the distance.
    MeasureDistance = 2,
    /// Applies the configuration only.
    ApplyConfiguration = 3,
    /// Calibrates sensor and detector.
    Calibrate = 4,
    /// Calibrates sensor and detector again, after [`DistanceResult::calibration_needed`].
    Recalibrate = 5,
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
        assert_eq!(Peak0Distance::ADDRESS, PEAK_DISTANCE_BASE);
        assert_eq!(Peak9Distance::ADDRESS, PEAK_DISTANCE_BASE + 9);
        assert_eq!(Peak0Strength::ADDRESS, PEAK_STRENGTH_BASE);
        assert_eq!(Peak9Strength::ADDRESS, 0x0024);
        assert_eq!(FixedStrengthThresholdValue::ADDRESS, 0x004c);
        assert_eq!(CommandRegister::ADDRESS, 0x0100);
    }

    #[test]
    fn detector_status_masks() {
        let configured = DetectorStatus::from_bits(DetectorStatus::ALL_OK_MASK);
        assert!(configured.is_configured());
        assert!(!configured.has_error());

        let busy = DetectorStatus::from_bits(DetectorStatus::ALL_OK_MASK | 1 << 31);
        assert!(busy.busy());
        assert!(busy.is_configured());

        let failed = DetectorStatus::from_bits(1 << 23);
        assert!(failed.config_apply_error());
        assert!(failed.has_error());
        assert!(DetectorStatus::from_bits(1 << 28).detector_error());
    }

    #[test]
    fn distance_result_fields() {
        let result = DistanceResult::from_bits(0xffe7_0203);
        assert_eq!(result.num_distances(), 3);
        assert!(result.calibration_needed());
        assert!(!result.near_start_edge());
        assert_eq!(result.temperature(), -25);
    }

    #[test]
    fn signed_and_enum_values_round_trip() {
        assert_eq!(Peak0Strength::from_bits(0xffff_fc18).0, -1000);
        assert_eq!(SignalQuality(-1).to_bits(), u32::MAX);
        assert_eq!(
            CommandRegister(Command::ResetModule).to_bits(),
            1_381_192_737
        );
        assert_eq!(
            ThresholdMethodRegister::try_from_bits(3).map(|r| r.0),
            Ok(ThresholdMethod::Cfar)
        );
    }
}
