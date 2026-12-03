//! Kani proof harnesses for the register decoding. Built only under `cargo kani`.
//!
//! Every harness takes all 2³² register values at once (`kani::any()`), so a proof covers
//! every value the module can send.

use crate::{UnknownValue, breathing, cargo, common, distance, presence};

/// Checks that decoding any value of an enum register either gives the variant that
/// encodes back to the same value, or reports exactly that value as unknown.
fn check_enum_round_trip<E>()
where
    E: TryFrom<u32, Error = UnknownValue> + Copy,
    u32: From<E>,
{
    let bits: u32 = kani::any();
    match E::try_from(bits) {
        Ok(value) => assert_eq!(u32::from(value), bits),
        Err(UnknownValue(value)) => assert_eq!(value, bits),
    }
}

/// Enum registers of all applications decode without panics and round-trip.
#[kani::proof]
fn enum_registers_round_trip() {
    check_enum_round_trip::<common::ApplicationId>();
    check_enum_round_trip::<distance::MaxProfile>();
    check_enum_round_trip::<distance::ThresholdMethod>();
    check_enum_round_trip::<distance::PeakSorting>();
    check_enum_round_trip::<distance::ReflectorShape>();
    check_enum_round_trip::<distance::Command>();
    check_enum_round_trip::<presence::ManualProfile>();
    check_enum_round_trip::<presence::Command>();
    check_enum_round_trip::<breathing::AppState>();
    check_enum_round_trip::<breathing::Profile>();
    check_enum_round_trip::<breathing::Command>();
    check_enum_round_trip::<cargo::ContainerSize>();
    check_enum_round_trip::<cargo::Command>();
}

/// A configured status never has an error bit, in any application: the OK and error
/// masks do not overlap, and a status the driver accepts as ready is not also failed.
#[kani::proof]
fn configured_status_has_no_error() {
    let bits: u32 = kani::any();

    let status = distance::DetectorStatus::from_bits(bits);
    assert!(!(status.is_configured() && status.has_error()));
    let status = presence::DetectorStatus::from_bits(bits);
    assert!(!(status.is_configured() && status.has_error()));
    let status = breathing::AppStatus::from_bits(bits);
    assert!(!(status.is_configured() && status.has_error()));
    let status = cargo::ApplicationStatus::from_bits(bits);
    assert!(!(status.is_configured() && status.has_error()));
}

/// Bitfield registers decode every value without panics and keep all bits, reserved ones
/// included.
#[kani::proof]
fn bitfield_registers_keep_all_bits() {
    let bits: u32 = kani::any();

    assert_eq!(common::Version::from_bits(bits).into_bits(), bits);
    assert_eq!(common::ProtocolStatus::from_bits(bits).into_bits(), bits);
    assert_eq!(distance::DetectorStatus::from_bits(bits).into_bits(), bits);
    assert_eq!(distance::DistanceResult::from_bits(bits).into_bits(), bits);
    assert_eq!(presence::DetectorStatus::from_bits(bits).into_bits(), bits);
    assert_eq!(presence::PresenceResult::from_bits(bits).into_bits(), bits);
    assert_eq!(breathing::AppStatus::from_bits(bits).into_bits(), bits);
    assert_eq!(
        breathing::BreathingResult::from_bits(bits).into_bits(),
        bits
    );
    assert_eq!(cargo::ApplicationStatus::from_bits(bits).into_bits(), bits);
    assert_eq!(cargo::ResultHeader::from_bits(bits).into_bits(), bits);
}

/// The fields of the distance result stay in their ranges for every value.
#[kani::proof]
fn distance_result_fields_in_range() {
    let result = distance::DistanceResult::from_bits(kani::any());

    assert!(result.num_distances() <= 15);
    assert_eq!(
        result.measure_distance_error(),
        result.into_bits() & (1 << 10) != 0
    );
}
