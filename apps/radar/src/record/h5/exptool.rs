//! Conversion of the JSON entities of the Acconeer Exploration Tool into `a121` types.
//!
//! exptool writes the session config, the metadata and the server info as JSON strings.
//! Most keys have the same names as the `a121` serde form. The differences:
//!
//! - Enumerations use the Python names (`PROFILE_3`, `PRF_15_6_MHz`, `DEEP_SLEEP`).
//! - A group is an object from the sensor ID (a string) to the sensor config.
//! - The metadata calls the tick period `tick_period`.
//!
//! The session key `extended` only selects the Python API shape. The reader ignores it.

use a121::{IdleState, Metadata, Prf, Profile, SensorConfig};
use serde::Serialize;
use serde_json::Value;

use crate::Error;

/// Decodes the sensor config of `sensor_id` from one group of an exptool session config.
///
/// # Errors
///
/// Returns [`Error::Format`] if the group has no config for the sensor, or the config has
/// an unknown enumeration value or a field that is missing or out of range.
pub(super) fn sensor_config(group: &Value, sensor_id: u8) -> Result<SensorConfig, Error> {
    let mut config = group
        .get(sensor_id.to_string())
        .cloned()
        .ok_or_else(|| Error::Format(format!("no session config for sensor {sensor_id}")))?;

    convert(&mut config, "inter_frame_idle_state", idle_state)?;
    convert(&mut config, "inter_sweep_idle_state", idle_state)?;

    let subsweeps = config
        .get_mut("subsweeps")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| Error::Format("sensor config without subsweeps".into()))?;
    for subsweep in subsweeps {
        convert(subsweep, "profile", profile)?;
        convert(subsweep, "prf", prf)?;
    }

    decode(config, "sensor config")
}

/// Decodes an exptool metadata JSON string.
///
/// # Errors
///
/// Returns [`Error::Format`] for bad JSON, or a field that is missing or out of range.
pub(super) fn metadata(json: &str) -> Result<Metadata, Error> {
    let mut value = parse(json, "metadata")?;

    if let Some(object) = value.as_object_mut()
        && let Some(tick_period) = object.remove("tick_period")
    {
        object.insert("tick_period_us".into(), tick_period);
    }

    decode(value, "metadata")
}

/// Parses a JSON string. `what` names the entity in the error message.
///
/// # Errors
///
/// Returns [`Error::Format`] for bad JSON.
pub(super) fn parse(json: &str, what: &str) -> Result<Value, Error> {
    serde_json::from_str(json).map_err(|e| Error::Format(format!("{what}: {e}")))
}

/// Decodes a JSON value into `T`. `what` names the entity in the error message.
///
/// # Errors
///
/// Returns [`Error::Format`] if the value does not match `T`.
pub(super) fn decode<T: serde::de::DeserializeOwned>(value: Value, what: &str) -> Result<T, Error> {
    serde_json::from_value(value).map_err(|e| Error::Format(format!("{what}: {e}")))
}

/// Replaces the exptool enumeration name at `key` with the `a121` serde form.
///
/// # Errors
///
/// Returns [`Error::Format`] if the key is missing or `map` does not know the name.
fn convert<T: Serialize>(
    object: &mut Value,
    key: &str,
    map: fn(&str) -> Option<T>,
) -> Result<(), Error> {
    let field = object
        .get_mut(key)
        .ok_or_else(|| Error::Format(format!("missing {key}")))?;
    let value = field
        .as_str()
        .and_then(map)
        .ok_or_else(|| Error::Format(format!("unknown {key} {field}")))?;

    *field = serde_json::to_value(value).map_err(|e| Error::Format(e.to_string()))?;

    Ok(())
}

/// Maps an exptool profile name, for example `PROFILE_3`.
fn profile(name: &str) -> Option<Profile> {
    Profile::from_number(name.strip_prefix("PROFILE_")?.parse().ok()?)
}

/// Maps an exptool PRF name, for example `PRF_15_6_MHz`.
fn prf(name: &str) -> Option<Prf> {
    match name {
        "PRF_19_5_MHz" => Some(Prf::Prf19_5MHz),
        "PRF_15_6_MHz" => Some(Prf::Prf15_6MHz),
        "PRF_13_0_MHz" => Some(Prf::Prf13_0MHz),
        "PRF_8_7_MHz" => Some(Prf::Prf8_7MHz),
        "PRF_6_5_MHz" => Some(Prf::Prf6_5MHz),
        "PRF_5_2_MHz" => Some(Prf::Prf5_2MHz),
        _ => None,
    }
}

/// Maps an exptool idle state name, for example `DEEP_SLEEP`.
fn idle_state(name: &str) -> Option<IdleState> {
    match name {
        "DEEP_SLEEP" => Some(IdleState::DeepSleep),
        "SLEEP" => Some(IdleState::Sleep),
        "READY" => Some(IdleState::Ready),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_enumeration_names() {
        assert_eq!(profile("PROFILE_5"), Some(Profile::Profile5));
        assert_eq!(profile("PROFILE_6"), None);
        assert_eq!(prf("PRF_8_7_MHz"), Some(Prf::Prf8_7MHz));
        assert_eq!(idle_state("SLEEP"), Some(IdleState::Sleep));
        assert_eq!(idle_state("sleep"), None);
    }

    #[test]
    fn rejects_unknown_profile() {
        let group = serde_json::json!({"1": {
            "inter_frame_idle_state": "DEEP_SLEEP",
            "inter_sweep_idle_state": "READY",
            "subsweeps": [{"profile": "PROFILE_9", "prf": "PRF_15_6_MHz"}],
        }});

        assert!(matches!(sensor_config(&group, 1), Err(Error::Format(_))));
        assert!(matches!(sensor_config(&group, 2), Err(Error::Format(_))));
    }
}
