//! Encoding of commands as Exploration Server JSON lines.

use crate::{IdleState, Prf, SensorConfig, SensorEntry, SessionConfig, SubsweepConfig};
use serde_json::{Value, json};

use super::protocol::CalibrationInfo;
use super::version::Features;

/// Returns the `get_system_info` command line.
pub fn get_system_info() -> &'static [u8] {
    b"{\"cmd\":\"get_system_info\"}\n"
}

/// Returns the `get_sensor_info` command line.
pub fn get_sensor_info() -> &'static [u8] {
    b"{\"cmd\":\"get_sensor_info\"}\n"
}

/// Returns the `start_streaming` command line.
pub fn start_streaming() -> &'static [u8] {
    b"{\"cmd\":\"start_streaming\"}\n"
}

/// Returns the `stop_streaming` command line.
pub fn stop_streaming() -> &'static [u8] {
    b"{\"cmd\":\"stop_streaming\"}\n"
}

/// Returns the `set_uart_baudrate` command line.
pub fn set_uart_baudrate(baud_rate: u32) -> Vec<u8> {
    format!("{{\"cmd\":\"set_uart_baudrate\",\"baudrate\":{baud_rate}}}\n").into_bytes()
}

/// Returns the `setup` command line for all groups of `session`.
///
/// Keys that the server does not know (see [`Features`]) are left out. Each entry of
/// `calibrations` goes into `calibration_info` with its sensor ID and data. The caller
/// checks first with [`Features::check`] that the server supports the session.
///
/// # Errors
///
/// Returns an error if JSON encoding fails.
pub fn setup(
    session: &SessionConfig,
    features: Features,
    calibrations: &[CalibrationInfo],
) -> Result<Vec<u8>, serde_json::Error> {
    let groups: Vec<Vec<Value>> = session
        .groups
        .iter()
        .map(|group| group.iter().map(|e| sensor_entry(e, features)).collect())
        .collect();
    let mut command = json!({ "cmd": "setup", "groups": groups });

    if let (Some(rate), Some(object)) = (session.update_rate, command.as_object_mut()) {
        object.insert("update_rate".into(), json!(rate));
    }

    if let (false, Some(object)) = (calibrations.is_empty(), command.as_object_mut()) {
        let entries: Vec<Value> = calibrations
            .iter()
            .map(|c| json!({ "sensor_id": c.sensor_id, "data": c.data }))
            .collect();
        object.insert("calibration_info".into(), Value::Array(entries));
    }

    let mut line = serde_json::to_vec(&command)?;
    line.push(b'\n');

    Ok(line)
}

/// Encodes one sensor of a group.
fn sensor_entry(entry: &SensorEntry, features: Features) -> Value {
    json!({ "sensor_id": entry.sensor_id, "config": sensor_config(&entry.config, features) })
}

/// Encodes a sensor config. An unset rate is the RSS sentinel `0.0`.
fn sensor_config(config: &SensorConfig, features: Features) -> Value {
    let subsweeps: Vec<Value> = config
        .subsweeps
        .iter()
        .map(|subsweep| subsweep_config(subsweep, features))
        .collect();
    json!({
        "sweep_rate": config.sweep_rate.unwrap_or(0.0),
        "frame_rate": config.frame_rate.unwrap_or(0.0),
        "continuous_sweep_mode": config.continuous_sweep_mode,
        "double_buffering": config.double_buffering,
        "inter_frame_idle_state": idle_state(config.inter_frame_idle_state),
        "inter_sweep_idle_state": idle_state(config.inter_sweep_idle_state),
        "sweeps_per_frame": config.sweeps_per_frame,
        "subsweeps": subsweeps,
    })
}

/// Encodes a subsweep config. Servers before RSS 1.9.1 do not get the IQ imbalance key.
fn subsweep_config(subsweep: &SubsweepConfig, features: Features) -> Value {
    let mut value = json!({
        "start_point": subsweep.start_point,
        "num_points": subsweep.num_points,
        "step_length": subsweep.step_length,
        "profile": subsweep.profile.number(),
        "hwaas": subsweep.hwaas,
        "receiver_gain": subsweep.receiver_gain,
        "enable_tx": subsweep.enable_tx,
        "enable_loopback": subsweep.enable_loopback,
        "phase_enhancement": subsweep.phase_enhancement,
        "iq_imbalance_compensation": subsweep.iq_imbalance_compensation,
        "prf": prf(subsweep.prf),
    });

    if let (false, Some(object)) = (features.iq_imbalance_compensation, value.as_object_mut()) {
        object.remove("iq_imbalance_compensation");
    }

    value
}

/// Returns the server name of an idle state.
fn idle_state(state: IdleState) -> &'static str {
    match state {
        IdleState::DeepSleep => "deep_sleep",
        IdleState::Sleep => "sleep",
        IdleState::Ready => "ready",
    }
}

/// Returns the server name of a PRF.
fn prf(prf: Prf) -> &'static str {
    match prf {
        Prf::Prf19_5MHz => "19_5_MHz",
        Prf::Prf15_6MHz => "15_6_MHz",
        Prf::Prf13_0MHz => "13_0_MHz",
        Prf::Prf8_7MHz => "8_7_MHz",
        Prf::Prf6_5MHz => "6_5_MHz",
        Prf::Prf5_2MHz => "5_2_MHz",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a session with the default config on sensor 1.
    fn single() -> SessionConfig {
        SessionConfig::single(1, SensorConfig::default())
    }

    #[test]
    fn setup_sends_calibrations_without_temperature() {
        let calibration = CalibrationInfo {
            sensor_id: 1,
            temperature: 25,
            data: "AbC=".into(),
        };
        let line = setup(&single(), Features::LATEST, &[calibration]).unwrap();
        let value: Value = serde_json::from_slice(&line).unwrap();
        assert_eq!(
            value["calibration_info"],
            json!([{ "sensor_id": 1, "data": "AbC=" }])
        );
        assert!(
            value["groups"][0][0]["config"]["subsweeps"][0]
                .get("iq_imbalance_compensation")
                .is_some()
        );
    }

    #[test]
    fn setup_omits_keys_an_old_server_does_not_know() {
        let old = Features {
            iq_imbalance_compensation: false,
            ..Features::LATEST
        };
        let value: Value = serde_json::from_slice(&setup(&single(), old, &[]).unwrap()).unwrap();
        let subsweep = &value["groups"][0][0]["config"]["subsweeps"][0];
        assert!(subsweep.get("iq_imbalance_compensation").is_none());
        assert!(value.get("calibration_info").is_none());
    }

    #[test]
    fn setup_matches_python_layout() {
        let line = setup(&single(), Features::LATEST, &[]).unwrap();
        assert_eq!(line.last(), Some(&b'\n'));

        let value: Value = serde_json::from_slice(&line).unwrap();
        let config = &value["groups"][0][0]["config"];
        assert_eq!(value["cmd"], "setup");
        assert_eq!(value["groups"][0][0]["sensor_id"], 1);
        assert!(value.get("update_rate").is_none());
        assert_eq!(config["sweep_rate"], 0.0);
        assert_eq!(config["inter_frame_idle_state"], "deep_sleep");
        assert_eq!(config["subsweeps"][0]["prf"], "15_6_MHz");
        assert_eq!(config["subsweeps"][0]["profile"], 3);
        assert_eq!(config["subsweeps"][0]["start_point"], 80);
    }

    #[test]
    fn setup_sends_all_groups_in_order() {
        let mut far = SensorConfig::default();
        far.subsweeps[0].start_point = 200;
        let mut session = SessionConfig::single(1, SensorConfig::default());
        session.groups[0]
            .push(SensorEntry {
                sensor_id: 3,
                config: far.clone(),
            })
            .unwrap();
        let mut second = SessionConfig::single(2, far);
        second.groups[0]
            .push(SensorEntry {
                sensor_id: 1,
                config: SensorConfig::default(),
            })
            .unwrap();
        session.groups.push(second.groups[0].clone()).unwrap();
        session.update_rate = Some(5.0);

        let value: Value =
            serde_json::from_slice(&setup(&session, Features::LATEST, &[]).unwrap()).unwrap();
        let groups = value["groups"].as_array().unwrap();
        let ids: Vec<Vec<u64>> = groups
            .iter()
            .map(|g| {
                g.as_array()
                    .unwrap()
                    .iter()
                    .map(|e| e["sensor_id"].as_u64().unwrap())
                    .collect()
            })
            .collect();
        assert_eq!(ids, [[1, 3], [2, 1]]);
        assert_eq!(groups[0][1]["config"]["subsweeps"][0]["start_point"], 200);
        assert_eq!(groups[1][0]["config"]["subsweeps"][0]["start_point"], 200);
        assert_eq!(groups[1][1]["config"]["subsweeps"][0]["start_point"], 80);
        assert_eq!(value["update_rate"], 5.0);
    }

    #[test]
    fn baudrate_command() {
        assert_eq!(
            set_uart_baudrate(2_000_000),
            b"{\"cmd\":\"set_uart_baudrate\",\"baudrate\":2000000}\n"
        );
    }
}
