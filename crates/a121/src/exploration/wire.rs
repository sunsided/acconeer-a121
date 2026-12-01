//! Encoding of commands as Exploration Server JSON lines.

use crate::{IdleState, Prf, SensorConfig, SubsweepConfig};
use serde_json::{Value, json};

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

/// Returns the `setup` command line for one sensor in one group.
///
/// shortcut: one group with one sensor only (the XM125 case); add groups for multi-sensor
/// boards such as the XE121.
///
/// shortcut: always sends all subsweep keys of the newest server; very old servers that
/// reject `iq_imbalance_compensation` need key filtering based on the system info.
///
/// # Errors
///
/// Returns an error if JSON encoding fails.
pub fn setup(
    sensor_id: u8,
    config: &SensorConfig,
    update_rate: Option<f32>,
) -> Result<Vec<u8>, serde_json::Error> {
    let mut command = json!({
        "cmd": "setup",
        "groups": [[{ "sensor_id": sensor_id, "config": sensor_config(config) }]],
    });

    if let (Some(rate), Some(object)) = (update_rate, command.as_object_mut()) {
        object.insert("update_rate".into(), json!(rate));
    }

    let mut line = serde_json::to_vec(&command)?;
    line.push(b'\n');

    Ok(line)
}

/// Encodes a sensor config. An unset rate is the RSS sentinel `0.0`.
fn sensor_config(config: &SensorConfig) -> Value {
    json!({
        "sweep_rate": config.sweep_rate.unwrap_or(0.0),
        "frame_rate": config.frame_rate.unwrap_or(0.0),
        "continuous_sweep_mode": config.continuous_sweep_mode,
        "double_buffering": config.double_buffering,
        "inter_frame_idle_state": idle_state(config.inter_frame_idle_state),
        "inter_sweep_idle_state": idle_state(config.inter_sweep_idle_state),
        "sweeps_per_frame": config.sweeps_per_frame,
        "subsweeps": config.subsweeps.iter().map(subsweep_config).collect::<Vec<_>>(),
    })
}

/// Encodes a subsweep config.
fn subsweep_config(subsweep: &SubsweepConfig) -> Value {
    json!({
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
    })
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

    #[test]
    fn setup_matches_python_layout() {
        let line = setup(1, &SensorConfig::default(), None).unwrap();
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
    fn baudrate_command() {
        assert_eq!(
            set_uart_baudrate(2_000_000),
            b"{\"cmd\":\"set_uart_baudrate\",\"baudrate\":2000000}\n"
        );
    }
}
