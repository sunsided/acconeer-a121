//! Decoding of Exploration Server messages from a JSON header and a binary payload.

use crate::{MAX_SUBSWEEPS, Metadata, ResultInfo};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use super::Error;

/// A decoded message from the server.
#[derive(Debug)]
pub enum Message {
    /// Answer to `get_system_info`. The keys depend on the server version.
    SystemInfo(Map<String, Value>),
    /// Answer to `get_sensor_info`, one entry per sensor ID, starting at sensor 1.
    SensorInfo(Vec<SensorInfo>),
    /// Answer to `setup`.
    Setup {
        /// Frame layout per group and sensor.
        metadata: Vec<Vec<Metadata>>,
        /// Calibration result per sensor. Empty if the server sends none.
        calibrations: Vec<CalibrationInfo>,
    },
    /// Answer to `set_uart_baudrate`.
    BaudrateSet,
    /// Answer to `start_streaming`.
    Started,
    /// Answer to `stop_streaming`.
    Stopped,
    /// A measured frame.
    Result {
        /// Status per group and sensor.
        result_info: Vec<Vec<ResultInfo>>,
        /// IQ data of all sensors, in group and sensor order.
        payload: Vec<u8>,
    },
    /// A result without data. The server sends it if it streams without a set-up session.
    EmptyResult,
    /// A log line of the server.
    Log(ServerLog),
    /// The server reported an error.
    Error(String),
}

/// Presence and identity of one sensor.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub struct SensorInfo {
    /// The sensor answers on its bus.
    pub connected: bool,
    /// Serial number of the sensor, if the server knows it.
    #[serde(default)]
    pub serial: Option<String>,
}

/// The calibration result of one sensor, as the server reports it after `setup`.
///
/// Store it and give it to [`Client::setup_with_calibrations`](super::Client::setup_with_calibrations)
/// to skip the calibration in a later setup. A calibration is valid only for the same sensor
/// and a similar temperature.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CalibrationInfo {
    /// ID of the calibrated sensor.
    pub sensor_id: u8,
    /// Sensor temperature at calibration, in degrees Celsius.
    pub temperature: i16,
    /// The opaque calibration data, encoded as text by the server.
    pub data: String,
}

/// A log line of the server.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub struct ServerLog {
    /// Log level, for example `ERROR`, `WARNING`, `INFO`, `VERBOSE` or `DEBUG`.
    #[serde(default)]
    pub level: String,
    /// Server time stamp of the line. The unit depends on the server.
    #[serde(default)]
    pub timestamp: u64,
    /// Name of the server module that wrote the line.
    #[serde(default)]
    pub module: String,
    /// The log text.
    #[serde(default)]
    pub log: String,
}

/// Wire form of [`ResultInfo`].
#[derive(Clone, Copy, Deserialize)]
struct ResultInfoDto {
    /// See [`ResultInfo::tick`].
    tick: u32,
    /// See [`ResultInfo::data_saturated`].
    data_saturated: bool,
    /// See [`ResultInfo::frame_delayed`].
    frame_delayed: bool,
    /// See [`ResultInfo::calibration_needed`].
    calibration_needed: bool,
    /// See [`ResultInfo::temperature`].
    temperature: i16,
}

/// Wire form of [`Metadata`], without the tick period.
#[derive(Deserialize)]
struct MetadataDto {
    /// See [`Metadata::frame_data_length`].
    frame_data_length: u32,
    /// See [`Metadata::sweep_data_length`].
    sweep_data_length: u32,
    /// See [`Metadata::subsweep_data_offset`].
    subsweep_data_offset: Vec<u32>,
    /// See [`Metadata::subsweep_data_length`].
    subsweep_data_length: Vec<u32>,
    /// See [`Metadata::calibration_temperature`].
    calibration_temperature: i16,
    /// See [`Metadata::base_step_length_m`].
    base_step_length_m: f32,
    /// See [`Metadata::max_sweep_rate`].
    max_sweep_rate: f32,
    /// See [`Metadata::high_speed_mode`].
    #[serde(default)]
    high_speed_mode: Option<bool>,
}

/// Decodes one message.
///
/// The checks run in the order of the Python tool, because some headers match more than
/// one message type.
///
/// # Errors
///
/// Returns [`Error::Protocol`] if the header matches no message type or has wrong field types.
pub fn parse(header: Map<String, Value>, payload: Vec<u8>) -> Result<Message, Error> {
    let status = header.get("status").and_then(Value::as_str);

    if is_empty_result(&header) {
        return Ok(Message::EmptyResult);
    }

    match status {
        Some("ok") if header.get("message").and_then(Value::as_str) == Some("set baudrate") => {
            return Ok(Message::BaudrateSet);
        }
        Some("error") => return Ok(Message::Error(server_error_text(&header))),
        Some("log") => return Ok(Message::Log(field(&header, None)?)),
        _ => {}
    }

    if header.contains_key("result_info") {
        return parse_result(&header, payload);
    }

    if let Some(Value::Object(info)) = header.get("system_info") {
        return Ok(Message::SystemInfo(info.clone()));
    }

    if header.contains_key("sensor_info") {
        return Ok(Message::SensorInfo(field(&header, Some("sensor_info"))?));
    }

    if header.contains_key("metadata") {
        return parse_setup(&header);
    }

    match status {
        Some("start") => Ok(Message::Started),
        Some("stop") => Ok(Message::Stopped),
        _ => Err(Error::Protocol(format!(
            "unknown header: {}",
            Value::Object(header)
        ))),
    }
}

/// Returns `true` for a result header with no data.
fn is_empty_result(header: &Map<String, Value>) -> bool {
    header.get("payload_size").and_then(Value::as_u64) == Some(0)
        && header
            .get("result_info")
            .and_then(Value::as_array)
            .is_some_and(Vec::is_empty)
}

/// Returns the text of an error header.
fn server_error_text(header: &Map<String, Value>) -> String {
    header
        .get("message")
        .and_then(Value::as_str)
        .unwrap_or("no message")
        .to_owned()
}

/// Decodes the whole header (`key` is `None`) or one key of it into `T`.
fn field<T: for<'de> Deserialize<'de>>(
    header: &Map<String, Value>,
    key: Option<&str>,
) -> Result<T, Error> {
    let value = match key {
        Some(key) => header.get(key).cloned().unwrap_or(Value::Null),
        None => Value::Object(header.clone()),
    };

    serde_json::from_value(value).map_err(|e| Error::Protocol(e.to_string()))
}

/// Decodes a result header.
fn parse_result(header: &Map<String, Value>, payload: Vec<u8>) -> Result<Message, Error> {
    let groups: Vec<Vec<ResultInfoDto>> = field(header, Some("result_info"))?;
    let result_info = groups
        .into_iter()
        .map(|group| group.into_iter().map(result_info).collect())
        .collect();

    Ok(Message::Result {
        result_info,
        payload,
    })
}

/// Converts the wire form of a result info.
fn result_info(dto: ResultInfoDto) -> ResultInfo {
    ResultInfo {
        tick: dto.tick,
        data_saturated: dto.data_saturated,
        frame_delayed: dto.frame_delayed,
        calibration_needed: dto.calibration_needed,
        temperature: dto.temperature,
    }
}

/// Decodes a setup header.
fn parse_setup(header: &Map<String, Value>) -> Result<Message, Error> {
    let tick_period_us: u32 = field(header, Some("tick_period"))?;
    let groups: Vec<Vec<MetadataDto>> = field(header, Some("metadata"))?;
    let calibrations: Option<Vec<CalibrationInfo>> = field(header, Some("calibration_info"))?;

    let metadata = groups
        .into_iter()
        .map(|group| {
            group
                .into_iter()
                .map(|dto| metadata(&dto, tick_period_us))
                .collect::<Result<Vec<_>, _>>()
        })
        .collect::<Result<Vec<_>, _>>()?;

    Ok(Message::Setup {
        metadata,
        calibrations: calibrations.unwrap_or_default(),
    })
}

/// Converts the wire form of a metadata entry.
fn metadata(dto: &MetadataDto, tick_period_us: u32) -> Result<Metadata, Error> {
    Ok(Metadata {
        frame_data_length: dto.frame_data_length,
        sweep_data_length: dto.sweep_data_length,
        subsweep_data_offset: bounded(&dto.subsweep_data_offset)?,
        subsweep_data_length: bounded(&dto.subsweep_data_length)?,
        calibration_temperature: dto.calibration_temperature,
        base_step_length_m: dto.base_step_length_m,
        max_sweep_rate: dto.max_sweep_rate,
        high_speed_mode: dto.high_speed_mode,
        tick_period_us,
    })
}

/// Moves a per-subsweep list into a bounded vector.
fn bounded(values: &[u32]) -> Result<heapless::Vec<u32, MAX_SUBSWEEPS>, Error> {
    heapless::Vec::from_slice(values)
        .map_err(|()| Error::Protocol(format!("more than {MAX_SUBSWEEPS} subsweeps")))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Decodes a JSON header text without a payload.
    fn parse_text(text: &str) -> Message {
        let Value::Object(header) = serde_json::from_str(text).unwrap() else {
            panic!("test header must be an object");
        };
        parse(header, Vec::new()).unwrap()
    }

    #[test]
    fn setup_response() {
        let message = parse_text(
            r#"{"tick_period":1,"metadata":[[{"frame_data_length":160,"sweep_data_length":160,
            "subsweep_data_offset":[0],"subsweep_data_length":[160],"calibration_temperature":25,
            "base_step_length_m":0.0025,"max_sweep_rate":1000.0}]]}"#,
        );
        let Message::Setup {
            metadata,
            calibrations,
        } = message
        else {
            panic!("expected setup, got {message:?}");
        };
        assert_eq!(metadata[0][0].sweep_data_length, 160);
        assert_eq!(metadata[0][0].tick_period_us, 1);
        assert_eq!(metadata[0][0].high_speed_mode, None);
        assert_eq!(calibrations, Vec::<CalibrationInfo>::new());
    }

    #[test]
    fn setup_response_with_calibration() {
        let message = parse_text(
            r#"{"tick_period":1,"metadata":[[]],"calibration_info":[
            {"sensor_id":1,"temperature":24,"data":"AbC="},
            {"sensor_id":3,"temperature":-5,"data":"xyz"}]}"#,
        );
        let Message::Setup { calibrations, .. } = message else {
            panic!("expected setup, got {message:?}");
        };
        let ids: Vec<(u8, i16, &str)> = calibrations
            .iter()
            .map(|c| (c.sensor_id, c.temperature, c.data.as_str()))
            .collect();
        assert_eq!(ids, [(1, 24, "AbC="), (3, -5, "xyz")]);
    }

    #[test]
    fn log_message() {
        let message = parse_text(
            r#"{"status":"log","level":"ERROR","timestamp":7,"module":"rss","log":"boom"}"#,
        );
        let Message::Log(log) = message else {
            panic!("expected log, got {message:?}");
        };
        assert_eq!((log.level.as_str(), log.timestamp), ("ERROR", 7));
        assert_eq!((log.module.as_str(), log.log.as_str()), ("rss", "boom"));
    }

    #[test]
    fn status_messages() {
        assert!(matches!(
            parse_text(r#"{"status":"start"}"#),
            Message::Started
        ));
        assert!(matches!(
            parse_text(r#"{"status":"stop"}"#),
            Message::Stopped
        ));
        assert!(matches!(
            parse_text(r#"{"status":"ok","message":"set baudrate"}"#),
            Message::BaudrateSet
        ));
        assert!(matches!(
            parse_text(r#"{"status":"error","message":"bad"}"#),
            Message::Error(m) if m == "bad"
        ));
        assert!(matches!(
            parse_text(r#"{"result_info":[],"payload_size":0}"#),
            Message::EmptyResult
        ));
    }

    #[test]
    fn sensor_info() {
        let message = parse_text(r#"{"sensor_info":[{"connected":true,"serial":"X"}]}"#);
        let Message::SensorInfo(infos) = message else {
            panic!("expected sensor info, got {message:?}");
        };
        assert!(infos[0].connected);
    }
}
