//! Decoding of the command lines that an Exploration Server client sends.
//!
//! The host sends one JSON object per line, for example `{"cmd":"start_streaming"}`. The
//! key names and value spellings follow the `a121` client (`exploration/wire.rs`).

use a121::{
    IdleState, MAX_GROUPS, MAX_SENSORS_PER_GROUP, MAX_SUBSWEEPS, Prf, Profile, SensorConfig,
    SubsweepConfig,
};
use serde::{Deserialize, Deserializer};

use crate::decimal;

/// The ID of the only sensor on the XM125.
pub const SENSOR_ID: u8 = 1;

/// Capacity of the decode buffer in bytes: a long setup line plus the quotes that
/// [`quote_floats`] adds.
const DECODE_CAPACITY: usize = 2560;

/// A decoded command.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// `get_system_info`: report versions, tick rate and the highest baud rate.
    GetSystemInfo,
    /// `get_sensor_info`: report which sensors answer.
    GetSensorInfo,
    /// `setup`: configure the sensor.
    Setup(Setup),
    /// `start_streaming`: send frames until `stop_streaming`.
    StartStreaming,
    /// `stop_streaming`: stop sending frames.
    StopStreaming,
    /// `set_uart_baudrate`: change the UART baud rate after the answer.
    SetUartBaudrate(u32),
}

/// The content of a `setup` command for one sensor.
#[derive(Debug, Clone, PartialEq)]
pub struct Setup {
    /// The sensor config. Not validated yet: the RSS wrapper validates it on prepare.
    pub config: SensorConfig,
    /// The highest frame rate the server sends, in hertz. `None` sends frames as fast as
    /// the sensor measures them.
    pub update_rate: Option<f32>,
}

/// Why a command line cannot be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    /// The line is longer than the receive buffer.
    TooLong,
    /// The line is not a JSON object with a `cmd` string.
    Json,
    /// The `cmd` value is not a known command.
    UnknownCommand,
    /// A command has missing or wrong fields.
    InvalidFields,
    /// The setup has more than one group or more than one sensor.
    UnsupportedSession,
    /// The setup names a sensor ID other than [`SENSOR_ID`].
    UnknownSensor,
    /// A subsweep has a profile number outside 1 to 5.
    InvalidProfile,
}

impl ParseError {
    /// Returns the text for the error message to the host.
    #[must_use]
    pub fn message(self) -> &'static str {
        match self {
            Self::TooLong => "command line too long",
            Self::Json => "command is not a JSON object with a cmd key",
            Self::UnknownCommand => "unknown command",
            Self::InvalidFields => "command has missing or invalid fields",
            Self::UnsupportedSession => "this server supports one group with one sensor",
            Self::UnknownSensor => "unknown sensor ID; the XM125 has sensor 1 only",
            Self::InvalidProfile => "profile must be 1 to 5",
        }
    }
}

/// The part of every command line that names the command.
#[derive(Deserialize)]
struct Header<'a> {
    /// The command name.
    cmd: &'a str,
}

/// The fields of `set_uart_baudrate`.
#[derive(Deserialize)]
struct BaudrateDto {
    /// The new baud rate in bits per second.
    baudrate: u32,
}

/// The fields of `setup`.
#[derive(Deserialize)]
struct SetupDto {
    /// The sensors per group, in the order of the session config.
    groups: heapless::Vec<heapless::Vec<EntryDto, MAX_SENSORS_PER_GROUP>, MAX_GROUPS>,
    /// See [`Setup::update_rate`].
    #[serde(default)]
    update_rate: Option<Float>,
}

/// One sensor of a group.
#[derive(Deserialize)]
struct EntryDto {
    /// The sensor ID, starting at 1.
    sensor_id: u8,
    /// The sensor config.
    config: SensorConfigDto,
}

/// Wire form of [`SensorConfig`]. A rate of `0.0` means "not set".
#[derive(Deserialize)]
struct SensorConfigDto {
    /// See [`SensorConfig::sweep_rate`].
    sweep_rate: Float,
    /// See [`SensorConfig::frame_rate`].
    frame_rate: Float,
    /// See [`SensorConfig::continuous_sweep_mode`].
    continuous_sweep_mode: bool,
    /// See [`SensorConfig::double_buffering`].
    double_buffering: bool,
    /// See [`SensorConfig::inter_frame_idle_state`].
    inter_frame_idle_state: IdleStateDto,
    /// See [`SensorConfig::inter_sweep_idle_state`].
    inter_sweep_idle_state: IdleStateDto,
    /// See [`SensorConfig::sweeps_per_frame`].
    sweeps_per_frame: u16,
    /// See [`SensorConfig::subsweeps`].
    subsweeps: heapless::Vec<SubsweepDto, MAX_SUBSWEEPS>,
}

/// Wire form of [`SubsweepConfig`].
#[derive(Deserialize)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "the fields mirror the wire keys one to one"
)]
struct SubsweepDto {
    /// See [`SubsweepConfig::start_point`].
    start_point: i32,
    /// See [`SubsweepConfig::num_points`].
    num_points: u16,
    /// See [`SubsweepConfig::step_length`].
    step_length: u16,
    /// The profile number, 1 to 5.
    profile: u8,
    /// See [`SubsweepConfig::hwaas`].
    hwaas: u16,
    /// See [`SubsweepConfig::receiver_gain`].
    receiver_gain: u8,
    /// See [`SubsweepConfig::enable_tx`].
    enable_tx: bool,
    /// See [`SubsweepConfig::enable_loopback`].
    enable_loopback: bool,
    /// See [`SubsweepConfig::phase_enhancement`].
    phase_enhancement: bool,
    /// See [`SubsweepConfig::iq_imbalance_compensation`]. Old clients do not send it.
    #[serde(default)]
    iq_imbalance_compensation: bool,
    /// See [`SubsweepConfig::prf`].
    prf: PrfDto,
}

/// Wire names of [`IdleState`].
#[derive(Deserialize)]
enum IdleStateDto {
    /// [`IdleState::DeepSleep`].
    #[serde(rename = "deep_sleep")]
    DeepSleep,
    /// [`IdleState::Sleep`].
    #[serde(rename = "sleep")]
    Sleep,
    /// [`IdleState::Ready`].
    #[serde(rename = "ready")]
    Ready,
}

/// Wire names of [`Prf`].
#[derive(Deserialize)]
enum PrfDto {
    /// [`Prf::Prf19_5MHz`].
    #[serde(rename = "19_5_MHz")]
    P19_5,
    /// [`Prf::Prf15_6MHz`].
    #[serde(rename = "15_6_MHz")]
    P15_6,
    /// [`Prf::Prf13_0MHz`].
    #[serde(rename = "13_0_MHz")]
    P13_0,
    /// [`Prf::Prf8_7MHz`].
    #[serde(rename = "8_7_MHz")]
    P8_7,
    /// [`Prf::Prf6_5MHz`].
    #[serde(rename = "6_5_MHz")]
    P6_5,
    /// [`Prf::Prf5_2MHz`].
    #[serde(rename = "5_2_MHz")]
    P5_2,
}

/// Decodes one command line. A trailing newline is allowed.
///
/// # Errors
///
/// Returns a [`ParseError`] that says why the line is not a supported command.
pub fn parse(line: &[u8]) -> Result<Command, ParseError> {
    let mut quoted = heapless::Vec::new();
    quote_floats(line.trim_ascii_end(), &mut quoted)?;
    let line = quoted.as_slice();

    let (header, _) = serde_json_core::from_slice::<Header>(line).map_err(|_| ParseError::Json)?;
    match header.cmd {
        "get_system_info" => Ok(Command::GetSystemInfo),
        "get_sensor_info" => Ok(Command::GetSensorInfo),
        "start_streaming" => Ok(Command::StartStreaming),
        "stop_streaming" => Ok(Command::StopStreaming),
        "set_uart_baudrate" => {
            let (dto, _) = serde_json_core::from_slice::<BaudrateDto>(line)
                .map_err(|_| ParseError::InvalidFields)?;
            Ok(Command::SetUartBaudrate(dto.baudrate))
        }
        "setup" => parse_setup(line).map(Command::Setup),
        _ => Err(ParseError::UnknownCommand),
    }
}

/// A float value that [`quote_floats`] turned into a JSON string.
///
/// The `core` float parser does not fit into the flash (see [`decimal`]), so the decoder
/// reads float values as text and converts them with [`decimal::parse`].
struct Float(f32);

impl<'de> Deserialize<'de> for Float {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = <&str>::deserialize(deserializer)?;
        decimal::parse(text)
            .map(Float)
            .ok_or_else(|| serde::de::Error::custom("invalid number"))
    }
}

/// Copies `line` into `out` and puts quotes around each number with a fraction or an
/// exponent, so that the decoder reads it as a [`Float`] string.
///
/// Integers and the text inside strings stay as they are.
///
/// shortcut: a float field written as an integer (`"sweep_rate":5`) fails to decode; the
/// `a121` client always writes floats with a fraction. Quote by key if other clients need it.
///
/// # Errors
///
/// Returns [`ParseError::TooLong`] if `out` is full.
fn quote_floats(
    line: &[u8],
    out: &mut heapless::Vec<u8, DECODE_CAPACITY>,
) -> Result<(), ParseError> {
    let mut in_string = false;
    let mut escaped = false;
    let mut rest = line;

    while let Some((&byte, tail)) = rest.split_first() {
        if !in_string && (byte == b'-' || byte.is_ascii_digit()) {
            let end = rest
                .iter()
                .position(|b| !matches!(b, b'0'..=b'9' | b'.' | b'e' | b'E' | b'+' | b'-'))
                .unwrap_or(rest.len());
            let (number, tail) = rest.split_at(end);
            push_number(out, number)?;
            rest = tail;
            continue;
        }

        if in_string {
            in_string = escaped || byte != b'"';
            escaped = !escaped && byte == b'\\';
        } else {
            in_string = byte == b'"';
        }

        extend(out, &[byte])?;
        rest = tail;
    }

    Ok(())
}

/// Appends a number token to `out`, in quotes if it has a fraction or an exponent.
///
/// # Errors
///
/// Returns [`ParseError::TooLong`] if `out` is full.
fn push_number(
    out: &mut heapless::Vec<u8, DECODE_CAPACITY>,
    number: &[u8],
) -> Result<(), ParseError> {
    if !number.iter().any(|b| matches!(b, b'.' | b'e' | b'E')) {
        return extend(out, number);
    }

    extend(out, b"\"")?;
    extend(out, number)?;
    extend(out, b"\"")
}

/// Appends `bytes` to `out`.
///
/// # Errors
///
/// Returns [`ParseError::TooLong`] if `out` is full.
fn extend(out: &mut heapless::Vec<u8, DECODE_CAPACITY>, bytes: &[u8]) -> Result<(), ParseError> {
    out.extend_from_slice(bytes)
        .map_err(|()| ParseError::TooLong)
}

/// Decodes the fields of a `setup` line.
fn parse_setup(line: &[u8]) -> Result<Setup, ParseError> {
    let (dto, _) =
        serde_json_core::from_slice::<SetupDto>(line).map_err(|_| ParseError::InvalidFields)?;

    let [group] = dto.groups.as_slice() else {
        return Err(ParseError::UnsupportedSession);
    };
    let [entry] = group.as_slice() else {
        return Err(ParseError::UnsupportedSession);
    };
    if entry.sensor_id != SENSOR_ID {
        return Err(ParseError::UnknownSensor);
    }

    Ok(Setup {
        config: sensor_config(&entry.config)?,
        update_rate: dto
            .update_rate
            .map(|rate| rate.0)
            .filter(|rate| *rate > 0.0),
    })
}

/// Converts the wire form of a sensor config.
fn sensor_config(dto: &SensorConfigDto) -> Result<SensorConfig, ParseError> {
    let mut subsweeps = heapless::Vec::new();
    for subsweep in &dto.subsweeps {
        subsweeps
            .push(subsweep_config(subsweep)?)
            .map_err(|_| ParseError::InvalidFields)?;
    }

    Ok(SensorConfig {
        subsweeps,
        sweeps_per_frame: dto.sweeps_per_frame,
        sweep_rate: rate(&dto.sweep_rate),
        frame_rate: rate(&dto.frame_rate),
        continuous_sweep_mode: dto.continuous_sweep_mode,
        double_buffering: dto.double_buffering,
        inter_frame_idle_state: idle_state(&dto.inter_frame_idle_state),
        inter_sweep_idle_state: idle_state(&dto.inter_sweep_idle_state),
    })
}

/// Converts the wire form of a subsweep config.
fn subsweep_config(dto: &SubsweepDto) -> Result<SubsweepConfig, ParseError> {
    Ok(SubsweepConfig {
        start_point: dto.start_point,
        num_points: dto.num_points,
        step_length: dto.step_length,
        profile: Profile::from_number(dto.profile).ok_or(ParseError::InvalidProfile)?,
        hwaas: dto.hwaas,
        receiver_gain: dto.receiver_gain,
        enable_tx: dto.enable_tx,
        enable_loopback: dto.enable_loopback,
        phase_enhancement: dto.phase_enhancement,
        iq_imbalance_compensation: dto.iq_imbalance_compensation,
        prf: prf(&dto.prf),
    })
}

/// Converts a wire rate: `0.0` (the RSS sentinel) means "not set".
fn rate(hz: &Float) -> Option<f32> {
    (hz.0 != 0.0).then_some(hz.0)
}

/// Converts a wire idle state.
fn idle_state(dto: &IdleStateDto) -> IdleState {
    match dto {
        IdleStateDto::DeepSleep => IdleState::DeepSleep,
        IdleStateDto::Sleep => IdleState::Sleep,
        IdleStateDto::Ready => IdleState::Ready,
    }
}

/// Converts a wire PRF.
fn prf(dto: &PrfDto) -> Prf {
    match dto {
        PrfDto::P19_5 => Prf::Prf19_5MHz,
        PrfDto::P15_6 => Prf::Prf15_6MHz,
        PrfDto::P13_0 => Prf::Prf13_0MHz,
        PrfDto::P8_7 => Prf::Prf8_7MHz,
        PrfDto::P6_5 => Prf::Prf6_5MHz,
        PrfDto::P5_2 => Prf::Prf5_2MHz,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simple_commands() {
        assert_eq!(
            parse(b"{\"cmd\":\"get_system_info\"}\n"),
            Ok(Command::GetSystemInfo)
        );
        assert_eq!(
            parse(b"{\"cmd\":\"set_uart_baudrate\",\"baudrate\":2000000}\n"),
            Ok(Command::SetUartBaudrate(2_000_000))
        );
        assert_eq!(
            parse(b"{\"cmd\":\"reboot\"}"),
            Err(ParseError::UnknownCommand)
        );
        assert_eq!(parse(b"not json"), Err(ParseError::Json));
    }

    #[test]
    fn floats_get_quotes_outside_strings() {
        let mut out = heapless::Vec::new();
        quote_floats(br#"{"a":-1.5e-3,"b":"x\"1.5","c":[2,0.0]}"#, &mut out).unwrap();
        assert_eq!(
            out.as_slice(),
            br#"{"a":"-1.5e-3","b":"x\"1.5","c":[2,"0.0"]}"#
        );
    }

    #[test]
    fn setup_rejects_other_sensors() {
        let line = br#"{"cmd":"setup","groups":[[{"sensor_id":2,"config":{"sweep_rate":0.0,
            "frame_rate":0.0,"continuous_sweep_mode":false,"double_buffering":false,
            "inter_frame_idle_state":"deep_sleep","inter_sweep_idle_state":"ready",
            "sweeps_per_frame":1,"subsweeps":[]}}]]}"#;
        assert_eq!(parse(line), Err(ParseError::UnknownSensor));
    }
}
