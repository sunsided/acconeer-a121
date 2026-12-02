//! Encoding of the JSON header lines that the server sends to the client.
//!
//! Each function writes one header line, newline included. A result header announces a
//! binary payload with `payload_size`; the caller writes the payload right after the line.
//! The keys are the ones that the `a121` client decodes (`exploration/protocol.rs`).

use core::fmt::{self, Display, Write};

use a121::{Metadata, ResultInfo};

use crate::decimal;

/// Size of one IQ point in the result payload: two little-endian `i16` values.
pub const BYTES_PER_POINT: usize = 4;

/// The content of the `get_system_info` answer.
#[derive(Debug, Clone, Copy)]
pub struct SystemInfo<'a> {
    /// The RSS library version, for example `a121-v1.14.0`.
    pub rss_version: &'a str,
    /// The hardware name, for example `xm125`.
    pub hw: &'a str,
    /// Number of sensors on the board.
    pub sensor_count: u32,
    /// Number of [`ResultInfo::tick`] units per second.
    pub ticks_per_second: u32,
    /// The highest UART baud rate that `set_uart_baudrate` accepts.
    pub max_baudrate: u32,
}

/// Writes the `get_system_info` answer.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn system_info(w: &mut impl Write, info: &SystemInfo<'_>) -> fmt::Result {
    w.write_str("{\"system_info\":{\"rss_version\":")?;
    string(w, info.rss_version)?;
    w.write_str(",\"sensor\":\"a121\",\"hw\":")?;
    string(w, info.hw)?;
    writeln!(
        w,
        ",\"sensor_count\":{},\"ticks_per_second\":{},\"max_baudrate\":{}}}}}",
        info.sensor_count, info.ticks_per_second, info.max_baudrate
    )
}

/// Writes the `get_sensor_info` answer for one sensor.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn sensor_info(w: &mut impl Write, connected: bool) -> fmt::Result {
    writeln!(w, "{{\"sensor_info\":[{{\"connected\":{connected}}}]}}")
}

/// Writes the `setup` answer for one group with one sensor.
///
/// The tick period is 0, as on the stock XM125 server. The client takes the tick rate
/// from [`SystemInfo::ticks_per_second`].
///
/// # Errors
///
/// Returns the error of the writer.
pub fn setup(w: &mut impl Write, metadata: &Metadata) -> fmt::Result {
    write!(
        w,
        "{{\"tick_period\":0,\"metadata\":[[{{\"frame_data_length\":{},\"sweep_data_length\":{},",
        metadata.frame_data_length, metadata.sweep_data_length
    )?;
    w.write_str("\"subsweep_data_offset\":")?;
    list(w, &metadata.subsweep_data_offset)?;
    w.write_str(",\"subsweep_data_length\":")?;
    list(w, &metadata.subsweep_data_length)?;
    write!(
        w,
        ",\"calibration_temperature\":{},\"base_step_length_m\":",
        metadata.calibration_temperature
    )?;
    decimal::write(w, metadata.base_step_length_m)?;
    w.write_str(",\"max_sweep_rate\":")?;
    decimal::write(w, metadata.max_sweep_rate)?;
    if let Some(high_speed_mode) = metadata.high_speed_mode {
        write!(w, ",\"high_speed_mode\":{high_speed_mode}")?;
    }

    w.write_str("}]]}\n")
}

/// Writes the `start_streaming` answer.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn started(w: &mut impl Write) -> fmt::Result {
    w.write_str("{\"status\":\"start\"}\n")
}

/// Writes the `stop_streaming` answer.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn stopped(w: &mut impl Write) -> fmt::Result {
    w.write_str("{\"status\":\"stop\"}\n")
}

/// Writes the `set_uart_baudrate` answer. Change the baud rate after this line is sent.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn baudrate_set(w: &mut impl Write) -> fmt::Result {
    w.write_str("{\"status\":\"ok\",\"message\":\"set baudrate\"}\n")
}

/// Writes an error message. The client returns it as a server error.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn error(w: &mut impl Write, message: &impl Display) -> fmt::Result {
    w.write_str("{\"status\":\"error\",\"message\":\"")?;
    write!(Escaped(&mut *w), "{message}")?;
    w.write_str("\"}\n")
}

/// Writes the header of a result with one sensor. `payload_size` bytes follow it.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn result(w: &mut impl Write, info: &ResultInfo, payload_size: usize) -> fmt::Result {
    writeln!(
        w,
        "{{\"result_info\":[[{{\"tick\":{},\"data_saturated\":{},\"frame_delayed\":{},\
         \"calibration_needed\":{},\"temperature\":{}}}]],\"payload_size\":{payload_size}}}",
        info.tick,
        info.data_saturated,
        info.frame_delayed,
        info.calibration_needed,
        info.temperature
    )
}

/// Writes `values` as a JSON array of numbers.
fn list(w: &mut impl Write, values: &[u32]) -> fmt::Result {
    w.write_char('[')?;
    for (index, value) in values.iter().enumerate() {
        if index > 0 {
            w.write_char(',')?;
        }

        write!(w, "{value}")?;
    }

    w.write_char(']')
}

/// Writes `text` as an escaped JSON string with quotes.
pub(crate) fn string(w: &mut impl Write, text: &str) -> fmt::Result {
    w.write_char('"')?;
    Escaped(&mut *w).write_str(text)?;
    w.write_char('"')
}

/// A writer that escapes the text for the inside of a JSON string.
pub(crate) struct Escaped<'a, W>(pub(crate) &'a mut W);

impl<W: Write> Write for Escaped<'_, W> {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        for c in text.chars() {
            match c {
                '"' => self.0.write_str("\\\"")?,
                '\\' => self.0.write_str("\\\\")?,
                c if c.is_control() => write!(self.0, "\\u{:04x}", u32::from(c))?,
                c => self.0.write_char(c)?,
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn error_text_is_escaped() {
        let mut line = String::new();
        error(&mut line, &"bad \"cmd\"\n").unwrap();
        assert_eq!(
            line,
            "{\"status\":\"error\",\"message\":\"bad \\\"cmd\\\"\\u000a\"}\n"
        );
        assert!(serde_json::from_str::<serde_json::Value>(&line).is_ok());
    }
}
