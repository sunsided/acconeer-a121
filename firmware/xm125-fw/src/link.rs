//! The host link: command lines in, header lines, payloads and log lines out, over the
//! UART.
//!
//! The waiting log lines of [`crate::uart_log`] go out before each new header line, never
//! inside a header line or a result payload.

use core::fmt;

use a121::Iq;
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{self, Uart};
use embedded_hal_nb::serial::Read;
use xm125_fw::command::{self, Command, ParseError};
use xm125_fw::log::{FIRMWARE_MODULE, Framer, Level};

use crate::uart_log;

/// Baud rate after reset. The client resets the server with a UART break and then talks
/// at this rate.
pub const DEFAULT_BAUDRATE: u32 = 115_200;

/// Highest baud rate that `set_uart_baudrate` accepts, as on the stock XM125 server.
pub const MAX_BAUDRATE: u32 = 2_000_000;

/// Lowest baud rate that `set_uart_baudrate` accepts.
const MIN_BAUDRATE: u32 = 9_600;

/// Capacity of the command line buffer in bytes. A setup line with four subsweeps has
/// about 1.3 KiB.
const LINE_CAPACITY: usize = 2048;

/// The UART to the host and the buffer of the command line that it receives.
pub struct Link {
    /// The host UART with RTS/CTS flow control.
    uart: Uart<'static, Blocking>,
    /// The message boundaries of the header text, for the log lines.
    framer: Framer,
    /// The bytes of the current line, without the newline.
    line: heapless::Vec<u8, LINE_CAPACITY>,
    /// The current line is longer than [`LINE_CAPACITY`]. Its bytes are dropped up to
    /// the newline.
    overflow: bool,
}

impl Link {
    /// Wraps the host UART.
    pub fn new(uart: Uart<'static, Blocking>) -> Self {
        Self {
            uart,
            framer: Framer::new(),
            line: heapless::Vec::new(),
            overflow: false,
        }
    }

    /// Reads the received bytes and returns a command when a line is complete.
    ///
    /// Returns `None` when no complete line is there yet. Never blocks. A UART break
    /// (framing error) resets the MCU, as on the stock server.
    pub fn poll_command(&mut self) -> Option<Result<Command, ParseError>> {
        loop {
            let byte = match self.uart.read() {
                Ok(byte) => byte,
                Err(nb::Error::WouldBlock) => return None,
                Err(nb::Error::Other(error)) => {
                    self.handle_rx_error(error);
                    continue;
                }
            };

            if let Some(command) = self.push(byte) {
                return Some(command);
            }
        }
    }

    /// Waits until a command line is complete and returns its command.
    pub fn read_command(&mut self) -> Result<Command, ParseError> {
        loop {
            if let Some(command) = self.poll_command() {
                return command;
            }
        }
    }

    /// Sends the IQ points of a frame as little-endian `(i16, i16)` pairs.
    ///
    /// Call it right after the result header line: the payload goes out without log
    /// lines in it.
    pub fn write_iq(&mut self, points: &[Iq]) {
        // Batches points so the UART gets a few large writes instead of one per point.
        let mut chunk = [0_u8; 64];
        for points in points.chunks(chunk.len() / 4) {
            for (bytes, point) in chunk.as_chunks_mut::<4>().0.iter_mut().zip(points) {
                let [re0, re1] = point.re.to_le_bytes();
                let [im0, im1] = point.im.to_le_bytes();
                *bytes = [re0, re1, im0, im1];
            }
            write_all(&mut self.uart, &chunk[..points.len() * 4]);
        }
    }

    /// Checks that `baudrate` is in the supported range.
    ///
    /// # Errors
    ///
    /// Returns [`BaudrateError`] if it is not.
    pub fn check_baudrate(baudrate: u32) -> Result<(), BaudrateError> {
        if (MIN_BAUDRATE..=MAX_BAUDRATE).contains(&baudrate) {
            Ok(())
        } else {
            Err(BaudrateError)
        }
    }

    /// Waits until all bytes are sent, then changes the baud rate.
    ///
    /// # Errors
    ///
    /// Returns [`BaudrateError`] if the rate is outside the supported range or the UART
    /// cannot make it. The rate then stays.
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), BaudrateError> {
        Self::check_baudrate(baudrate)?;
        if let Err(error) = self.uart.blocking_flush() {
            defmt::warn!("UART flush failed: {}", error);
        }

        self.uart.set_baudrate(baudrate).map_err(|_| BaudrateError)
    }

    /// Adds `byte` to the line. Returns the decoded command at the end of a line.
    fn push(&mut self, byte: u8) -> Option<Result<Command, ParseError>> {
        if byte == b'\n' {
            let result = if self.overflow {
                Err(ParseError::TooLong)
            } else {
                command::parse(&self.line)
            };
            self.line.clear();
            self.overflow = false;

            return Some(result);
        }

        if self.line.push(byte).is_err() {
            self.overflow = true;
        }

        None
    }

    /// Handles a receive error. A framing error is a break from the host: reset.
    fn handle_rx_error(&mut self, error: usart::Error) {
        if error == usart::Error::Framing {
            defmt::info!("UART break: reset");
            cortex_m::peripheral::SCB::sys_reset();
        }

        // The rest of the line then fails to decode, and the host gets an error message.
        defmt::warn!("UART receive error: {}; line dropped", error);
        uart_log::push(
            Level::Warning,
            FIRMWARE_MODULE,
            format_args!("UART receive error {error:?}; line dropped"),
        );
        self.line.clear();
        self.overflow = false;
    }
}

impl fmt::Write for Link {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let Self { uart, framer, .. } = self;
        framer.write_header(&mut UartWriter(uart), text, uart_log::write_pending)
    }
}

/// The host UART as a text writer, without message framing.
pub struct UartWriter<'a>(pub &'a mut Uart<'static, Blocking>);

impl fmt::Write for UartWriter<'_> {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        write_all(self.0, text.as_bytes());

        Ok(())
    }
}

/// Sends `bytes` to the host. Blocks while the host holds CTS.
///
/// A failed write goes to defmt only: the UART log cannot report its own UART.
fn write_all(uart: &mut Uart<'static, Blocking>, bytes: &[u8]) {
    if let Err(error) = uart.blocking_write(bytes) {
        defmt::warn!("UART write failed: {}", error);
    }
}

/// The requested baud rate is not supported.
#[derive(Debug, Clone, Copy)]
pub struct BaudrateError;

impl fmt::Display for BaudrateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "baud rate not supported; use {MIN_BAUDRATE} to {MAX_BAUDRATE}"
        )
    }
}
