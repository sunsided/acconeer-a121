//! Byte transports to the Exploration Server.

use std::io::{self, Read, Write};
use std::net::TcpStream;

/// A bidirectional byte stream to the Exploration Server.
pub trait Link: Read + Write {
    /// Changes the baud rate of the link.
    ///
    /// Links without a baud rate (TCP, test doubles) keep the default, which does nothing.
    ///
    /// # Errors
    ///
    /// Returns an error if the link cannot change its baud rate.
    fn set_baud_rate(&mut self, baud_rate: u32) -> io::Result<()> {
        let _ = baud_rate;
        Ok(())
    }
}

impl Link for Box<dyn serialport::SerialPort> {
    fn set_baud_rate(&mut self, baud_rate: u32) -> io::Result<()> {
        serialport::SerialPort::set_baud_rate(self.as_mut(), baud_rate).map_err(io::Error::from)
    }
}

impl Link for TcpStream {}
