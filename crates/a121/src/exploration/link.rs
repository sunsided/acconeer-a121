//! Byte transports to the Exploration Server.

use std::io::{self, Read, Write};
use std::net::TcpStream;
use std::time::Duration;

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

    /// Changes the read timeout of the link.
    ///
    /// The client calls it on start with a timeout that fits the frame period, and on stop
    /// with [`DEFAULT_TIMEOUT`](super::DEFAULT_TIMEOUT). Links without a timeout keep the
    /// default, which does nothing.
    ///
    /// # Errors
    ///
    /// Returns an error if the link cannot change its timeout.
    fn set_timeout(&mut self, timeout: Duration) -> io::Result<()> {
        let _ = timeout;
        Ok(())
    }
}

impl Link for Box<dyn serialport::SerialPort> {
    fn set_baud_rate(&mut self, baud_rate: u32) -> io::Result<()> {
        serialport::SerialPort::set_baud_rate(self.as_mut(), baud_rate).map_err(io::Error::from)
    }

    fn set_timeout(&mut self, timeout: Duration) -> io::Result<()> {
        serialport::SerialPort::set_timeout(self.as_mut(), timeout).map_err(io::Error::from)
    }
}

impl Link for TcpStream {
    fn set_timeout(&mut self, timeout: Duration) -> io::Result<()> {
        self.set_read_timeout(Some(timeout))
    }
}
