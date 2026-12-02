//! The text of an RSS error, without the float formatter.

use core::fmt;

use a121_rss::Error;

/// The text of a sensor error for the host and the log.
///
/// It does not use the `Display` of [`Error`]: the config error text formats floats, and
/// the `core` float formatter does not fit into the flash (see `xm125_fw::decimal`). The
/// client checks the same config rules before it sends a setup.
pub struct ErrorText(pub Error);

impl fmt::Display for ErrorText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0 {
            Error::AlreadyInitialized => f.write_str("RSS is initialized already"),
            Error::Config(_) => f.write_str("invalid sensor config"),
            Error::InvalidParameter(name) => write!(f, "invalid detector parameter: {name}"),
            Error::Rss(operation) => write!(f, "RSS call failed: {operation:?}"),
            Error::Spi => f.write_str("SPI transfer failed"),
            Error::Pin => f.write_str("sensor pin failed"),
            Error::InterruptTimeout => f.write_str("sensor interrupt timeout"),
            Error::BufferMisaligned => f.write_str("buffer is not aligned to 8 bytes"),
            Error::BufferTooSmall {
                required,
                available,
            } => write!(
                f,
                "config needs {required} bytes of buffer, the firmware has {available}"
            ),
            Error::InvalidFrame => f.write_str("RSS returned an invalid frame"),
        }
    }
}
