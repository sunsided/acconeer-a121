//! The system information that the server reports on connect.

use serde_json::{Map, Value};

use super::{Error, RssVersion};

/// System information that the server reports on connect.
#[derive(Debug, Clone)]
pub struct SystemInfo {
    /// All keys as the server sends them. The key set depends on the server version.
    pub raw: Map<String, Value>,
}

impl SystemInfo {
    /// Returns the RSS (radar system software) version, for example `a121-v1.8.0`.
    #[must_use]
    pub fn rss_version(&self) -> Option<&str> {
        self.text("rss_version")
    }

    /// Parses [`SystemInfo::rss_version`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::Protocol`] if the key is missing, and the errors of
    /// [`RssVersion::parse`].
    pub fn parsed_rss_version(&self) -> Result<RssVersion, Error> {
        let text = self
            .rss_version()
            .ok_or_else(|| Error::Protocol("system info has no rss_version".into()))?;

        RssVersion::parse(text)
    }

    /// Returns the sensor generation, `a121` for this client.
    #[must_use]
    pub fn sensor(&self) -> Option<&str> {
        self.text("sensor")
    }

    /// Returns the number of sensor slots of the board. Not all slots must have a sensor.
    #[must_use]
    pub fn sensor_count(&self) -> Option<u32> {
        self.number("sensor_count")
    }

    /// Returns the number of [`ResultInfo::tick`](crate::ResultInfo::tick) units per second.
    #[must_use]
    pub fn ticks_per_second(&self) -> Option<u32> {
        self.number("ticks_per_second")
    }

    /// Returns the hardware (board) name, for example `xm125`.
    #[must_use]
    pub fn hw(&self) -> Option<&str> {
        self.text("hw")
    }

    /// Returns the highest UART baud rate the server supports.
    #[must_use]
    pub fn max_baudrate(&self) -> Option<u32> {
        self.number("max_baudrate")
    }

    /// Returns a text value. `None` if the key is missing or not a string.
    fn text(&self, key: &str) -> Option<&str> {
        self.raw.get(key).and_then(Value::as_str)
    }

    /// Returns a number value. `None` if the key is missing or not a `u32`.
    fn number(&self, key: &str) -> Option<u32> {
        let value = self.raw.get(key).and_then(Value::as_u64)?;
        u32::try_from(value).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_accessors() {
        let Value::Object(raw) = serde_json::json!({
            "rss_version": "a121-v1.14.0",
            "sensor": "a121",
            "sensor_count": 5,
            "ticks_per_second": 1_000_000,
            "hw": "xm125",
            "max_baudrate": 2_000_000,
        }) else {
            panic!("the test value is an object");
        };
        let info = SystemInfo { raw };

        assert_eq!(info.rss_version(), Some("a121-v1.14.0"));
        assert_eq!(
            info.parsed_rss_version().unwrap(),
            RssVersion::new(1, 14, 0)
        );
        assert_eq!(info.sensor(), Some("a121"));
        assert_eq!(info.sensor_count(), Some(5));
        assert_eq!(info.ticks_per_second(), Some(1_000_000));
        assert_eq!(info.hw(), Some("xm125"));
        assert_eq!(info.max_baudrate(), Some(2_000_000));
    }

    #[test]
    fn missing_keys_are_none() {
        let info = SystemInfo { raw: Map::new() };
        assert_eq!(info.sensor(), None);
        assert_eq!(info.hw(), None);
        assert!(matches!(info.parsed_rss_version(), Err(Error::Protocol(_))));
    }
}
