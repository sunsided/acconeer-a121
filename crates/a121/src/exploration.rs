//! Client for the Acconeer A121 Exploration Server protocol (feature `exploration`).
//!
//! The Exploration Server is the stock firmware that streams raw A121 IQ frames to a
//! host. The XE125 board exposes it on USB (through a USB-to-UART bridge) and on its UART
//! header. Other boards expose it on TCP.
//!
//! The wire format follows the Acconeer Python Exploration Tool
//! (`acconeer.exptool.a121._core.communication`, Clear BSD license):
//!
//! - The host sends one JSON object per line, for example `{"cmd":"start_streaming"}\n`.
//! - The server answers with one JSON header per line. If the header has a
//!   `payload_size` key, exactly that many binary bytes follow the newline.
//! - A result payload holds the frames of all sensors as little-endian `(i16, i16)` IQ
//!   pairs: the groups in order, and the sensors in order within each group. Each frame
//!   has the `frame_data_length` of its metadata.
//!
//! ```mermaid
//! sequenceDiagram
//!     Host->>Server: get_system_info
//!     Server-->>Host: system_info
//!     Host->>Server: set_uart_baudrate (serial only)
//!     Server-->>Host: ok, set baudrate
//!     Host->>Server: setup (session config)
//!     Server-->>Host: metadata, tick_period
//!     Host->>Server: start_streaming
//!     Server-->>Host: start
//!     loop each frame
//!         Server-->>Host: result_info + payload
//!     end
//!     Host->>Server: stop_streaming
//!     Server-->>Host: stop
//! ```
mod client;
mod error;
mod link;
mod protocol;
mod wire;

pub use client::{Client, Measurement, SensorResult, SystemInfo};
pub use error::Error;
pub use link::Link;
pub use protocol::SensorInfo;

/// Sensor ID of the only sensor on an XM125 module.
pub const XM125_SENSOR_ID: u8 = 1;

/// Baud rate the Exploration Server uses after reset.
pub const DEFAULT_BAUDRATE: u32 = 115_200;
