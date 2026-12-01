# A121 radar SDK model

`no_std` model of the Acconeer A121 radar SDK: sensor and subsweep configuration with the
SDK's validation rules, frame metadata, result info and IQ frames. The types match
`acc_config_t`, `acc_processing_metadata_t` and `acc_processing_result_t` of the C SDK and
are shared by every transport: the Exploration Server client, I²C drivers and firmware.

```rust
use a121::{Profile, SensorConfig};

let mut config = SensorConfig::default();
config.sweeps_per_frame = 16;
config.subsweeps[0].profile = Profile::Profile1;
assert_eq!(config.validate(), Ok(()));
```

## Features

- `serde`: serialize configs, metadata and result info.
- `exploration` (needs `std`): client for the Exploration Server, the stock firmware that
  streams raw IQ frames to a host, over serial (the XE125's USB port or a UART) or TCP.

```rust,ignore
use a121::SensorConfig;
use a121::exploration::Client;

let mut client = Client::open_serial("/dev/ttyUSB0")?;
client.setup_single(&SensorConfig::default(), None)?;
client.start()?;
let measurement = client.next_measurement()?;
println!("{} sweeps", measurement.frame().num_sweeps());
client.stop()?;
```

For boards with more than one sensor, `Client::setup` takes a `SessionConfig` with groups of
sensors. Each `Measurement` then holds one frame per group and sensor.

On serial links the client resets the server with a UART break, raises the baud rate to the
server's maximum and uses RTS/CTS flow control.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer-a121) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
