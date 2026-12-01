# A121 Exploration Server client

Client for the Acconeer A121 Exploration Server, the stock firmware that streams raw IQ
frames to a host. Works over serial (the XE125's USB port or a UART) and TCP.

```rust,no_run
use a121::SensorConfig;
use a121_exploration::Client;

let mut client = Client::open_serial("/dev/ttyUSB0")?;
client.setup(&SensorConfig::default(), None)?;
client.start()?;
let measurement = client.next_measurement()?;
println!("{} sweeps", measurement.frame().num_sweeps());
client.stop()?;
# Ok::<(), a121_exploration::Error>(())
```

On serial links the client resets the server with a UART break, raises the baud rate to the
server's maximum and uses RTS/CTS flow control.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
