# Hardware validation backlog

Changes merged without a hardware run. Each entry lists the check to do on real hardware
and where it came from. Remove an entry once it passes; open an issue or PR if it fails.

Hardware: XE125 (XM125, PB41 v1.2) over USB, Arduino MKR WiFi 1010 as I²C host.

## Pending

### Exploration Server client gaps (M4)

Firmware: stock Exploration Server, XE125 on `/dev/ttyUSB0`.

- [ ] Connect with `cargo run -p a121 --example dump --features exploration -- /dev/ttyUSB0`.
  The system info shows `"sensor":"a121"` and an RSS version that parses (for example
  `a121-v1.14.0`). The sensor list has sensor 1 connected.
- [ ] Sensor check: connect to a server with the sensor not detected (if a board without a
  working sensor is at hand). Expect `Error::NoSensor`, not a hang or a setup error.
- [ ] Baud rate: `open_serial` raises the rate to `max_baudrate` and streams frames.
  `set_baud_rate(9600)` and `set_baud_rate(max + 1)` fail with `Error::BaudRate` and the
  link keeps working.
- [ ] Calibration reuse across two setups: `setup` once, store `client.calibrations()`
  (expect one entry for sensor 1 with a plausible temperature), then
  `setup_with_calibrations` with the stored entry. The second setup succeeds, the frames
  look the same, and `calibration_needed` stays `false`.
- [ ] Server error context: set up a config the server rejects (for example a too large
  `num_points`). The `Error::Server` text carries the RSS error log in parentheses, and
  `take_logs()` returns the log lines.
- [ ] Link timeout: stream with `update_rate` 0.2 Hz (5 s period) for a few frames. No
  timeout occurs (the link timeout is 8.5 s), and the link is back at 2 s after `stop`.
- [ ] Not practical here: a run past the u32 tick wrap. At 1000 ticks per second the wrap
  comes after about 49.7 days. Coverage relies on the unit tests of `a121::TickUnwrapper`
  and the scripted-server test in `crates/a121/tests/session.rs`.
- [ ] Not testable here: the older-server fallbacks. They need a server with RSS before
  1.9.1; coverage relies on the version-gate tests.

### Multi-sensor sessions (#7)

Firmware: stock Exploration Server.

- [ ] `cargo run -p a121 --example dump --features exploration -- /dev/ttyACM0` still streams
  single-sensor frames of the expected shape (regression of the `setup_single` path).
- [ ] `radar-tui` and `radar-gui` run live against the XE125 as before.
- [ ] Record a session with `radar` and replay it (format version 2).
- [ ] Replay a recording made before #7 (format version 1).
- [ ] Not testable here: a real multi-sensor server (needs a board with several A121s, such as an XE121).
  Coverage relies on the scripted-server test in `crates/a121/tests/session.rs`.
