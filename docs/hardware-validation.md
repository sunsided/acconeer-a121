# Hardware validation backlog

Changes merged without a hardware run. Each entry lists the check to do on real hardware
and where it came from. Remove an entry once it passes; open an issue or PR if it fails.

Hardware: XE125 (XM125, PB41 v1.2) over USB, Arduino MKR WiFi 1010 as I²C host.

## Pending

### Multi-sensor sessions (#7)

Firmware: stock Exploration Server.

- [ ] `cargo run -p a121 --example dump --features exploration -- /dev/ttyACM0` still streams
  single-sensor frames of the expected shape (regression of the `setup_single` path).
- [ ] `radar-tui` and `radar-gui` run live against the XE125 as before.
- [ ] Record a session with `radar` and replay it (format version 2).
- [ ] Replay a recording made before #7 (format version 1).
- [ ] Not testable here: a real multi-sensor server (needs a board with several A121s, such as an XE121).
  Coverage relies on the scripted-server test in `crates/a121/tests/session.rs`.
