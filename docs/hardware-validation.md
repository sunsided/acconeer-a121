# Hardware validation backlog

Changes merged without a hardware run. Each entry lists the check to do on real hardware
and where it came from. Remove an entry once it passes; open an issue or PR if it fails.

Hardware: XE125 (XM125, PB41 v1.2) over USB, Arduino MKR WiFi 1010 as I²C host.

## Pending

### Multi-sensor sessions (#7)

Firmware: stock Exploration Server.

- [ ] `radar-gui` runs live against the XE125 as before (needs a screen).
- [ ] Not testable here: a real multi-sensor server (needs a board with several A121s, such as an XE121).
  Coverage relies on the scripted-server test in `crates/a121/tests/session.rs`.

### `a121-rss` (#8)

Needs the M3 firmware (`firmware/xm125-fw`) on the XM125's STM32L431. This replaces the
stock firmware, so schedule it for when someone is at the bench.

- [ ] The firmware links against `libacconeer_a121.a` (first time the bindings are linked).
- [ ] The RSS log callback prints sensible messages. The crate types the variadic C log function
  as a 3-argument function, which is sound on ARM AAPCS but not yet run.
- [ ] RSS frees memory through `mem_free` with the pointers `mem_alloc` handed out (allocator header).
- [ ] Calibration, prepare, measure and read give frames that match the Exploration Server on a
  fixed reflector.
- [ ] Assembly test passes all six tests on a healthy module.
- [ ] Hibernate and wake keep producing valid frames.

## Done

- 2026-12-01, #7, stock Exploration Server (RSS a121-v1.14.0):
  - The `dump` example streams single-sensor frames (16 sweeps × 120 points, 26 °C).
  - `radar-tui` ran live with `--record`.
  - A version 2 recording replays.
  - A version 1 recording made with the pre-#7 binary replays.
