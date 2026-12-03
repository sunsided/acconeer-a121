# Changelog

## Unreleased

## 0.3.0 (2026-12-03)

### Added

- Add release-plz and crates.io trusted publishing ([#39](https://github.com/sunsided/acconeer-a121/pull/39))

### Changed

- Upgrade heapless to 0.9.4 and check semver in CI ([#40](https://github.com/sunsided/acconeer-a121/pull/40))

### Breaking

- Upgrade `heapless` from 0.8 to 0.9.4, which fixes RUSTSEC-2026-0574 to -0582. The bounded
  vectors in the public API (`SessionConfig::groups`, `SensorGroup`, `SensorConfig::subsweeps`,
  `SubsweepValues` in `Metadata`) are now `heapless` 0.9 types. Code that names them must use
  `heapless` 0.9; `Vec::from_slice` and `extend_from_slice` fail with
  `heapless::CapacityError` instead of `()`. The minimum Rust version stays 1.88.

## 0.2.0 (2026-12-02)

### Breaking

- `Client::setup` takes a `SessionConfig`; the single-sensor path is `Client::setup_single`.
- A `Measurement` holds one `SensorResult` per group and sensor; `Measurement::info()` is a
  method.
- `Client::sensor_info()` returns the list read on connect (`&self -> &[SensorInfo]`).
- `exploration::Error`: `Config` became `Session(SessionError)`; new `Unsupported`, `NoSensor`
  and `BaudRate` variants.
- Empty result messages are an error, as in exptool.
- `connect` also reads the sensor info and requires `sensor == "a121"`, a parsable RSS version
  and a connected sensor.

### Added

- `SessionConfig` with groups and several sensors per group, validated (#7).
- Calibration reuse: `Client::calibrations()` and `Client::setup_with_calibrations()` (#10).
- Server log lines are kept (`Client::take_logs`) and the last RSS error log is added to
  `Error::Server` (#10).
- `RssVersion` parsing with exptool's feature gates for older servers (#10).
- `TickUnwrapper` (no_std) and `SensorResult::unwrapped_tick` (#10).
- The link timeout follows the session's update rate (#10).
- Typed `SystemInfo` accessors; `set_baud_rate` checks the server's range (#10).

## 0.1.0

First release.
