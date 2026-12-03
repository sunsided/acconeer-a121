# Changelog

## Unreleased

## 0.3.0 (2026-12-03)

### Added

- Add release-plz and crates.io trusted publishing ([#39](https://github.com/sunsided/acconeer-a121/pull/39))
- Add compensation techniques to a121-dsp (M10) ([#36](https://github.com/sunsided/acconeer-a121/pull/36))
- Add a CI baseline ([#33](https://github.com/sunsided/acconeer-a121/pull/33))

### Changed

- Upgrade heapless to 0.9.4 and check semver in CI ([#40](https://github.com/sunsided/acconeer-a121/pull/40))
- Prepare for two sensors: bilateration and multi-sensor recording ([#34](https://github.com/sunsided/acconeer-a121/pull/34))

### Breaking

- Built on the `a121` release that moves to `heapless` 0.9.4: the `a121` types in the public
  API (`Metadata`, `SensorConfig`, `SessionConfig`) carry `heapless` 0.9 vectors.

### Added

- `compensation`: temperature factors, the loopback distance offset, the loopback phase
  reference, phase-jitter compensation of the direct leakage, and `CoherentBackground`, a
  coherent background estimator and subtractor for sweep-major frames. Ports of exptool
  7.18.2, golden-tested against it. The distance processor and the vibration app use it.
- `bilateration`: port of exptool's bilateration processor. Positions in the plane from the
  distance detector results of two sensors, with a Kalman filter per track and objects
  without a counterpart. Golden-tested against exptool 7.18.2.
- `bilateration::TimeMatcher`: pairs the results of two independent sources (two
  Exploration Servers, two XM125 I²C distance apps) by time within a tolerance.

## 0.2.0 (2026-12-02)

### Breaking

- `no_std` + `alloc`, with `std` as the default feature (#23).
- CFAR estimates noise as the median of the whole map: `ca_cfar_2d` became `os_cfar_2d`, and
  `CfarConfig` keeps only `threshold_db` and `peaks_only` (#12).

### Fixed

- The presence inter-frame timeout scaled the previous frame's score instead of the new one
  (#12).

### Added

Native ports of the Acconeer Exploration Tool (exptool) 7.18.2 algorithms, golden-tested
against exptool:

- Distance and speed detectors, with the shared `algo` helpers (#15).
- Phase tracking, breathing and vibration (#17).
- Presence detector config translation, touchless button, tank level, waste level and smart
  presence (#19).
- Parking, hand motion, surface velocity and cargo (#21).
- Obstacle detection, with its Kalman tracking on `minikalman` (#25, #27).

## 0.1.0

First release.
