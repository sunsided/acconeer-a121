# Changelog

## Unreleased

## 0.3.1 (2026-12-08)

### Changed

- Extract radar-dsp from a121-dsp ([#48](https://github.com/sunsided/acconeer-a121/pull/48))

### Changed

- `fft`, `grid` (`Grid`), `cfar` and `integrate` moved into the new hardware-independent
  `radar-dsp` crate. `a121-dsp` re-exports `cfar`, `grid`, `integrate` and `Grid`, so the
  public API is unchanged.

## 0.3.0 (2026-12-03)

### Breaking

- Built on `a121` 0.3.0, which moves to `heapless` 0.9.4: the `a121` types in the public
  API (`Metadata`, `SensorConfig`, `SessionConfig`) carry `heapless` 0.9 vectors (#40).

### Added

- `compensation`: temperature factors, the loopback distance offset, the loopback phase
  reference, phase-jitter compensation of the direct leakage, and `CoherentBackground`, a
  coherent background estimator and subtractor for sweep-major frames. Ports of exptool
  7.18.2, golden-tested against it. The distance processor and the vibration app use it (#36).
- `bilateration`: port of exptool's bilateration processor. Positions in the plane from the
  distance detector results of two sensors, with a Kalman filter per track and objects
  without a counterpart. Golden-tested against exptool 7.18.2 (#34).
- `bilateration::TimeMatcher`: pairs the results of two independent sources (two
  Exploration Servers, two XM125 I²C distance apps) by time within a tolerance (#34).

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
