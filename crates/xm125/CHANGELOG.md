# Changelog

## Unreleased

## 0.5.1 (2026-12-08)

### Changed

- updated the following local packages: xm125-registers

## 0.5.0 (2026-12-03)

### Breaking

- Upgrade `heapless` from 0.8 to 0.9.4, which fixes RUSTSEC-2026-0574 to -0582.
  `distance::Measurement::peaks` is a `heapless` 0.9 `Vec`. The `defmt` feature enables
  `heapless/defmt` (0.9's name for `defmt-03`) (#40).

### Changed

- The driver state machines are proven with Kani (bounded polls, no panics on any bus
  answer); no behavior change (#43).

## 0.4.0 (2026-12-02)

Versions 0.3.0 and 0.3.1 were not published; this release contains their changes.

### Breaking

- `Error` is `#[non_exhaustive]` and has `PresenceDetector`, `Breathing` and `Cargo` variants.
- The breathing rate is read as whole breaths per minute: `BreathingResult::rate_bpm` and
  `rate()`. The module reports plain bpm, although its user guide says "a factor 1000" (#31).

### Added

- I²C presence detector: `Xm125::into_presence_detector()`, `PresenceConfig` (#14).
- I²C breathing reference app and cargo example app: `into_breathing_app()`,
  `into_cargo_app()` (#20).
- After `APPLY_CONFIGURATION`, breathing and cargo require all OK status bits (#20).

## 0.2.0

Typed tuning values and `reconfigure()`.

## 0.1.0

First release.
