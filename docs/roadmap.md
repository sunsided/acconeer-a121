# Roadmap

Goal: a complete Rust implementation of the Acconeer A121 ecosystem, from the electrical
interface to radar algorithms and tooling. Acconeer's RSS library is an optional backend
and a reference; native Rust algorithms are the core.

[`coverage.md`](coverage.md) is the backlog: one row per capability and layer.
[`hardware-validation.md`](hardware-validation.md) lists what still needs a bench run.
[`DIARY.md`](DIARY.md) records how the firmware and the RSS bindings were built.

## Ground rules

- Acconeer's SDK is used under its license. Nothing from it is committed or published: no
  headers, libraries, generated bindings, firmware images or documentation text.
- No disassembly or decompilation of Acconeer software, and no algorithms derived from the
  RSS libraries. Native algorithms are ported only from acconeer-python-exploration
  (Clear BSD license, SPDX `BSD-3-Clause-Clear`), with attribution, and golden-tested against it.
- No performance figures of Acconeer software are published (its license forbids disclosing
  benchmark results). The repository records only our own values and whether our
  implementation matches the stock firmware; characterization reports stay local.
- `a121-rss` and `xm125-fw` link the RSS library and are licensed `MIT OR Apache-2.0` only
  (no copyleft), so the library never becomes subject to open-source terms (license § 6).
- Every change that uses SDK material adds a dated entry to `DIARY.md`.

## Layers

1. **Applications:** tracking, breathing, fusion, mapping, classification. This is where a
   Rust ecosystem can go further than the vendor tools.
2. **Radar DSP** (`a121-dsp`): sparse IQ, CFAR, filters, peaks, detectors, compensation.
3. **Common sparse-IQ interface** (`a121`): `SessionConfig`, `Frame`, `Metadata`, results.
4. **Backends:** Exploration Server client (`a121`, feature `exploration`); Acconeer RSS
   (`a121-rss`, `firmware/xm125-fw`), also the reference for differential tests; XM125
   I²C applications (`xm125`); a native A121 driver (research track, M11).
5. **Hardware:** A121 on the XM125 / XE125.

## Milestones

| ID | Milestone | Status |
|---|---|---|
| M0 | Coverage matrix | done (#6) |
| M1 | Sessions with groups and several sensors | done (#7) |
| M2 | `a121-rss`: RSS bindings, built against a local SDK | done (#8); detector wrappers done, bench run open |
| M3 | `xm125-fw`: own XM125 firmware serving the Exploration Server protocol | done (#11), runs on hardware; SWD/defmt open |
| M4 | Exploration Server client completeness | done (#10) |
| M5 | XM125 I²C apps: distance, presence, breathing, cargo | done (#14, #20); door open has no header |
| M6 | Native distance, presence and speed detectors | done (#15, #19) |
| M7 | Native applications | done: batches 1–3 (#17, #19, #21), obstacle detection, bilateration; two-sensor bench run open |
| M8 | Tooling: exptool H5 import, version matrix, diagnostics | open |
| M9 | Hardware-in-the-loop characterization | tooling done (`radar-characterize`); measurements pending |
| M10 | Compensation techniques in native DSP | public techniques and bench tooling done; bench runs and M9 tables open |
| M11 | Native A121 backend | research track, gated |
| M12 | Where a Rust ecosystem can lead | replay regression suite and Kani proofs of `xm125` done; rest open |

## M9: hardware-in-the-loop characterization

Measurable ground truth instead of guesses. Ignored-by-default HIL tests and a
characterization command over the Exploration Server or `xm125-fw`: distance bias against
a tape-measured reflector, phase noise, SNR, calibration repeatability over many
calibrations, temperature drift, acquisition latency and frame timing, power if a meter is
available. The reports are dated JSON with setup notes. They are measured through
Acconeer's firmware, so they stay on the bench machine and are not committed.

Status: the tooling is done. `radar-characterize` (`task characterize`) measures distance
bias, phase noise, SNR, calibration repeatability and frame timing, with the temperature
of every run, and writes dated JSON reports to `docs/characterization/`, which git ignores
(see [`characterization/README.md`](characterization/README.md)).
Ignored-by-default HIL tests are in `apps/radar/tests/characterize_hardware.rs`. The bench
measurements are pending (see [`hardware-validation.md`](hardware-validation.md)).
Power is not measured yet.

## M10: compensation techniques

From Acconeer's public documentation and exptool only: loopback-based timing and phase
reference, phase-jitter compensation, IQ-imbalance correction, direct leakage
cancellation (coherent background subtraction), temperature compensation (exptool's
published factors first, then tables from M9). Each one validated against M9 data and,
internally, against RSS output on the same frames.

Status: `a121-dsp::compensation` has what exptool and the public handbook describe:
temperature factors, the loopback distance offset, the loopback phase reference,
phase-jitter compensation and a coherent background (direct leakage) estimator and
subtractor, golden-tested against exptool. The distance detector and the vibration app use
the shared module. IQ imbalance correction and phase enhancement are described publicly
only in words, so they stay with the sensor software (config flags) and are not
implemented. The `loopback` radar preset and the `radar-characterize` modes
`leakage-residual`, `coherent-background` and `temperature-amplitude` make the bench checks
runnable. Open: the bench runs in [`hardware-validation.md`](hardware-validation.md) and
temperature tables from M9.

## M11: native A121 backend (research track)

Treated as experimental electrical-engineering research, not a port.

- **Gate:** nothing starts before a written legal check and the maintainer's decision. The
  check covers the Acconeer license (reverse engineering and benchmark clauses), the scope
  of the EU Software Directive (Art. 5(3), Art. 6) and Acconeer's patents (the Clear BSD
  license of exptool grants no patent rights).
- **Inputs, if the check allows:** public A121 documentation, black-box observation of SPI
  traffic through our own HAL callbacks, our own measurements. No disassembly, no RSS
  internals. Every step in `DIARY.md`.
- RSS stays the differential-test reference, for internal comparisons only.
- Rare silicon and calibration faults cannot be found on a handful of sensors, so a native
  backend needs explicit fault detection and a documented "not production-grade" status.

## M12: where a Rust ecosystem can lead

- `no_std`, allocation-free `a121-dsp`, then fixed-point and SIMD variants.
- Composable processing pipelines.
- Multi-target Kalman tracking (exists; tracker gating can improve).
- Radar and IMU fusion; occupancy mapping and SLAM hooks.
- Uncertainty estimates with every measurement.
- A deterministic replay regression suite: recordings with golden outputs.
- Formal verification of driver state machines (Kani on the `xm125` and `a121-rss` typestates).

Status: the replay regression suite and the Kani proofs of the `xm125` driver are done.

- **Replay suite** (`task replay`): `apps/radar/tests/replay.rs` replays five recording
  format v4 files through the radar processing and compares every output with a golden
  JSON file: the range-Doppler, presence and distance presets through the pipeline (CFAR,
  clustering, tracker, presence), and the speed and distance detector presets through the
  detector runner. The recordings are synthetic: `tests/replay/scenes.rs` generates them
  deterministically (Gaussian echoes, hashed noise), and each test checks that the
  committed file is exactly what its scene generates. Nothing in them is measured through
  Acconeer software. After an intended change, `task replay:bless` regenerates the
  recordings and golden files; review the diff of the golden files.
- **Kani proofs** (`task kani`, about 5 minutes; non-blocking `Kani` workflow): the
  harnesses in `crates/xm125-registers/src/verification.rs` prove for every 32-bit value
  that the enum registers decode without panics and round-trip, that bitfield registers
  keep all bits, and that no status is both configured and failed. The harnesses in
  `crates/xm125/src/verification.rs` run the driver against a model bus with free
  answers and bus errors, and prove that commands and restarts of all applications end
  within their `PollLimits` (status reads and total wait bounded by `max_polls` and
  `interval_us`, for `max_polls` up to 3), that block reads and the distance, presence,
  breathing and cargo results decode any register values without panics, that a cargo
  presence burst restores the poll limits for any limits, and that the unit conversions
  accept every `f32`. The `a121-rss` typestates are not covered: that crate needs the
  licensed SDK to build.
