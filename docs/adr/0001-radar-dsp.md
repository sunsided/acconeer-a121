---
status: accepted
---

# radar-dsp holds the sensor-independent signal processing

`a121-dsp` mixes two kinds of code: algorithms tied to the A121 (profiles, PRF, the 2.5 mm
step, subsweeps, the 60.5 GHz carrier, the exptool detectors) and building blocks that work
on any radar data (FFT, a 2D map, CFAR, integration over frames). New drivers for 24 GHz
FMCW sensors need the second kind: `ld2413` delivers a distance plus a 512-bin magnitude
spectrum (`f32`, no phase), and `s5km312cl` delivers complex `i16` IQ samples and range FFT
bins. We move the building blocks into a new crate, `radar-dsp`, in this workspace.
`a121-dsp` depends on it and re-exports the moved modules at their old paths, so its public
API does not change.

## Scope of the first release

- `fft`: forward complex FFT (`rustfft` with `std`, own radix-2 and Bluestein without).
  It was private in `a121-dsp` and is public now.
- `grid`: `Grid`, a dense 2D `f32` array.
- `cfar`: 2D order-statistic CFAR on the map median.
- `integrate`: non-coherent integration of maps over frames.

## Provenance rule

Only code that is the project's own moves, so that `radar-dsp` stays under
`EUPL-1.2 OR MIT OR Apache-2.0` alone. Most of `a121-dsp` is ported from the Acconeer
Python Exploration Tool (Clear BSD, see `REUSE.toml`), and a crate that contains such a
port must carry `AND BSD-3-Clause-Clear` in its license expression and the Acconeer
copyright notice. The four moved modules are not in the Clear BSD paths of `REUSE.toml`.
The one helper the FFT took from a ported file, `count_to_f64` in `algo.rs`, is a cast,
re-implemented in `fft/own.rs`.

## Next candidates

Each needs a decision of its own, because of license or API:

- Clear BSD ports, which would bring `BSD-3-Clause-Clear` into `radar-dsp`:
  `algo/peaks.rs` (peak search, quadratic interpolation), `algo/spectrum.rs` (real
  spectrum, Welch PSD, `fftfreq`), `breathing/butter.rs` (Butterworth design) and the
  Kalman trackers in `obstacle/kalman.rs` and `bilateration/kalman.rs`. A clean-room
  rewrite avoids the license term; a move keeps the golden tests.
- A generic frame view: `a121::Frame` (a sweep-major view over `&[Iq]`) and the alias
  `a121::Iq = Complex<i16>` are not A121-specific. Moving them breaks `a121` unless it
  re-exports them; `Frame::with_metadata` and `subsweep_range` must stay in `a121` as free
  functions or an extension trait.
- The normalized Hann window, private in `sparse_iq.rs` (Clear BSD file).

## What FMCW sensors need later

- A range FFT over the fast-time ADC samples of a chirp, with windows (Hann, Hamming,
  Blackman) and zero padding. The A121 never needed one: it delivers range-domain IQ.
- FMCW axes: range per bin from bandwidth and sample count (`c / 2B` per bin), velocity
  per Doppler bin from carrier, chirp period and chirp count.
- A 1D CFAR (cell-averaging and order-statistic) for a single spectrum such as the
  LD2413's. The 2D map-median CFAR works on a 1×N `Grid`, but its noise estimate assumes
  that most cells are noise.
- Angle of arrival from the phase difference of two RX channels (`s5km312cl`).
- Static clutter removal (mean subtraction over chirps), close to `CoherentBackground` in
  `compensation.rs`.

## Considered Options

- **A separate `radar-dsp` repository.** Cleaner ownership, but `a121-dsp` could not
  depend on it by path, and every change would need a release before `a121-dsp` sees it.
  Moving the crate out later is cheap.
- **Keep everything in `a121-dsp`** and let FMCW drivers depend on it. They would pull the
  A121 types and the Clear BSD license term for an FFT and a CFAR.

## Consequences

`a121-dsp` drops its direct `rustfft` dependency; its `std` feature enables `radar-dsp/std`.
`cargo semver-checks` does not follow `pub use` of items from another crate and reports the
re-exported `cfar`, `grid` and `integrate` as removed from `a121-dsp`.
`crates/a121-dsp/tests/reexports.rs` pins the old paths, so a real removal fails the tests.
