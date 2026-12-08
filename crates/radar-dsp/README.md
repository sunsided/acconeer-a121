# radar-dsp

Hardware-independent radar signal processing for `no_std` targets with `alloc`:

- `fft`: forward complex FFT of a fixed length (`f32`, `f64`);
- `grid`: a dense two-dimensional `f32` array, such as a range-Doppler map;
- `cfar`: two-dimensional order-statistic CFAR (map median);
- `integrate`: non-coherent integration of maps over frames.

The crate holds the sensor-independent parts of [`a121-dsp`](https://crates.io/crates/a121-dsp),
which re-exports them unchanged, so that drivers for other radar sensors (24 GHz FMCW
modules such as the HLK-LD2413 and the ICLegend S5KM312CL) can share them. The scope and
the rules for what moves here are in
[ADR 0001](https://github.com/sunsided/acconeer-a121/blob/main/docs/adr/0001-radar-dsp.md).

## Features

- `std` (default): float math from `std` and the FFT from `rustfft`. Without `std`, the
  float math comes from `libm`, and the FFT is a radix-2 FFT with Bluestein's algorithm for
  other lengths.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. Unlike `a121-dsp`, this
crate contains no code ported from the Acconeer Python Exploration Tool.
