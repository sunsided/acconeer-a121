# XM125 I²C registers

A typed map of the registers of the Acconeer XM125 I²C applications, built on
[`hardware-registers`](https://crates.io/crates/hardware-registers): 16-bit addresses,
32-bit big-endian values.

- `common`: version, protocol status, measure counter, application ID;
- `distance`: the I²C Distance Detector application.

`no_std`; enable `defmt` for `defmt::Format` on all types. The map follows the "XM125 I2C
Distance Detector User Guide" and was checked against the SDK header.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer-a121) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
