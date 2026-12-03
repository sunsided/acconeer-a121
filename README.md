# Acconeer A121 / XM125 / XE125 in Rust

Rust crates and tools for the [Acconeer](https://www.acconeer.com/) A121 pulsed coherent
radar and the XM125 module: the SDK data model, a client for the Exploration Server,
signal processing, an `embedded-hal` driver for the I²C applications, and terminal and
desktop radar views.

> **Unofficial.** This project is not affiliated with or endorsed by Acconeer AB.
> "Acconeer", "A121" and "XM125" are used to name the hardware these crates work with.

## Crates

| Crate | `no_std` | What it does |
|---|---|---|
| [`a121`](crates/a121) | yes | Sensor and subsweep configuration with the SDK's validation rules, metadata, result info, IQ frames; feature `exploration` adds the Exploration Server client (serial or TCP, needs `std`) |
| [`a121-rss`](crates/a121-rss) | yes | Bindings to Acconeer's RSS library for firmware that drives the sensor over SPI; needs the licensed SDK, which is not included (not published) |
| [`a121-dsp`](crates/a121-dsp) | yes (`alloc`) | Range-Doppler map, 2D OS-CFAR, non-coherent integration, presence detector |
| [`xm125-registers`](crates/xm125-registers) | yes | Typed register map of the XM125 I²C applications (distance, presence, breathing, cargo) |
| [`xm125`](crates/xm125) | yes | `embedded-hal` 1.0 driver for the XM125 I²C applications |
| [`xm125-sim`](crates/xm125-sim) | no | Register-level model of the XM125 I²C applications for host tests on [`fake-bus`](https://crates.io/crates/fake-bus) (not published) |
| [`radar`](apps/radar) | no | The apps and their shared core: sources, recordings, processing pipeline, Kalman target tracking (not published) |

[`docs/roadmap.md`](docs/roadmap.md) is the plan, and
[`docs/coverage.md`](docs/coverage.md) tracks which A121 SDK, Exploration Server and
application capabilities each crate covers, and what is still missing.

## Apps

The `radar` crate builds two binaries (features `tui` and `gui`, both on by default):

- **`radar-tui`**: range profile, waterfall, range-Doppler map with CFAR targets, tracks
  and presence, in the terminal.
- **`radar-gui`**: the same views on physical axes (egui), plus a live editor for the
  sensor configuration.

The presets `distance-detector` and `speed` run the distance and speed detectors of
`a121-dsp` instead: a list of distances and strengths with markers on the envelope, or
the current, largest and per-depth speed. The distance detector calibrates (offset and
noise) before it starts, so keep the scene still. Recordings store the detector config
and calibration, so a replay needs no sensor. They store the first sensor of each group.
The `loopback` preset records the close range layout of the distance detector (a loopback
point before the profile 1 subsweep) for the compensation checks of `radar-characterize`.

Two XE125 boards on two ports (`--port A --port B --sensor-spacing 0.10`) form one
session. The apps then show the bilateration of the two sensors: objects in the plane in
front of the boards, from the moving CFAR targets of each sensor.

![radar-gui with a person walking in front of an XE125: range profile, waterfall and range-Doppler map](docs/images/radar-gui.jpg)

Both read a live Exploration Server or replay a recording:

```sh
task run:gui                                   # XE125 on /dev/ttyUSB0
task run:tui PORT=/dev/ttyACM0 -- --preset presence
task run:tui -- --preset distance-detector     # or --preset speed
task run:gui:replay FILE=recording-1764600000.a121rec
```

`--replay` also plays recordings of the Acconeer Exploration Tool (`.h5`, found by the
HDF5 signature or the extension) with the `h5` feature. Session 0 plays through the
range-Doppler pipeline with the first sensor of each group. The feature builds the bundled
HDF5 C library (`hdf5-metno` with `static`), so it needs CMake and a C compiler but no
system libhdf5. Default builds and `task check` do not need it.

```sh
cargo run --release -p radar --features h5 --bin radar-gui -- --replay exptool-recording.h5
```

## Hardware

- **XE125 over USB**: flash the Exploration Server firmware with the Acconeer flash tool,
  then use `a121` with the `exploration` feature, or the apps. The client resets the server with a UART break
  and uses RTS/CTS flow control at up to 2 Mbaud.
- **XM125 over I²C**: flash an I²C application (for example the distance detector) and use
  `xm125` from any `embedded-hal` 1.0 host. Default address `0x52`, up to 400 kHz.
- **Own XM125 firmware** ([`firmware/xm125-fw`](firmware/xm125-fw), experimental): drives the A121
  through `a121-rss` and speaks the Exploration Server protocol, so the same host tools work.
  Flashed over the UART ROM bootloader (SWD optional, for the defmt log); needs the SDK to build.

The Acconeer SDK, its firmware images and libraries are not part of this repository. Get
them from the [Acconeer developer site](https://developer.acconeer.com/).

## Development

```sh
task ci        # format check, pedantic clippy, docs, tests
task --list    # all tasks
```

## License

Licensed under any of

- European Union Public Licence, Version 1.2 ([LICENSE-EUPL](LICENSE-EUPL) or
  <https://joinup.ec.europa.eu/collection/eupl/eupl-text-eupl-12>)
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <https://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <https://opensource.org/licenses/MIT>)

at your option. `a121-dsp` contains ports of the Acconeer Python Exploration Tool
algorithms, which are under the Clear BSD license (`BSD-3-Clause-Clear`); those parts
are licensed under both. [`REUSE.toml`](REUSE.toml) lists the files.

Unless you explicitly state otherwise, any contribution intentionally submitted for
inclusion in this work by you shall be licensed as above, without any additional terms
or conditions.
