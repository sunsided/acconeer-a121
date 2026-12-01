# a121-rss

`no_std` Rust bindings to Acconeer's A121 RSS library (Radar System Software) for
firmware that drives an A121 sensor directly over SPI, for example on the XM125 module
(STM32L431, `thumbv7em-none-eabihf`).

The crate uses the [`a121`](../a121) types for configs, metadata and frames, and
`embedded-hal` 1.0 for SPI, pins and delays.

> **The Acconeer SDK is not included.** The RSS library and its headers are licensed by
> Acconeer AB under the Acconeer software license. Get the SDK from the
> [Acconeer developer site](https://developer.acconeer.com/) and accept its license
> yourself. Read the license, in particular its clause on open source software, before
> you distribute anything that you build with it. This crate is not published to
> crates.io.

## Provenance

[`docs/DIARY.md`](../../docs/DIARY.md) records which sources this was built from and what was not
done (no disassembly, no SDK files in the repository).

## Build

```sh
export ACCONEER_SDK_DIR=/path/to/acconeer-sdk/xm125   # holds Inc/ and lib/
cargo build -p a121-rss --target thumbv7em-none-eabihf
```

The build script runs bindgen (needs libclang) on the SDK headers at build time, writes
the bindings to `OUT_DIR`, and links `libacconeer_a121.a`. Nothing from the SDK goes into
the repository.

Without `ACCONEER_SDK_DIR`, on docs.rs, or for a non-ARM target, the crate builds
without the SDK: only `SensorPins`, `Calibration` storage, `AlignedBuffer` and `Error`
exist. `cargo check --workspace` and `cargo doc` therefore work on any machine.

## Use

```rust,ignore
let rss = Rss::new(spi_device, None)?;                    // registers the HAL
let mut pins = SensorPins { enable, interrupt, delay };
let mut buffer = AlignedBuffer::<8192>::new();

let mut sensor = Sensor::create(&rss, 1, &mut pins)?;
let calibration = sensor.calibrate(buffer.as_mut_slice(), 1000)?;
let mut sensor = sensor.prepare(&config, &calibration, buffer.as_mut_slice())?;

loop {
    sensor.measure()?;
    sensor.wait_for_interrupt(1000)?;
    let (info, frame) = sensor.read(buffer.as_mut_slice())?;
}
```

- The firmware needs a `#[global_allocator]`: the library allocates its state through
  the HAL, and the crate forwards that to the Rust allocator.
- The radar buffer is caller memory, aligned to 8 bytes (`AlignedBuffer`), at least
  `Rss::buffer_size(&config)` bytes.
- Feature `async`: `wait_for_interrupt_async` with `embedded-hal-async`.

Not yet covered: the distance and presence detector libraries, several sensors on one
board, and the 16-bit SPI transfer of the HAL.
