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
the bindings to `OUT_DIR`, and links `libacc_detector_distance_a121.a`,
`libacc_detector_presence_a121.a` and `libacconeer_a121.a`. The linker takes only the
parts that the firmware calls. Nothing from the SDK goes into the repository.

Without `ACCONEER_SDK_DIR`, on docs.rs, or for a non-ARM target, the crate builds
without the SDK: only `SensorPins`, `Calibration` storage, `AlignedBuffer`, `Error`, and
the detector configs, calibration storage and result types exist. `cargo check --workspace` and `cargo doc` therefore work on any machine.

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

## Detectors

`distance::Detector` and `presence::Detector` wrap Acconeer's detector libraries. They
drive a `Sensor` in the `Idle` state. A `None` field of `distance::Config` or
`presence::Config` keeps the library default.

```rust,ignore
let config = distance::Config { start_m: Some(0.25), end_m: Some(3.0), ..Default::default() };
let mut detector = distance::Detector::new(&rss, &config)?;     // buffer: detector.buffer_size()
let sensor_cal = sensor.calibrate(buffer.as_mut_slice(), 2000)?;
let mut detector_cal = detector.calibrate(&mut sensor, &sensor_cal, buffer.as_mut_slice(), 2000)?;

loop {
    let result = detector.measure(&mut sensor, &sensor_cal, &mut detector_cal, buffer.as_mut_slice(), 2000)?;
    // result.reflectors: distance and strength, up to 10
}
```

- `distance::DetectorCalibration` stores the detector calibration as bytes (a static part
  of `static_calibration_size()` bytes and an 8-byte dynamic part).
- `presence::Detector`: `prepare` once (and after each sensor calibration), then
  `measure` per frame. The depthwise scores of the result lie in the buffer.
- The detector libraries call `cabsf` and `cexpf`. The crate defines them with `libm`,
  because bare-metal Rust has no C library. Do not link a second C library that defines
  them.
- Not run on hardware yet; see `docs/hardware-validation.md`.

Not yet covered: the frame, metadata and sensor config inside the detector results,
several sensors on one board, and the 16-bit SPI transfer of the HAL.

## License

`MIT OR Apache-2.0` only. Unlike the rest of the repository, this code is not offered under the
EUPL: it links Acconeer's RSS library, and Acconeer's license forbids combining the library so
that it becomes subject to open-source terms such as a copyleft license.
