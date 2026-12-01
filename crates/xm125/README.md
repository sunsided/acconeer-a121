# XM125 radar module driver

Platform-agnostic [`embedded-hal`](https://crates.io/crates/embedded-hal) 1.0 driver for
the Acconeer XM125 radar module running the I²C Distance Detector application.

```rust,ignore
use xm125::{DistanceConfig, Xm125};

let mut detector = Xm125::new(i2c).into_distance_detector()?;
detector.configure(&DistanceConfig { start_mm: 200, end_mm: 2000, ..Default::default() }, &mut delay)?;
for peak in detector.measure(&mut delay)?.peaks {
    // peak.distance_mm, peak.strength_mdb
}
```

The driver checks the application ID, bounds every busy wait, and reads the result and all
peaks in one burst. Drive the `WAKE_UP` and `MCU_INT` pins in your application. `no_std`;
enable `defmt` for logging support.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer-a121) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
