# XM125 radar module driver

Platform-agnostic [`embedded-hal`](https://crates.io/crates/embedded-hal) 1.0 driver for
the Acconeer XM125 radar module running the I²C Distance Detector application.

```rust,ignore
use xm125::{DistanceConfig, Xm125};

let config = DistanceConfig::new(200, 2000)  // millimeters
    .with_threshold_sensitivity(0.8)            // 0.0 ..= 1.0, see `Sensitivity`
    .with_signal_quality(30.0);                 // dB, see `SignalQuality`

let mut detector = Xm125::new(i2c).into_distance_detector()?;
detector.reconfigure(&config, &mut delay)?;     // resets a module that kept an old config
for peak in detector.measure(&mut delay)?.peaks {
    // peak.distance_mm, peak.strength_mdb
}
```

The driver checks the application ID, bounds every busy wait, and reads the result and all
peaks in one burst. Tested on an XE125 with an Arduino MKR WiFi 1010 as host. Drive the `WAKE_UP` and `MCU_INT` pins in your application. `no_std`;
enable `defmt` for logging support.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer-a121) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
