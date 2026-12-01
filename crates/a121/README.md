# A121 radar SDK model

`no_std` model of the Acconeer A121 radar SDK: sensor and subsweep configuration with the
SDK's validation rules, frame metadata, result info and IQ frames. The types match
`acc_config_t`, `acc_processing_metadata_t` and `acc_processing_result_t` of the C SDK and
are shared by every transport: the Exploration Server client, I²C drivers and firmware.

```rust
use a121::{Profile, SensorConfig};

let mut config = SensorConfig::default();
config.sweeps_per_frame = 16;
config.subsweeps[0].profile = Profile::Profile1;
assert_eq!(config.validate(), Ok(()));
```

Enable the `serde` feature to serialize configs and metadata.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
