# XM125 I²C application model

A register-level behavioral model of the Acconeer XM125 I²C applications (Distance Detector,
Presence Detector, Breathing Reference Application, Cargo Example Application), for host tests of drivers on a [`fake-bus`](https://crates.io/crates/fake-bus) I²C bus.

```rust
use core::cell::RefCell;
use xm125_sim::{FakeI2c, Reflector, Xm125Model};

let mut model = Xm125Model::new();
model.set_scene(&[Reflector { distance_mm: 800, strength_mdb: 3000 }]);
let model = RefCell::new(model);
let bus = FakeI2c::new(&model); // pass to any embedded-hal 1.0 I²C driver
```

`Xm125Model::presence()` runs the presence detector instead: `set_presence` places a moving
target, `run_frame` runs one detector frame, and `gpio_high` reads the detection output.
`Xm125Model::breathing()` runs the breathing application on the person of `set_breather`.
`Xm125Model::cargo()` runs the cargo application: the closest scene reflector is the cargo
front, and the presence target is the result of a presence burst.

It models the register protocol, protocol error flags, configuration defaults and locking,
and the commands with a busy phase. It does not model timing, pins, threshold methods or
the presence filters and the breathing analysis.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. See the
[repository](https://github.com/sunsided/acconeer-a121) for the license texts.

Unofficial; not affiliated with or endorsed by Acconeer AB.
