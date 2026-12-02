//! Driver tests against the behavioral model of the cargo example application.

use core::cell::RefCell;

use embedded_hal::delay::DelayNs;
use xm125::registers::cargo::ContainerSize;
use xm125::registers::common::ApplicationId;
use xm125::{CargoApp, CargoConfig, Error, PollLimits, SignalQuality, Xm125};
use xm125_sim::{FakeI2c, Presence, Reflector, Xm125Model};

/// A delay that returns at once; the model counts status reads, not time.
struct NoDelay;

impl DelayNs for NoDelay {
    fn delay_ns(&mut self, _ns: u32) {}
}

/// Cargo whose front is 1.5 m from the sensor, and a far wall.
const CARGO: [Reflector; 2] = [
    Reflector {
        distance_mm: 9000,
        strength_mdb: 6000,
    },
    Reflector {
        distance_mm: 1500,
        strength_mdb: 3000,
    },
];

/// A person in the container whose slow motion is above the model's threshold.
const PERSON: Presence = Presence {
    distance_mm: 2000,
    intra_score: 800,
    inter_score: 2400,
};

/// Returns a cargo application model with [`CARGO`] and [`PERSON`] in front of it.
fn model() -> RefCell<Xm125Model> {
    let mut model = Xm125Model::cargo();
    model.set_scene(&CARGO);
    model.set_presence(Some(PERSON));
    RefCell::new(model)
}

/// Returns the application handle on `model`.
fn app(model: &RefCell<Xm125Model>) -> CargoApp<FakeI2c<'_>> {
    Xm125::new(FakeI2c::new(model)).into_cargo_app().unwrap()
}

#[test]
fn measures_the_fill_level() {
    let model = model();
    let mut app = app(&model);
    app.configure(&CargoConfig::new(ContainerSize::Feet10), &mut NoDelay)
        .unwrap();

    let fill = app.measure_utilization(&mut NoDelay).unwrap();
    assert_eq!(fill.distance_mm, 1500);
    assert_eq!(fill.level_mm, 3000 - 1500);
    assert_eq!(fill.level_percent, 50);
    assert_eq!(fill.temperature, 25);
    assert_eq!(app.measure_counter().unwrap(), 1);
    assert_eq!(model.borrow().peek(0x0001), Some(0), "no protocol errors");
}

#[test]
fn runs_a_presence_burst() {
    let model = model();
    let mut app = app(&model);
    let config = CargoConfig::default()
        .with_utilization(false)
        .with_presence(true)
        .with_presence_update_rate_hz(6.0);
    app.configure(&config, &mut NoDelay).unwrap();

    let presence = app.measure_presence(&mut NoDelay).unwrap();
    assert!(presence.detected);
    assert_eq!(
        (presence.max_inter_score, presence.max_intra_score),
        (2400, 800)
    );
    assert_eq!(app.actual_presence_update_rate_millihz().unwrap(), 6000);
    assert_eq!(
        app.measure_utilization(&mut NoDelay),
        Err(Error::MeasureFailed),
        "not activated"
    );
}

#[test]
fn presence_thresholds_decide() {
    let model = model();
    let mut app = app(&model);
    let config = CargoConfig::default()
        .with_presence(true)
        .with_presence_thresholds(3.0, 1.0);
    app.configure(&config, &mut NoDelay).unwrap();

    assert!(!app.measure_presence(&mut NoDelay).unwrap().detected);
}

#[test]
fn presence_is_off_by_default() {
    let model = model();
    let mut app = app(&model);
    app.configure(&CargoConfig::default(), &mut NoDelay)
        .unwrap();

    assert_eq!(
        app.measure_presence(&mut NoDelay),
        Err(Error::MeasureFailed)
    );
}

#[test]
fn writes_only_the_tuning_that_is_set() {
    let model = model();
    let mut app = app(&model);
    let before = model.borrow().peek(0x0017);
    let config = CargoConfig::new(ContainerSize::Feet40)
        .with_utilization_signal_quality(25.0)
        .with_utilization_threshold_sensitivity(0.7)
        .with_presence_sweeps_per_frame(24);

    app.configure(&config, &mut NoDelay).unwrap();

    let model = model.borrow();
    assert_eq!(model.peek(0x0010), Some(40));
    assert_eq!(model.peek(0x0011), Some(1));
    assert_eq!(model.peek(0x0012), Some(25_000));
    assert_eq!(model.peek(0x0013), Some(700));
    assert_eq!(model.peek(0x0014), Some(0));
    assert_eq!(model.peek(0x0016), Some(24));
    assert_eq!(model.peek(0x0017), before, "untouched");
}

#[test]
fn validate_rejects_values_the_module_rejects() {
    let invalid = [
        CargoConfig::default().with_utilization(false),
        CargoConfig::default().with_utilization_signal_quality(SignalQuality::from_millidb(-1)),
        CargoConfig::default().with_presence_signal_quality(-3.0),
        CargoConfig::default().with_presence_update_rate_hz(0.0),
        CargoConfig::default().with_presence_sweeps_per_frame(0),
    ];

    for config in invalid {
        assert_eq!(
            config.validate::<()>(),
            Err(Error::InvalidConfig),
            "{config:?}"
        );
    }

    assert_eq!(CargoConfig::default().validate::<()>(), Ok(()));
}

#[test]
fn measure_without_configuration_fails() {
    let model = model();
    let mut app = app(&model);

    let error = app.measure_utilization(&mut NoDelay).unwrap_err();
    assert!(
        matches!(error, Error::Cargo(status) if status.application_error()),
        "{error:?}"
    );

    // The error blocks every command until the restart in reconfigure().
    app.reconfigure(&CargoConfig::default(), &mut NoDelay)
        .unwrap();
    app.measure_utilization(&mut NoDelay).unwrap();
}

#[test]
fn configuration_is_locked_until_reconfigure() {
    let model = model();
    let mut app = app(&model);
    app.configure(&CargoConfig::new(ContainerSize::Feet10), &mut NoDelay)
        .unwrap();
    assert_eq!(
        app.configure(&CargoConfig::default(), &mut NoDelay),
        Err(Error::AlreadyConfigured)
    );

    // Uses the command register at 0x0030 for the restart.
    app.reconfigure(&CargoConfig::new(ContainerSize::Feet20), &mut NoDelay)
        .unwrap();
    assert_eq!(
        app.measure_utilization(&mut NoDelay).unwrap().level_percent,
        75
    );

    let mut app = app.reset_module().unwrap().into_cargo_app().unwrap();
    app.configure(&CargoConfig::default(), &mut NoDelay)
        .unwrap();
}

#[test]
fn checks_the_application_id() {
    let cargo = model();
    assert!(matches!(
        Xm125::new(FakeI2c::new(&cargo)).into_distance_detector(),
        Err(Error::WrongApplication(ApplicationId::ExampleCargo))
    ));
}

#[test]
fn presence_burst_gets_a_longer_wait() {
    let model = model();
    let mut app = app(&model);
    app.configure(&CargoConfig::default().with_presence(true), &mut NoDelay)
        .unwrap();
    app.set_poll_limits(PollLimits {
        interval_us: 1_000,
        max_polls: 10,
    });

    // 100 busy reads exceed the normal bound, but not the 10 s of the burst.
    model.borrow_mut().set_busy_polls(100);
    app.measure_presence(&mut NoDelay).unwrap();
    assert_eq!(app.measure_utilization(&mut NoDelay), Err(Error::Timeout));
}
