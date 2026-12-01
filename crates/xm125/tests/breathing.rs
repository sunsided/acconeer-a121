//! Driver tests against the behavioral model of the breathing reference application.

use core::cell::RefCell;

use embedded_hal::delay::DelayNs;
use xm125::registers::breathing::{AppState, Profile};
use xm125::registers::common::ApplicationId;
use xm125::{BreathingApp, BreathingConfig, Error, PollLimits, Xm125};
use xm125_sim::{Breather, FakeI2c, Xm125Model};

/// A delay that returns at once; the model counts status reads, not time.
struct NoDelay;

impl DelayNs for NoDelay {
    fn delay_ns(&mut self, _ns: u32) {}
}

/// A still person at 0.9 m who breathes 14.5 times per minute.
const PERSON: Breather = Breather {
    distance_mm: 900,
    rate_millibpm: 14_500,
    intra_score: 2000,
};

/// Returns a breathing application model with [`PERSON`] in front of it.
fn model() -> RefCell<Xm125Model> {
    let mut model = Xm125Model::breathing();
    model.set_breather(Some(PERSON));
    RefCell::new(model)
}

/// Returns the application handle on `model`.
fn app(model: &RefCell<Xm125Model>) -> BreathingApp<FakeI2c<'_>> {
    Xm125::new(FakeI2c::new(model))
        .into_breathing_app()
        .unwrap()
}

#[test]
fn configures_starts_and_estimates_the_rate() {
    let model = model();
    let mut app = app(&model);

    app.configure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
    app.start(&mut NoDelay).unwrap();
    assert_eq!(app.read_result().unwrap().state, AppState::Init);

    model.borrow_mut().run_frame();
    let finding = app.read_result().unwrap();
    assert_eq!(finding.state, AppState::DetermineDistance);
    assert_eq!(finding.rate_bpm(), None);

    model.borrow_mut().run_frame();
    let result = app.read_result().unwrap();
    assert_eq!(result.state, AppState::EstimateBreathingRate);
    assert!(result.result_ready && result.result_ready_sticky);
    assert_eq!(result.rate_millibpm, 14_500);
    assert_eq!(result.rate_bpm(), Some(14.5));
    assert_eq!(result.temperature, 25);
    assert!(!app.read_result().unwrap().result_ready_sticky);
    assert_eq!(app.measure_counter().unwrap(), 2);
    assert_eq!(model.borrow().peek(0x0001), Some(0), "no protocol errors");
}

#[test]
fn writes_the_configuration_in_register_units() {
    let model = model();
    let mut app = app(&model);
    let config = BreathingConfig::new(400, 1200)
        .with_breathing_rate_range_bpm(8, 30)
        .with_frame_rate_hz(12.5)
        .with_time_series_length_s(30)
        .with_presence_processor(false)
        .with_profile(Profile::Profile4)
        .with_intra_detection_threshold(4.5);

    app.configure(&config, &mut NoDelay).unwrap();

    let model = model.borrow();
    assert_eq!(model.peek(0x0040), Some(400));
    assert_eq!(model.peek(0x0041), Some(1200));
    assert_eq!(model.peek(0x0044), Some(0));
    assert_eq!(model.peek(0x0045), Some(8));
    assert_eq!(model.peek(0x0046), Some(30));
    assert_eq!(model.peek(0x0047), Some(30));
    assert_eq!(model.peek(0x0048), Some(12_500));
    assert_eq!(model.peek(0x004b), Some(4));
    assert_eq!(model.peek(0x004c), Some(4500));
}

#[test]
fn motion_stops_the_estimate() {
    let model = model();
    let mut app = app(&model);
    app.reconfigure(
        &BreathingConfig::default().with_intra_detection_threshold(1.5),
        &mut NoDelay,
    )
    .unwrap();
    app.start(&mut NoDelay).unwrap();

    model.borrow_mut().run_frame();
    assert_eq!(app.read_result().unwrap().state, AppState::IntraPresence);

    model.borrow_mut().set_breather(None);
    model.borrow_mut().run_frame();
    assert_eq!(app.read_result().unwrap().state, AppState::NoPresence);
}

#[test]
fn rate_outside_the_limits_is_not_reported() {
    let model = model();
    let mut app = app(&model);
    let config = BreathingConfig::default().with_breathing_rate_range_bpm(20, 40);
    app.configure(&config, &mut NoDelay).unwrap();
    app.start(&mut NoDelay).unwrap();
    model.borrow_mut().run_frame();
    model.borrow_mut().run_frame();

    let result = app.read_result().unwrap();
    assert!(!result.result_ready);
    assert_eq!(result.rate_millibpm, 0);
}

#[test]
fn stop_keeps_the_configuration_and_start_resumes() {
    let model = model();
    let mut app = app(&model);
    app.configure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
    app.start(&mut NoDelay).unwrap();
    app.stop(&mut NoDelay).unwrap();
    assert!(!model.borrow().is_running());

    app.start(&mut NoDelay).unwrap();
    assert!(model.borrow().is_running());
}

#[test]
fn validate_rejects_values_the_module_rejects() {
    let invalid = [
        BreathingConfig::new(1500, 300),
        BreathingConfig::default().with_breathing_rate_range_bpm(30, 30),
        BreathingConfig::default().with_frame_rate_hz(0.0),
        BreathingConfig::default().with_sweeps_per_frame(0),
        BreathingConfig::default().with_hwaas(0),
        BreathingConfig::default().with_hwaas(512),
        BreathingConfig::default().with_num_distances_to_analyze(0),
        BreathingConfig::default().with_time_series_length_s(0),
    ];

    for config in invalid {
        assert_eq!(
            config.validate::<()>(),
            Err(Error::InvalidConfig),
            "{config:?}"
        );
    }

    assert_eq!(BreathingConfig::default().validate::<()>(), Ok(()));
}

#[test]
fn module_rejects_an_invalid_configuration() {
    let model = model();
    let mut app = app(&model);

    // Bypass validate(): write inverted rate limits and apply them by hand.
    let device = app.device();
    device.write_raw(0x0045, 40).unwrap();
    device.write_raw(0x0046, 10).unwrap();
    device.write_raw(0x0100, 1).unwrap();

    let error = app.start(&mut NoDelay).unwrap_err();
    assert!(
        matches!(error, Error::Breathing(status) if status.config_apply_error()),
        "{error:?}"
    );
}

#[test]
fn application_error_fails_the_read_until_reconfigure() {
    let model = model();
    let mut app = app(&model);
    app.configure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
    app.start(&mut NoDelay).unwrap();

    model.borrow_mut().fail_detector();
    model.borrow_mut().run_frame();
    assert!(matches!(
        app.read_result(),
        Err(Error::Breathing(status)) if status.app_error()
    ));

    app.reconfigure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
    app.start(&mut NoDelay).unwrap();
    assert_eq!(app.read_result().unwrap().state, AppState::Init);
}

#[test]
fn configuration_is_locked_until_reconfigure() {
    let model = model();
    let mut app = app(&model);
    app.configure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
    assert_eq!(
        app.configure(&BreathingConfig::default(), &mut NoDelay),
        Err(Error::AlreadyConfigured)
    );

    let mut app = app.reset_module().unwrap().into_breathing_app().unwrap();
    app.configure(&BreathingConfig::default(), &mut NoDelay)
        .unwrap();
}

#[test]
fn checks_the_application_id() {
    let breathing = model();
    assert!(matches!(
        Xm125::new(FakeI2c::new(&breathing)).into_presence_detector(),
        Err(Error::WrongApplication(ApplicationId::RefAppBreathing))
    ));

    let cargo = RefCell::new(Xm125Model::cargo());
    assert!(matches!(
        Xm125::new(FakeI2c::new(&cargo)).into_breathing_app(),
        Err(Error::WrongApplication(ApplicationId::ExampleCargo))
    ));
}

#[test]
fn busy_wait_is_bounded() {
    let model = model();
    model.borrow_mut().set_busy_polls(100);
    let mut app = app(&model);
    app.set_poll_limits(PollLimits {
        interval_us: 1,
        max_polls: 10,
    });

    assert_eq!(
        app.configure(&BreathingConfig::default(), &mut NoDelay),
        Err(Error::Timeout)
    );
}
