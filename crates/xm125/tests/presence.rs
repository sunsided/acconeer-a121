//! Driver tests against the behavioral model of the presence detector.

use core::cell::RefCell;

use embedded_hal::delay::DelayNs;
use xm125::registers::common::ApplicationId;
use xm125::registers::presence::{Command, CommandRegister, ManualProfile};
use xm125::{Error, PollLimits, PresenceConfig, PresenceDetector, Xm125};
use xm125_sim::{FakeI2c, Presence, Xm125Model};

/// A delay that returns at once; the model counts status reads, not time.
struct NoDelay;

impl DelayNs for NoDelay {
    fn delay_ns(&mut self, _ns: u32) {}
}

/// A person at 1.2 m whose fast and slow motion is above the default thresholds.
const PERSON: Presence = Presence {
    distance_mm: 1200,
    intra_score: 2500,
    inter_score: 1800,
};

/// Returns a presence detector model with [`PERSON`] in front of it.
fn model() -> RefCell<Xm125Model> {
    let mut model = Xm125Model::presence();
    model.set_presence(Some(PERSON));
    RefCell::new(model)
}

/// Returns the detector handle on `model`.
fn detector(model: &RefCell<Xm125Model>) -> PresenceDetector<FakeI2c<'_>> {
    Xm125::new(FakeI2c::new(model))
        .into_presence_detector()
        .unwrap()
}

#[test]
fn configures_starts_and_detects() {
    let model = model();
    let mut detector = detector(&model);

    detector
        .configure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();
    let result = detector.read_result().unwrap();

    assert!(result.detected);
    assert!(result.detected_sticky);
    assert_eq!(result.distance_mm, 1200);
    assert_eq!((result.intra_score, result.inter_score), (2500, 1800));
    assert_eq!(result.temperature, 25);
    assert_eq!(detector.actual_frame_rate_millihz().unwrap(), 12_000);
    assert_eq!(detector.measure_counter().unwrap(), 1);
    assert_eq!(model.borrow().peek(0x0001), Some(0), "no protocol errors");
}

#[test]
fn writes_the_configuration_in_register_units() {
    let model = model();
    let mut detector = detector(&model);
    let config = PresenceConfig::new(500, 2000)
        .with_frame_rate_hz(5.5)
        .with_intra_detection_threshold(1.75)
        .with_manual_profile(ManualProfile::Profile2)
        .with_signal_quality(20.0);

    detector.configure(&config, &mut NoDelay).unwrap();

    let model = model.borrow();
    assert_eq!(model.peek(0x0052), Some(500));
    assert_eq!(model.peek(0x0053), Some(2000));
    assert_eq!(model.peek(0x0045), Some(5500));
    assert_eq!(model.peek(0x0046), Some(1750));
    assert_eq!(model.peek(0x004e), Some(0), "auto profile off");
    assert_eq!(model.peek(0x0050), Some(2));
    assert_eq!(model.peek(0x0057), Some(20_000));
}

#[test]
fn sticky_flag_survives_until_read() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .reconfigure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();

    // The person leaves after the first frame.
    model.borrow_mut().set_presence(None);
    model.borrow_mut().run_frame();

    let first = detector.read_result().unwrap();
    assert!(!first.detected);
    assert!(first.detected_sticky);
    assert!(!detector.read_result().unwrap().detected_sticky);
}

#[test]
fn target_outside_the_interval_is_not_detected() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(&PresenceConfig::new(300, 1000), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();

    let result = detector.read_result().unwrap();
    assert!(!result.detected);
    assert_eq!(result.inter_score, 0);
}

#[test]
fn thresholds_decide() {
    let model = model();
    let mut detector = detector(&model);
    let config = PresenceConfig::default()
        .with_intra_detection_threshold(3.0)
        .with_inter_detection(false);
    detector.configure(&config, &mut NoDelay).unwrap();
    detector.start(&mut NoDelay).unwrap();

    assert!(!detector.read_result().unwrap().detected);
}

#[test]
fn stop_keeps_the_configuration_and_start_resumes() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();
    detector.stop(&mut NoDelay).unwrap();
    assert!(!model.borrow().is_running());

    detector.start(&mut NoDelay).unwrap();
    assert!(model.borrow().is_running());
}

#[test]
fn detection_on_gpio() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(
            &PresenceConfig::default().with_detection_on_gpio(true),
            &mut NoDelay,
        )
        .unwrap();
    detector.start(&mut NoDelay).unwrap();
    assert!(model.borrow().gpio_high());

    model.borrow_mut().set_presence(None);
    model.borrow_mut().run_frame();
    assert!(!model.borrow().gpio_high());
}

#[test]
fn validate_rejects_values_the_module_rejects() {
    let invalid = [
        PresenceConfig::new(2000, 1000),
        PresenceConfig::default().with_frame_rate_hz(0.0),
        PresenceConfig::default().with_sweeps_per_frame(0),
        PresenceConfig::default().with_inter_frame_presence_timeout_s(31),
        PresenceConfig::default().with_hwaas(0),
        PresenceConfig::default().with_hwaas(512),
        PresenceConfig::default().with_manual_step_length(0),
    ];

    for config in invalid {
        assert_eq!(
            config.validate::<()>(),
            Err(Error::InvalidConfig),
            "{config:?}"
        );
    }

    assert_eq!(PresenceConfig::default().validate::<()>(), Ok(()));
}

#[test]
fn module_rejects_an_invalid_configuration() {
    let model = model();
    let mut detector = detector(&model);

    // Bypass validate(): write an empty interval and apply it by hand.
    let device = detector.device();
    device.write_raw(0x0052, 2000).unwrap();
    device.write_raw(0x0053, 1000).unwrap();
    device
        .write_register(CommandRegister(Command::ApplyConfiguration))
        .unwrap();

    let error = detector.start(&mut NoDelay).unwrap_err();
    assert!(
        matches!(error, Error::PresenceDetector(status) if status.config_apply_error()),
        "{error:?}"
    );
}

#[test]
fn start_without_configuration_fails() {
    let model = model();
    let mut detector = detector(&model);
    assert!(matches!(
        detector.start(&mut NoDelay),
        Err(Error::PresenceDetector(status)) if status.detector_error()
    ));
}

#[test]
fn detector_error_in_the_result() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();

    model.borrow_mut().fail_detector();
    model.borrow_mut().run_frame();
    assert_eq!(detector.read_result(), Err(Error::MeasureFailed));
}

#[test]
fn configuration_is_locked_until_reconfigure() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(&PresenceConfig::new(300, 1000), &mut NoDelay)
        .unwrap();
    detector.start(&mut NoDelay).unwrap();
    assert_eq!(
        detector.configure(&PresenceConfig::default(), &mut NoDelay),
        Err(Error::AlreadyConfigured)
    );

    // The person at 1.2 m is outside the first interval and inside the second.
    assert!(!detector.read_result().unwrap().detected);
    detector
        .reconfigure(&PresenceConfig::new(300, 2500), &mut NoDelay)
        .unwrap();
    assert!(!model.borrow().is_running(), "the restart stopped it");
    detector.start(&mut NoDelay).unwrap();
    assert!(detector.read_result().unwrap().detected);
}

#[test]
fn reset_module_returns_the_plain_module() {
    let model = model();
    let mut detector = detector(&model);
    detector
        .configure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();

    let mut detector = detector
        .reset_module()
        .unwrap()
        .into_presence_detector()
        .unwrap();
    detector
        .configure(&PresenceConfig::default(), &mut NoDelay)
        .unwrap();
}

#[test]
fn checks_the_application_id() {
    let presence = model();
    assert!(matches!(
        Xm125::new(FakeI2c::new(&presence)).into_distance_detector(),
        Err(Error::WrongApplication(ApplicationId::PresenceDetector))
    ));

    let distance = RefCell::new(Xm125Model::new());
    assert!(matches!(
        Xm125::new(FakeI2c::new(&distance)).into_presence_detector(),
        Err(Error::WrongApplication(ApplicationId::DistanceDetector))
    ));
}

#[test]
fn busy_wait_is_bounded() {
    let model = model();
    model.borrow_mut().set_busy_polls(100);
    let mut detector = detector(&model);
    detector.set_poll_limits(PollLimits {
        interval_us: 1,
        max_polls: 10,
    });

    assert_eq!(
        detector.configure(&PresenceConfig::default(), &mut NoDelay),
        Err(Error::Timeout)
    );
}
