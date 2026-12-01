//! Driver tests against the behavioral model of the distance detector.

use core::cell::RefCell;

use embedded_hal::delay::DelayNs;
use xm125::registers::distance::PeakSorting;
use xm125::{DistanceConfig, Error, PollLimits, Xm125};
use xm125_sim::{FakeI2c, Reflector, Xm125Model};

/// A delay that returns at once; the model counts status reads, not time.
struct NoDelay;

impl DelayNs for NoDelay {
    fn delay_ns(&mut self, _ns: u32) {}
}

/// Returns a model with three reflectors, one outside the default interval.
fn model() -> RefCell<Xm125Model> {
    let mut model = Xm125Model::new();
    model.set_scene(&[
        Reflector {
            distance_mm: 1200,
            strength_mdb: -3000,
        },
        Reflector {
            distance_mm: 600,
            strength_mdb: 4500,
        },
        Reflector {
            distance_mm: 9000,
            strength_mdb: 9000,
        },
    ]);
    RefCell::new(model)
}

#[test]
fn configures_and_measures() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    let config = DistanceConfig {
        start_mm: 300,
        end_mm: 2500,
        peak_sorting: PeakSorting::Closest,
        ..DistanceConfig::default()
    };

    detector.configure(&config, &mut NoDelay).unwrap();
    let measurement = detector.measure(&mut NoDelay).unwrap();

    let distances: Vec<u32> = measurement.peaks.iter().map(|p| p.distance_mm).collect();
    assert_eq!(distances, vec![600, 1200]);
    assert_eq!(measurement.peaks[0].strength_mdb, 4500);
    assert_eq!(measurement.temperature, 25);
    assert!(!measurement.calibration_needed);
    assert_eq!(detector.measure_counter().unwrap(), 1);
    assert_eq!(model.borrow().peek(0x0001), Some(0), "no protocol errors");
}

#[test]
fn strongest_first_by_default() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::default(), &mut NoDelay)
        .unwrap();

    let measurement = detector.measure(&mut NoDelay).unwrap();
    let distances: Vec<u32> = measurement.peaks.iter().map(|p| p.distance_mm).collect();
    assert_eq!(distances, vec![600, 1200]);
}

#[test]
fn reports_version_and_application() {
    let model = model();
    let mut device = Xm125::new(FakeI2c::new(&model));
    let version = device.version().unwrap();
    assert_eq!((version.major(), version.minor()), (1, 14));
    assert!(device.into_distance_detector().is_ok());
}

#[test]
fn configuration_is_locked_until_reset() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::default(), &mut NoDelay)
        .unwrap();
    assert_eq!(
        detector.configure(&DistanceConfig::default(), &mut NoDelay),
        Err(Error::AlreadyConfigured)
    );

    let mut detector = detector
        .reset_module()
        .unwrap()
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::default(), &mut NoDelay)
        .unwrap();
}

#[test]
fn rejects_empty_interval() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    let config = DistanceConfig {
        start_mm: 2000,
        end_mm: 1000,
        ..DistanceConfig::default()
    };
    assert_eq!(
        detector.configure(&config, &mut NoDelay),
        Err(Error::InvalidConfig)
    );
}

#[test]
fn measure_without_configuration_fails() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    assert_eq!(detector.measure(&mut NoDelay), Err(Error::MeasureFailed));
}

#[test]
fn calibration_needed_and_recalibrate() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::default(), &mut NoDelay)
        .unwrap();

    model.borrow_mut().require_calibration();
    assert!(detector.measure(&mut NoDelay).unwrap().calibration_needed);

    detector.recalibrate(&mut NoDelay).unwrap();
    assert!(!detector.measure(&mut NoDelay).unwrap().calibration_needed);
}

#[test]
fn busy_wait_is_bounded() {
    let model = model();
    model.borrow_mut().set_busy_polls(100);
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector.set_poll_limits(PollLimits {
        interval_us: 1,
        max_polls: 10,
    });

    assert_eq!(
        detector.configure(&DistanceConfig::default(), &mut NoDelay),
        Err(Error::Timeout)
    );
}

#[test]
fn wrong_address_is_a_bus_error() {
    let model = model();
    let mut device = Xm125::with_address(FakeI2c::new(&model), xm125::GND_DEVICE_ADDRESS);
    assert!(matches!(device.application_id(), Err(Error::I2c(_))));
}

#[test]
fn builder_converts_units() {
    let config = DistanceConfig::new(150, 1800)
        .with_threshold_sensitivity(0.8)
        .with_signal_quality(30.0)
        .with_fixed_strength_threshold_db(-12.3456);

    assert_eq!((config.start_mm, config.end_mm), (150, 1800));
    assert_eq!(config.threshold_sensitivity.permille(), 800);
    assert_eq!(config.signal_quality.millidb(), 30_000);
    assert_eq!(config.fixed_strength_threshold_mdb, -12_346);
    assert_eq!(
        config.threshold_method,
        xm125::registers::distance::ThresholdMethod::FixedStrength
    );
}

#[test]
fn reconfigure_replaces_a_locked_configuration() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::new(300, 1000), &mut NoDelay)
        .unwrap();
    detector.measure(&mut NoDelay).unwrap();

    // The 1200 mm reflector is outside the first interval and inside the second.
    detector
        .reconfigure(&DistanceConfig::new(1000, 2500), &mut NoDelay)
        .unwrap();
    let measurement = detector.measure(&mut NoDelay).unwrap();
    let distances: Vec<u32> = measurement.peaks.iter().map(|p| p.distance_mm).collect();
    assert_eq!(distances, vec![1200]);
    assert_eq!(
        detector.measure_counter().unwrap(),
        1,
        "the restart reset the counter"
    );
}

#[test]
fn reconfigure_on_a_fresh_module_just_configures() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .reconfigure(&DistanceConfig::default(), &mut NoDelay)
        .unwrap();
    assert_eq!(detector.measure(&mut NoDelay).unwrap().peaks.len(), 2);
}

#[test]
fn reconfigure_recovers_from_an_interrupted_measurement() {
    let model = model();
    let mut detector = Xm125::new(FakeI2c::new(&model))
        .into_distance_detector()
        .unwrap();
    detector
        .configure(&DistanceConfig::new(300, 1000), &mut NoDelay)
        .unwrap();

    // A host reset in the middle of a measurement: the command still runs, and the module
    // rejects every command (reset included) until it ends.
    model.borrow_mut().set_busy_polls(15);
    detector
        .device()
        .write_register(xm125::registers::distance::CommandRegister(
            xm125::registers::distance::Command::MeasureDistance,
        ))
        .unwrap();
    assert!(detector.status().unwrap().busy());

    detector.set_poll_limits(PollLimits {
        interval_us: 1,
        max_polls: 20,
    });
    detector
        .reconfigure(&DistanceConfig::new(1000, 2500), &mut NoDelay)
        .unwrap();
    assert!(!detector.status().unwrap().busy());
}
