//! Arduino MKR WiFi 1010 firmware for a first hardware test of the `xm125` driver.
//!
//! The board wakes the XM125, checks that it runs the I²C Distance Detector, configures
//! it, and logs the detected distances twice per second over RTT (defmt).
//!
//! With the `presence` feature, the board expects the I²C Presence Detector instead, starts
//! it, and logs the presence result twice per second. The XM125 then needs the presence
//! image (`task flash APP=presence`).
//!
//! With the `breathing` feature, the board starts the I²C Breathing Reference Application
//! and logs its state and breathing rate twice per second (`task flash APP=breathing`).
//!
//! With the `cargo` feature, the board configures the I²C Cargo Example Application for a
//! 10 ft container and logs a fill level measurement and a 5 s presence burst in turn
//! (`task flash APP=cargo`).
//!
//! The application features exclude each other.
//!
//! Wiring (both boards powered over USB, 3.3 V logic, common GND):
//!
//! | MKR pin    | SAMD21 | XE125 signal |
//! |------------|--------|--------------|
//! | D11 (SDA)  | PA08   | I2C-SDA      |
//! | D12 (SCL)  | PA09   | I2C-SCL      |
//! | D2         | PA10   | WAKE-UP      |
//! | D3         | PA11   | MCU-INT      |
//! | GND        |        | GND          |
#![no_std]
#![no_main]

#[cfg(any(
    all(feature = "presence", feature = "breathing"),
    all(feature = "presence", feature = "cargo"),
    all(feature = "breathing", feature = "cargo"),
))]
compile_error!("enable at most one of the features presence, breathing and cargo");

use atsamd_hal as hal;
use defmt_rtt as _;
use panic_probe as _;

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use hal::clock::GenericClockController;
use hal::delay::Delay;
use hal::fugit::RateExtU32;
use hal::gpio::{AlternateD, PA08, PA09, Pin, Pins, Reset};
use hal::pac::{CorePeripherals, Peripherals};
use hal::sercom::i2c;
use xm125::Xm125;

/// Longest wait for `MCU_INT` after `WAKE_UP`, in milliseconds.
const READY_TIMEOUT_MS: u32 = 2_000;

/// Duration of the WAKE_UP low phase before waking the module, in milliseconds.
const WAKE_LOW_MS: u32 = 20;

/// Half period of the manual SCL clock during bus recovery, in microseconds (about 100 kHz).
const RECOVERY_HALF_PERIOD_US: u32 = 5;

/// Pause between two measurements, in milliseconds.
const MEASURE_INTERVAL_MS: u32 = 500;

#[cortex_m_rt::entry]
fn main() -> ! {
    let mut peripherals = Peripherals::take().expect("peripherals are taken once, here");
    let core = CorePeripherals::take().expect("core peripherals are taken once, here");
    let mut clocks = GenericClockController::with_internal_32kosc(
        peripherals.gclk,
        &mut peripherals.pm,
        &mut peripherals.sysctrl,
        &mut peripherals.nvmctrl,
    );
    let mut delay = Delay::new(core.SYST, &mut clocks);
    let pins = Pins::new(peripherals.port);

    let mut wake_up = pins.pa10.into_push_pull_output();
    let mut mcu_int = pins.pa11.into_pull_down_input();

    let (sda, scl) = recover_bus(pins.pa08, pins.pa09, &mut delay);
    let gclk0 = clocks.gclk0();
    let sercom2_clock = clocks
        .sercom2_core(&gclk0)
        .expect("SERCOM2 clock is free at startup");
    let pads = i2c::Pads::new(sda, scl);
    let i2c = i2c::Config::new(
        &peripherals.pm,
        peripherals.sercom2,
        pads,
        sercom2_clock.freq(),
    )
    .baud(100.kHz())
    .enable();

    // A low phase on WAKE_UP puts the module into low power, so it restarts its interface
    // when it wakes again; this clears a state left by an interrupted earlier session.
    defmt::info!("waking the XM125");
    wake_up.set_low().ok();
    delay.delay_ms(WAKE_LOW_MS);
    wake_up.set_high().ok();
    wait_ready(&mut mcu_int, &mut delay);

    let mut device = Xm125::new(i2c);
    match device.version() {
        Ok(v) => defmt::info!("RSS version {}.{}.{}", v.major(), v.minor(), v.patch()),
        Err(e) => defmt::error!("version read failed: {}", defmt::Debug2Format(&e)),
    }

    #[cfg(feature = "presence")]
    run_presence(device, &mut pins.pb10.into_pull_down_input(), &mut delay);
    #[cfg(feature = "breathing")]
    run_breathing(device, &mut delay);
    #[cfg(feature = "cargo")]
    run_cargo(device, &mut delay);
    #[cfg(not(any(feature = "presence", feature = "breathing", feature = "cargo")))]
    run_distance(device, &mut delay);
}

/// Configures the distance detector and logs its peaks forever.
#[cfg(not(any(feature = "presence", feature = "breathing", feature = "cargo")))]
fn run_distance<I: embedded_hal::i2c::I2c, D: DelayNs>(device: Xm125<I>, delay: &mut D) -> ! {
    use xm125::DistanceConfig;

    // More sensitive than the defaults (0.5, 20.8 dB): a hand is a weak reflector and
    // drops below the CFAR threshold beyond about 45 cm with the defaults.
    let config = DistanceConfig::new(200, 2000)
        .with_threshold_sensitivity(0.8)
        .with_signal_quality(30.0);

    let mut detector = match device.into_distance_detector() {
        Ok(detector) => detector,
        Err(e) => halt("not the distance detector application", &e),
    };
    // reconfigure() also resets a configuration that survived a reset of the MKR.
    if let Err(e) = detector.reconfigure(&config, delay) {
        halt("configuration failed", &e);
    }
    defmt::info!(
        "configured {}..{} mm, measuring",
        config.start_mm,
        config.end_mm
    );

    loop {
        measure_once(&mut detector, delay);
        delay.delay_ms(MEASURE_INTERVAL_MS);
    }
}

/// Configures and starts the presence detector and logs its result forever.
///
/// The detection also drives `MISC_GPIO0` on the XM125. Wire it to MKR pin D4 (PB10): the log
/// shows its level next to each result.
#[cfg(feature = "presence")]
fn run_presence<I: embedded_hal::i2c::I2c, D: DelayNs>(
    device: Xm125<I>,
    gpio: &mut impl InputPin,
    delay: &mut D,
) -> ! {
    let config = xm125::PresenceConfig::default().with_detection_on_gpio(true);

    let mut detector = match device.into_presence_detector() {
        Ok(detector) => detector,
        Err(e) => halt("not the presence detector application", &e),
    };
    // reconfigure() also resets a configuration that survived a reset of the MKR.
    if let Err(e) = detector.reconfigure(&config, delay) {
        halt("configuration failed", &e);
    }

    if let Err(e) = detector.start(delay) {
        halt("start failed", &e);
    }

    defmt::info!(
        "presence detector running, {}..{} mm",
        config.start_mm,
        config.end_mm
    );

    loop {
        match detector.read_result() {
            Ok(r) => defmt::info!(
                "presence {} (sticky {}), GPIO0 {}, {} mm, intra {}, inter {} ({} °C)",
                r.detected,
                r.detected_sticky,
                gpio.is_high().unwrap_or(false),
                r.distance_mm,
                r.intra_score,
                r.inter_score,
                r.temperature
            ),
            Err(e) => defmt::error!("read failed: {}", defmt::Debug2Format(&e)),
        }

        delay.delay_ms(MEASURE_INTERVAL_MS);
    }
}

/// Configures and starts the breathing application and logs its result forever.
#[cfg(feature = "breathing")]
fn run_breathing<I: embedded_hal::i2c::I2c, D: DelayNs>(device: Xm125<I>, delay: &mut D) -> ! {
    let config = xm125::BreathingConfig::default();

    let mut app = match device.into_breathing_app() {
        Ok(app) => app,
        Err(e) => halt("not the breathing application", &e),
    };
    // reconfigure() also resets a configuration that survived a reset of the MKR.
    if let Err(e) = app.reconfigure(&config, delay) {
        halt("configuration failed", &e);
    }

    if let Err(e) = app.start(delay) {
        halt("start failed", &e);
    }

    defmt::info!(
        "breathing application running, {}..{} mm",
        config.start_mm,
        config.end_mm
    );

    loop {
        match app.read_result() {
            Ok(r) => defmt::info!(
                "state {}, ready {} (sticky {}), {} bpm ({} °C)",
                r.state,
                r.result_ready,
                r.result_ready_sticky,
                r.rate_bpm,
                r.temperature
            ),
            Err(e) => defmt::error!("read failed: {}", defmt::Debug2Format(&e)),
        }

        delay.delay_ms(MEASURE_INTERVAL_MS);
    }
}

/// Configures the cargo application for a 10 ft container and measures forever: the fill
/// level, then a presence burst.
#[cfg(feature = "cargo")]
fn run_cargo<I: embedded_hal::i2c::I2c, D: DelayNs>(device: Xm125<I>, delay: &mut D) -> ! {
    use xm125::registers::cargo::ContainerSize;

    let config = xm125::CargoConfig::new(ContainerSize::Feet10).with_presence(true);

    let mut app = match device.into_cargo_app() {
        Ok(app) => app,
        Err(e) => halt("not the cargo application", &e),
    };
    // reconfigure() also resets a configuration that survived a reset of the MKR.
    if let Err(e) = app.reconfigure(&config, delay) {
        halt("configuration failed", &e);
    }

    defmt::info!("cargo application configured, 10 ft container");

    loop {
        match app.measure_utilization(delay) {
            Ok(u) => defmt::info!(
                "fill level {} mm ({} %), cargo at {} mm ({} °C)",
                u.level_mm,
                u.level_percent,
                u.distance_mm,
                u.temperature
            ),
            Err(e) => defmt::error!("fill level failed: {}", defmt::Debug2Format(&e)),
        }

        match app.measure_presence(delay) {
            Ok(p) => defmt::info!(
                "presence {}, max inter {}, max intra {} ({} °C)",
                p.detected,
                p.max_inter_score,
                p.max_intra_score,
                p.temperature
            ),
            Err(e) => defmt::error!("presence burst failed: {}", defmt::Debug2Format(&e)),
        }

        delay.delay_ms(MEASURE_INTERVAL_MS);
    }
}

/// Frees an I²C bus that a slave holds low after an interrupted transfer, then hands the
/// pins to SERCOM2.
///
/// Clocks SCL by hand (open drain: drive low, or release to the pull-up) up to nine times
/// until SDA is released, then sends a STOP condition. This is the recovery of the I²C
/// specification (UM10204, section 3.1.16).
fn recover_bus(
    sda: Pin<PA08, Reset>,
    scl: Pin<PA09, Reset>,
    delay: &mut impl DelayNs,
) -> (Pin<PA08, AlternateD>, Pin<PA09, AlternateD>) {
    let mut sda = sda.into_pull_up_input();
    let mut scl = scl.into_pull_up_input();
    delay.delay_us(RECOVERY_HALF_PERIOD_US);

    let mut clocks = 0;
    while clocks < 9 && sda.is_low().unwrap_or(false) {
        let mut low = scl.into_push_pull_output();
        low.set_low().ok();
        delay.delay_us(RECOVERY_HALF_PERIOD_US);
        scl = low.into_pull_up_input();
        delay.delay_us(RECOVERY_HALF_PERIOD_US);
        clocks += 1;
    }

    if clocks > 0 {
        defmt::warn!("I²C bus was held low; released after {} clocks", clocks);
    }

    // STOP: SDA rises while SCL is high.
    let mut scl_low = scl.into_push_pull_output();
    scl_low.set_low().ok();
    let mut sda_low = sda.into_push_pull_output();
    sda_low.set_low().ok();
    delay.delay_us(RECOVERY_HALF_PERIOD_US);
    let scl = scl_low.into_pull_up_input();
    delay.delay_us(RECOVERY_HALF_PERIOD_US);
    let sda = sda_low.into_pull_up_input();
    delay.delay_us(RECOVERY_HALF_PERIOD_US);

    (sda.into_alternate(), scl.into_alternate())
}

/// Waits until `MCU_INT` is high, or warns after [`READY_TIMEOUT_MS`] and continues.
fn wait_ready(mcu_int: &mut impl InputPin, delay: &mut impl DelayNs) {
    for _ in 0..READY_TIMEOUT_MS {
        if mcu_int.is_high().unwrap_or(false) {
            defmt::info!("XM125 ready");
            return;
        }

        delay.delay_ms(1);
    }

    defmt::warn!("MCU_INT stayed low; is it wired to D3? Trying the bus anyway");
}

/// Measures once, recalibrates when the module asks for it, and logs the peaks.
#[cfg(not(any(feature = "presence", feature = "breathing", feature = "cargo")))]
fn measure_once<I: embedded_hal::i2c::I2c, D: DelayNs>(
    detector: &mut xm125::DistanceDetector<I>,
    delay: &mut D,
) {
    let measurement = match detector.measure(delay) {
        Ok(m) => m,
        Err(e) => {
            defmt::error!("measure failed: {}", defmt::Debug2Format(&e));
            return;
        }
    };

    if measurement.peaks.is_empty() {
        defmt::info!("no peak ({} °C)", measurement.temperature);
    }

    for (index, peak) in measurement.peaks.iter().enumerate() {
        defmt::info!(
            "peak {}: {} mm, strength {} mdB ({} °C)",
            index,
            peak.distance_mm,
            peak.strength_mdb,
            measurement.temperature
        );
    }

    if measurement.calibration_needed {
        defmt::warn!("recalibrating");
        if let Err(e) = detector.recalibrate(delay) {
            defmt::error!("recalibration failed: {}", defmt::Debug2Format(&e));
        }
    }
}

/// Logs a fatal error and stops.
fn halt(context: &str, error: &impl core::fmt::Debug) -> ! {
    defmt::error!("{}: {}", context, defmt::Debug2Format(error));
    loop {
        cortex_m::asm::wfi();
    }
}
