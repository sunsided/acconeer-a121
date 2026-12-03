//! Kani proof harnesses for the driver state machines. Built only under `cargo kani`.
//!
//! The harnesses run the driver against [`ModelI2c`], a bus whose answers are free
//! (`kani::any()`): every register value, and a bus error on any transfer. A proof
//! therefore covers every module behavior, not one scripted run. Loops over status polls
//! are bounded by [`MAX_POLLS`], so the proofs hold for poll limits up to that bound.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, Operation};
use xm125_registers::distance::MAX_PEAKS;
use xm125_registers::{breathing, cargo, distance, presence};

use crate::app::{App, Status};
use crate::units::{milli_signed, milli_unsigned};
use crate::{
    BreathingApp, CargoApp, DistanceDetector, Error, PollLimits, PresenceDetector, Sensitivity,
    Xm125,
};

/// Largest `max_polls` of the bounded harnesses.
const MAX_POLLS: u32 = 3;

/// A bus that answers every read with free bytes and may fail any transfer.
///
/// After `free_reads` reads it answers with zeros: a status of zero is idle and without
/// errors, so the driver's polls end. That bounds the harnesses with free poll limits.
struct ModelI2c {
    /// Number of reads with free answers. Later reads return zeros.
    free_reads: u32,
    /// Read transfers so far.
    reads: u32,
    /// Write transfers so far.
    writes: u32,
}

impl ModelI2c {
    /// Creates a bus with `free_reads` reads of free answers.
    fn new(free_reads: u32) -> Self {
        Self {
            free_reads,
            reads: 0,
            writes: 0,
        }
    }
}

impl ErrorType for ModelI2c {
    type Error = ErrorKind;
}

impl I2c for ModelI2c {
    fn transaction(
        &mut self,
        _address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        if kani::any() {
            return Err(ErrorKind::Other);
        }

        for operation in operations {
            match operation {
                Operation::Write(_) => self.writes += 1,
                Operation::Read(buffer) => {
                    self.reads += 1;
                    // The driver reads at most 8 registers per transfer.
                    let answer: [u8; 32] = if self.reads <= self.free_reads {
                        kani::any()
                    } else {
                        [0; 32]
                    };
                    buffer.copy_from_slice(&answer[..buffer.len()]);
                }
            }
        }

        Ok(())
    }
}

/// A delay that records the requested waits instead of waiting.
#[derive(Default)]
struct ModelDelay {
    /// Number of waits.
    calls: u32,
    /// Sum of all waits, in microseconds.
    total_us: u64,
}

impl DelayNs for ModelDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.calls += 1;
        self.total_us += u64::from(ns.div_ceil(1_000));
    }

    fn delay_us(&mut self, us: u32) {
        self.calls += 1;
        self.total_us += u64::from(us);
    }
}

/// Returns free poll limits with at most [`MAX_POLLS`] polls.
fn bounded_limits() -> PollLimits {
    let limits = PollLimits {
        interval_us: kani::any(),
        max_polls: kani::any(),
    };
    kani::assume(limits.max_polls <= MAX_POLLS);
    limits
}

/// Returns the module of an application handle with a free bus.
fn app<S: Status>(limits: PollLimits) -> App<ModelI2c, S> {
    let mut app = App::new(Xm125::new(ModelI2c::new(u32::MAX)));
    app.limits = limits;
    app
}

/// Checks that a command waits at most `max_polls` status reads before and after the
/// write, and at most `max_polls` intervals each time.
fn check_run_is_bounded<S: Status>() {
    let limits = bounded_limits();
    let mut app = app::<S>(limits);
    let mut delay = ModelDelay::default();

    let result = app.run(distance::Start(0), &mut delay);

    let polls = 2 * limits.max_polls;
    assert!(app.device.i2c.reads <= polls);
    assert!(delay.calls <= polls);
    assert!(delay.total_us <= u64::from(polls) * u64::from(limits.interval_us));
    if limits.max_polls == 0 {
        assert!(matches!(result, Err(Error::Timeout)));
    }
}

/// Checks that a restart reads the status and polls at most `max_polls` times until idle
/// and at most `max_polls` times until the module answers fresh.
fn check_restart_is_bounded<S: Status>() {
    let limits = bounded_limits();
    let mut app = app::<S>(limits);
    let mut delay = ModelDelay::default();

    let _ = app.make_configurable(&mut delay);

    // One status read, the idle wait, then an application ID and a status per poll.
    assert!(app.device.i2c.reads <= 1 + 3 * limits.max_polls);
    assert!(app.device.i2c.writes <= 1 + 4 * limits.max_polls);
    assert!(delay.calls <= 2 * limits.max_polls);
    assert!(delay.total_us <= 2 * u64::from(limits.max_polls) * u64::from(limits.interval_us));
}

/// A distance detector command ends within its poll limits.
#[kani::proof]
#[kani::unwind(5)]
fn distance_run_is_bounded() {
    check_run_is_bounded::<distance::DetectorStatus>();
}

/// A presence detector command ends within its poll limits.
#[kani::proof]
#[kani::unwind(5)]
fn presence_run_is_bounded() {
    check_run_is_bounded::<presence::DetectorStatus>();
}

/// A breathing application command ends within its poll limits.
#[kani::proof]
#[kani::unwind(5)]
fn breathing_run_is_bounded() {
    check_run_is_bounded::<breathing::AppStatus>();
}

/// A cargo application command ends within its poll limits.
#[kani::proof]
#[kani::unwind(5)]
fn cargo_run_is_bounded() {
    check_run_is_bounded::<cargo::ApplicationStatus>();
}

/// A distance detector restart ends within its poll limits.
#[kani::proof]
#[kani::unwind(5)]
fn distance_restart_is_bounded() {
    check_restart_is_bounded::<distance::DetectorStatus>();
}

/// A cargo application restart ends within its poll limits. Its command register is at
/// another address.
#[kani::proof]
#[kani::unwind(5)]
fn cargo_restart_is_bounded() {
    check_restart_is_bounded::<cargo::ApplicationStatus>();
}

/// A block read of up to 17 registers at any address splits into transfers of at most 8
/// registers and never panics, also where the address wraps.
#[kani::proof]
#[kani::unwind(10)]
fn read_block_never_panics() {
    let mut device = Xm125::new(ModelI2c::new(u32::MAX));
    let mut values = [0_u32; 17];
    let len: usize = kani::any();
    kani::assume(len <= values.len());

    if device.read_block(kani::any(), &mut values[..len]).is_ok() {
        assert_eq!(device.i2c.reads as usize, len.div_ceil(8));
    }
}

/// A distance measurement decodes any register values without panics and returns at
/// most [`MAX_PEAKS`] peaks.
#[kani::proof]
#[kani::unwind(12)]
fn distance_measure_decodes_any_result() {
    let mut detector = DistanceDetector::new(Xm125::new(ModelI2c::new(u32::MAX)));
    detector.set_poll_limits(PollLimits {
        interval_us: kani::any(),
        max_polls: 1,
    });

    if let Ok(measurement) = detector.measure(&mut ModelDelay::default()) {
        assert!(measurement.peaks.len() <= MAX_PEAKS);
    }
}

/// The presence and breathing results decode any register values without panics.
#[kani::proof]
#[kani::unwind(5)]
fn presence_and_breathing_results_decode_any_value() {
    let mut presence = PresenceDetector::new(Xm125::new(ModelI2c::new(u32::MAX)));
    let _ = presence.read_result();

    let mut breathing = BreathingApp::new(Xm125::new(ModelI2c::new(u32::MAX)));
    let _ = breathing.read_result();
}

/// A cargo presence burst extends the poll limit by the burst length for any limits,
/// without overflow, and restores the limits afterwards. The bus turns idle after at most
/// two free reads, so the proof needs no bound on the limits.
#[kani::proof]
#[kani::unwind(9)]
fn cargo_presence_burst_restores_limits() {
    let free_reads: u32 = kani::any();
    kani::assume(free_reads <= 2);
    let mut app = CargoApp::new(Xm125::new(ModelI2c::new(free_reads)));
    let limits = PollLimits {
        interval_us: kani::any(),
        max_polls: kani::any(),
    };
    app.set_poll_limits(limits);

    let _ = app.measure_presence(&mut ModelDelay::default());

    assert_eq!(app.poll_limits(), limits);
}

/// The unit conversions accept every `f32`, NaN and infinities included, without panics,
/// and the sensitivity stays in 0 to 1000 per-mille.
#[kani::proof]
fn unit_conversions_accept_any_float() {
    let value: f32 = kani::any();

    assert!(Sensitivity::from_fraction(value).permille() <= 1000);
    let _ = milli_signed(value);
    let _ = milli_unsigned(value);
}
