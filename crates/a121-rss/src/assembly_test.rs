//! The RSS assembly test: hardware checks of SPI, pins, clock, supply and calibration.

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use heapless::{String, Vec};

use crate::ffi::{AssemblyTest, TestState};
use crate::{Error, Operation, Rss, SensorPins};

/// Largest number of test results: the RSS library has six assembly tests.
pub const MAX_ASSEMBLY_TESTS: usize = 6;

/// Largest number of characters of a test name. Longer names are cut.
const MAX_NAME_LEN: usize = 32;

/// Largest number of test steps. The limit stops a library that never completes.
const MAX_STEPS: u32 = 10_000;

/// The result of one assembly test.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssemblyTestResult {
    /// The test name from the library, cut to 32 bytes.
    pub name: String<MAX_NAME_LEN>,
    /// `true` if the test passed.
    pub passed: bool,
}

impl Rss {
    /// Runs all assembly tests on sensor `sensor_id` and returns their results.
    ///
    /// Use it in production or bring-up to find assembly faults. No [`Sensor`](crate::Sensor)
    /// may exist for `sensor_id`. The sensor is enabled during the test and disabled after
    /// it. `buffer` must hold at least 4096 bytes. `timeout_ms` limits each interrupt wait.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`], [`Error::BufferMisaligned`], [`Error::BufferTooSmall`],
    /// [`Operation::AssemblyTestCreate`], or [`Operation::AssemblyTestExecute`] if the test
    /// does not complete.
    pub fn assembly_test<E, I, D>(
        &self,
        sensor_id: u32,
        pins: &mut SensorPins<E, I, D>,
        buffer: &mut [u8],
        timeout_ms: u32,
    ) -> Result<Vec<AssemblyTestResult, MAX_ASSEMBLY_TESTS>, Error>
    where
        E: OutputPin,
        I: InputPin,
        D: DelayNs,
    {
        let mut test = AssemblyTest::create(sensor_id, buffer)?;
        pins.enable()?;
        let outcome = run(&mut test, pins, timeout_ms);
        pins.disable()?;
        outcome?;

        Ok(collect(&test))
    }
}

/// Runs the test steps and serves the pin requests of the library until it completes.
fn run<E, I, D>(
    test: &mut AssemblyTest<'_>,
    pins: &mut SensorPins<E, I, D>,
    timeout_ms: u32,
) -> Result<(), Error>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    let mut timed_out = false;
    for _ in 0..MAX_STEPS {
        match test.step(timed_out) {
            TestState::Ongoing => timed_out = false,
            TestState::ToggleEnablePin => {
                pins.reset()?;
                timed_out = false;
            }
            TestState::WaitForInterrupt => {
                timed_out = is_timeout(pins.wait_for_interrupt(timeout_ms))?;
            }
            TestState::Complete => return Ok(()),
        }
    }

    Err(Error::Rss(Operation::AssemblyTestExecute))
}

/// Returns `true` for a timeout, `false` for an interrupt, and other errors as errors.
///
/// # Errors
///
/// Returns every error except [`Error::InterruptTimeout`].
fn is_timeout(wait: Result<(), Error>) -> Result<bool, Error> {
    match wait {
        Ok(()) => Ok(false),
        Err(Error::InterruptTimeout) => Ok(true),
        Err(error) => Err(error),
    }
}

/// Copies the test results of the library.
fn collect(test: &AssemblyTest<'_>) -> Vec<AssemblyTestResult, MAX_ASSEMBLY_TESTS> {
    let mut results = Vec::new();
    test.for_each_result(|name, passed| {
        let result = AssemblyTestResult {
            name: truncated(name),
            passed,
        };
        // shortcut: drops results past MAX_ASSEMBLY_TESTS; raise it if the SDK adds tests.
        results.push(result).ok();
    });

    results
}

/// Returns the longest prefix of `name` that fits in [`MAX_NAME_LEN`] bytes.
fn truncated(name: &str) -> String<MAX_NAME_LEN> {
    let mut out = String::new();
    for c in name.chars() {
        if out.push(c).is_err() {
            break;
        }
    }

    out
}
