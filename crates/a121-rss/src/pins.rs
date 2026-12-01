//! The sensor control pins: enable, interrupt, and a delay source.

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

use crate::Error;

/// Time for the sensor crystal to become stable after a change of the enable pin, in
/// milliseconds.
const ENABLE_SETTLE_MS: u32 = 2;

/// Interval between two reads of the interrupt pin while the code waits, in microseconds.
const POLL_INTERVAL_US: u32 = 100;

/// Number of interrupt pin polls in one millisecond.
const POLLS_PER_MS: u32 = 1000 / POLL_INTERVAL_US;

/// The pins that control one A121 sensor, and a delay source.
///
/// A `Sensor` borrows these pins while it exists. The assembly test
/// (`Rss::assembly_test`) uses them without a sensor.
#[derive(Debug)]
pub struct SensorPins<E, I, D> {
    /// The enable pin (`ENABLE`). High powers the sensor on.
    pub enable: E,
    /// The interrupt pin (`INTERRUPT`). The sensor sets it high when data is ready.
    pub interrupt: I,
    /// The delay source for the settle times and the interrupt polling.
    pub delay: D,
}

impl<E, I, D> SensorPins<E, I, D>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    /// Sets the enable pin high and waits until the sensor crystal is stable.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the pin fails.
    pub fn enable(&mut self) -> Result<(), Error> {
        self.enable.set_high().map_err(|_| Error::Pin)?;
        self.delay.delay_ms(ENABLE_SETTLE_MS);

        Ok(())
    }

    /// Sets the enable pin low and waits, so the sensor is in a known state.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the pin fails.
    pub fn disable(&mut self) -> Result<(), Error> {
        self.enable.set_low().map_err(|_| Error::Pin)?;
        self.delay.delay_ms(ENABLE_SETTLE_MS);

        Ok(())
    }

    /// Disables and enables the sensor, which resets it.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the pin fails.
    pub fn reset(&mut self) -> Result<(), Error> {
        self.disable()?;
        self.enable()
    }

    /// Polls the interrupt pin until it is high, for at most `timeout_ms` milliseconds.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InterruptTimeout`] if the pin stays low, and [`Error::Pin`] if the
    /// pin fails.
    pub fn wait_for_interrupt(&mut self, timeout_ms: u32) -> Result<(), Error> {
        let polls = timeout_ms.saturating_mul(POLLS_PER_MS);
        // One poll more than delays, so the total wait stays within `timeout_ms`.
        for poll in 0..=polls {
            if self.interrupt.is_high().map_err(|_| Error::Pin)? {
                return Ok(());
            }

            if poll < polls {
                self.delay.delay_us(POLL_INTERVAL_US);
            }
        }

        Err(Error::InterruptTimeout)
    }
}

#[cfg(feature = "async")]
impl<E, I, D> SensorPins<E, I, D>
where
    I: embedded_hal_async::digital::Wait,
{
    /// Waits until the interrupt pin is high, without a timeout.
    ///
    /// Put a timeout around the future if the executor has one.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the pin fails.
    pub async fn wait_for_interrupt_async(&mut self) -> Result<(), Error> {
        self.interrupt.wait_for_high().await.map_err(|_| Error::Pin)
    }
}
