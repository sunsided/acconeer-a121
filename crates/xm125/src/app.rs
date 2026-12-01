//! The command flow that all I²C applications share: status polls, commands and restarts.

use core::convert::Infallible;
use core::marker::PhantomData;

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use xm125_registers::common::{ApplicationId, MeasureCounter, RESET_MODULE_COMMAND};
use xm125_registers::{ReadableRegister, WritableRegister, breathing, cargo, distance, presence};

use crate::{Error, PollLimits, Xm125};

/// The detector status register of one application, with the bits the shared flow reads.
pub(crate) trait Status: ReadableRegister<Error = Infallible> {
    /// The application that has this status register.
    const APPLICATION: ApplicationId;

    /// Address of the command register of the application. Only the cargo application
    /// has it elsewhere.
    const COMMAND_ADDRESS: u16 = 0x0100;

    /// Returns `true` while a command runs.
    fn is_busy(&self) -> bool;

    /// Returns `true` if any error bit is set.
    fn is_failed(&self) -> bool;

    /// Returns `true` if a configuration was applied.
    fn is_applied(&self) -> bool;

    /// Returns `true` if the configuration step that the application needs succeeded.
    fn is_ready(&self) -> bool;

    /// Wraps the status in the error variant of its application.
    fn into_error<E>(self) -> Error<E>;
}

impl Status for distance::DetectorStatus {
    const APPLICATION: ApplicationId = ApplicationId::DistanceDetector;

    fn is_busy(&self) -> bool {
        self.busy()
    }

    fn is_failed(&self) -> bool {
        self.has_error()
    }

    fn is_applied(&self) -> bool {
        self.config_apply_ok()
    }

    fn is_ready(&self) -> bool {
        self.is_configured()
    }

    fn into_error<E>(self) -> Error<E> {
        Error::Detector(self)
    }
}

impl Status for presence::DetectorStatus {
    const APPLICATION: ApplicationId = ApplicationId::PresenceDetector;

    fn is_busy(&self) -> bool {
        self.busy()
    }

    fn is_failed(&self) -> bool {
        self.has_error()
    }

    fn is_applied(&self) -> bool {
        self.config_apply_ok()
    }

    fn is_ready(&self) -> bool {
        self.is_configured()
    }

    fn into_error<E>(self) -> Error<E> {
        Error::PresenceDetector(self)
    }
}

impl Status for breathing::AppStatus {
    const APPLICATION: ApplicationId = ApplicationId::RefAppBreathing;

    fn is_busy(&self) -> bool {
        self.busy()
    }

    fn is_failed(&self) -> bool {
        self.has_error()
    }

    fn is_applied(&self) -> bool {
        self.config_apply_ok()
    }

    fn is_ready(&self) -> bool {
        self.is_configured()
    }

    fn into_error<E>(self) -> Error<E> {
        Error::Breathing(self)
    }
}

impl Status for cargo::ApplicationStatus {
    const APPLICATION: ApplicationId = ApplicationId::ExampleCargo;
    const COMMAND_ADDRESS: u16 = 0x0030;

    fn is_busy(&self) -> bool {
        self.busy()
    }

    fn is_failed(&self) -> bool {
        self.has_error()
    }

    fn is_applied(&self) -> bool {
        self.config_apply_ok()
    }

    fn is_ready(&self) -> bool {
        self.is_configured()
    }

    fn into_error<E>(self) -> Error<E> {
        Error::Cargo(self)
    }
}

/// A module that runs the application of the status register `S`.
#[derive(Debug)]
pub(crate) struct App<I2C, S> {
    /// The module.
    pub(crate) device: Xm125<I2C>,
    /// Bounds for busy waits.
    pub(crate) limits: PollLimits,
    /// The status register type.
    status: PhantomData<S>,
}

impl<I2C: I2c, S: Status> App<I2C, S> {
    /// Wraps a module whose application ID was checked.
    pub(crate) fn new(device: Xm125<I2C>) -> Self {
        Self {
            device,
            limits: PollLimits::default(),
            status: PhantomData,
        }
    }

    /// Reads the detector status.
    pub(crate) fn status(&mut self) -> Result<S, Error<I2C::Error>> {
        self.device.read_register::<S>()
    }

    /// Waits for an idle module and fails if a configuration was applied before.
    pub(crate) fn ensure_unconfigured<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        if self.wait_not_busy(delay)?.is_applied() {
            return Err(Error::AlreadyConfigured);
        }

        Ok(())
    }

    /// Runs `command` and then checks that the configuration is ready.
    pub(crate) fn apply<C: WritableRegister, D: DelayNs>(
        &mut self,
        command: C,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        self.run(command, delay)?;

        let status = self.status()?;
        if status.is_ready() {
            Ok(())
        } else {
            Err(status.into_error())
        }
    }

    /// Restarts the module if it holds a configuration, a running command or an error.
    pub(crate) fn make_configurable<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        let status = self.status()?;
        if status.is_applied() || status.is_failed() || status.is_busy() {
            self.restart(delay)?;
        }

        Ok(())
    }

    /// Reads the number of measurements since the module started.
    pub(crate) fn measure_counter(&mut self) -> Result<u32, Error<I2C::Error>> {
        Ok(self.device.read_register::<MeasureCounter>()?.0)
    }

    /// Restarts the module and returns the plain module.
    pub(crate) fn reset_module(mut self) -> Result<Xm125<I2C>, Error<I2C::Error>> {
        self.device
            .write_raw(S::COMMAND_ADDRESS, RESET_MODULE_COMMAND)?;
        Ok(self.device)
    }

    /// Waits until the module is idle, writes a command and waits until it ends.
    pub(crate) fn run<C: WritableRegister, D: DelayNs>(
        &mut self,
        command: C,
        delay: &mut D,
    ) -> Result<(), Error<I2C::Error>> {
        self.wait_not_busy(delay)?;
        self.device.write_register(command)?;
        self.wait_not_busy(delay)?;

        Ok(())
    }

    /// Sends `RESET_MODULE` and polls until the restarted module answers with a fresh state.
    ///
    /// The module keeps answering as its old self for a moment after the command, so an
    /// answer alone does not prove the restart. Every reason to restart (an applied
    /// configuration, an error, a busy command) shows in the old status, so the restart is
    /// done once the status has none of them.
    ///
    /// The module rejects every command, `RESET_MODULE` included, while one runs, so a
    /// command left running by an earlier session must end first.
    fn restart<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        self.wait_idle(delay)?;
        self.device
            .write_raw(S::COMMAND_ADDRESS, RESET_MODULE_COMMAND)?;

        for _ in 0..self.limits.max_polls {
            delay.delay_us(self.limits.interval_us);

            // The module does not acknowledge while it restarts.
            match self.restarted() {
                Ok(true) => return Ok(()),
                Ok(false) | Err(Error::I2c(_)) => {}
                Err(e) => return Err(e),
            }
        }

        Err(Error::Timeout)
    }

    /// Polls the status until no command runs. Unlike [`Self::wait_not_busy`], error bits
    /// do not stop the wait: a restart is the way out of them.
    fn wait_idle<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>> {
        for _ in 0..self.limits.max_polls {
            if !self.status()?.is_busy() {
                return Ok(());
            }

            delay.delay_us(self.limits.interval_us);
        }

        Err(Error::Timeout)
    }

    /// Returns `true` if the module runs the application of `S` with a fresh status.
    fn restarted(&mut self) -> Result<bool, Error<I2C::Error>> {
        self.device.expect_application(S::APPLICATION)?;

        let status = self.status()?;
        Ok(!status.is_applied() && !status.is_failed() && !status.is_busy())
    }

    /// Polls the status until `busy` clears. Fails on error bits or after the poll limit.
    fn wait_not_busy<D: DelayNs>(&mut self, delay: &mut D) -> Result<S, Error<I2C::Error>> {
        for _ in 0..self.limits.max_polls {
            let status = self.status()?;
            if status.is_failed() {
                return Err(status.into_error());
            }

            if !status.is_busy() {
                return Ok(status);
            }

            delay.delay_us(self.limits.interval_us);
        }

        Err(Error::Timeout)
    }
}
