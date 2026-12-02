//! One A121 sensor with a typestate lifecycle: idle, prepared, hibernating.

use core::marker::PhantomData;

use a121::{Frame, Metadata, ResultInfo, SensorConfig};
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

use crate::buffer::checked_len;
use crate::ffi::{self, SensorHandle};
use crate::{Calibration, Error, Operation, Rss, SensorPins};

/// Number of calibration attempts. Random disturbances can make one attempt fail.
const CALIBRATION_ATTEMPTS: u32 = 2;

/// Largest number of steps of one calibration attempt.
///
/// The library completes a calibration in a few steps; the limit stops a library that
/// never reports completion.
const MAX_CALIBRATION_STEPS: u32 = 1000;

/// State: the sensor exists but has no measurement config. It can calibrate.
#[derive(Debug)]
pub struct Idle;

/// State: the sensor has a config and can measure.
pub struct Prepared {
    /// The RSS config. The library may use it while the sensor is prepared.
    _config: ffi::Config,
    /// The processing that turns read data into frames.
    processing: ffi::Processing,
    /// The frame layout of the config.
    metadata: Metadata,
    /// The buffer size in bytes that the config needs.
    buffer_size: u32,
}

/// State: the sensor is prepared and hibernates with the enable pin low.
pub struct Hibernating(Prepared);

/// One A121 sensor, controlled through the RSS library.
///
/// The type parameter `S` is the lifecycle state: [`Idle`], [`Prepared`] or
/// [`Hibernating`]. A transition that fails drops the sensor, which destroys the library
/// instance. The pins and the [`Calibration`] stay with the caller, so
/// [`Sensor::create`] and [`Sensor::prepare`] can start again.
///
/// See [`Rss`] for an example.
pub struct Sensor<'a, E, I, D, S = Idle> {
    /// The library sensor instance.
    handle: SensorHandle,
    /// The enable and interrupt pins and the delay source.
    pins: &'a mut SensorPins<E, I, D>,
    /// The lifecycle state.
    state: S,
    /// The library must stay registered while the sensor exists.
    _rss: PhantomData<&'a Rss>,
}

impl<'a, E, I, D, S> Sensor<'a, E, I, D, S>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    /// Writes the sensor status to the library log, for diagnostics after an error.
    pub fn log_status(&self) {
        self.handle.log_status();
    }

    /// Polls the interrupt pin until it is high, for at most `timeout_ms` milliseconds.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InterruptTimeout`] or [`Error::Pin`].
    pub fn wait_for_interrupt(&mut self, timeout_ms: u32) -> Result<(), Error> {
        self.pins.wait_for_interrupt(timeout_ms)
    }

    /// Destroys the library sensor instance and disables the sensor.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the enable pin fails.
    pub fn destroy(self) -> Result<(), Error> {
        drop(self.handle);
        self.pins.disable()
    }

    /// Returns a sensor with the same handle and pins in the state that `f` makes.
    fn map_state<T>(self, f: impl FnOnce(S) -> T) -> Sensor<'a, E, I, D, T> {
        Sensor {
            handle: self.handle,
            pins: self.pins,
            state: f(self.state),
            _rss: PhantomData,
        }
    }
}

#[cfg(feature = "async")]
impl<E, I, D, S> Sensor<'_, E, I, D, S>
where
    I: embedded_hal_async::digital::Wait,
{
    /// Waits until the interrupt pin is high, without a timeout.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`] if the pin fails.
    pub async fn wait_for_interrupt_async(&mut self) -> Result<(), Error> {
        self.pins.wait_for_interrupt_async().await
    }
}

impl<'a, E, I, D> Sensor<'a, E, I, D, Idle>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    /// Enables sensor `sensor_id` (1 on the XM125) and creates its library instance.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`], or [`Operation::SensorCreate`] if the library fails.
    pub fn create(
        _rss: &'a Rss,
        sensor_id: u32,
        pins: &'a mut SensorPins<E, I, D>,
    ) -> Result<Self, Error> {
        pins.enable()?;
        let handle = match SensorHandle::create(sensor_id) {
            Ok(handle) => handle,
            Err(e) => {
                // Leave the sensor powered down on failure; the create error matters more.
                let _ = pins.disable();
                return Err(e);
            }
        };

        Ok(Self {
            handle,
            pins,
            state: Idle,
            _rss: PhantomData,
        })
    }

    /// Calibrates the sensor and returns the result.
    ///
    /// The sensor is reset before and after the calibration, as the SDK requires. One
    /// failed attempt is retried. `buffer` must hold at least [`Rss::buffer_size`] bytes of
    /// the config that comes next. `timeout_ms` limits each interrupt wait.
    ///
    /// # Errors
    ///
    /// Returns the error of the last attempt: [`Error::Pin`],
    /// [`Error::InterruptTimeout`], [`Error::BufferMisaligned`], [`Error::Spi`] or
    /// [`Operation::Calibrate`].
    pub fn calibrate(&mut self, buffer: &mut [u8], timeout_ms: u32) -> Result<Calibration, Error> {
        let mut result = Err(Error::Rss(Operation::Calibrate));
        for _ in 0..CALIBRATION_ATTEMPTS {
            self.pins.reset()?;
            result = self.calibrate_once(buffer, timeout_ms);
            if result.is_ok() {
                break;
            }
        }

        let calibration = result?;
        self.pins.reset()?;

        Ok(calibration)
    }

    /// Runs the calibration steps until the library reports completion.
    fn calibrate_once(&mut self, buffer: &mut [u8], timeout_ms: u32) -> Result<Calibration, Error> {
        let mut calibration = Calibration::empty();
        let handle = &mut self.handle;
        run_steps(self.pins, timeout_ms, Operation::Calibrate, || {
            handle.calibrate_step(&mut calibration, buffer)
        })?;

        Ok(calibration)
    }

    /// Returns the library sensor instance and the pins, for the detector wrappers.
    ///
    /// The detectors prepare and measure the sensor themselves, so they need the sensor in
    /// the [`Idle`] state.
    pub(crate) fn parts(&mut self) -> (&mut SensorHandle, &mut SensorPins<E, I, D>) {
        (&mut self.handle, self.pins)
    }

    /// Prepares the sensor for measurements with `config` and `calibration`.
    ///
    /// `buffer` must hold at least [`Rss::buffer_size`] bytes for `config`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Config`] for an invalid config, [`Error::BufferTooSmall`],
    /// [`Error::BufferMisaligned`], [`Error::Spi`] or [`Error::Rss`]. The sensor is
    /// dropped then.
    pub fn prepare(
        mut self,
        config: &SensorConfig,
        calibration: &Calibration,
        buffer: &mut [u8],
    ) -> Result<Sensor<'a, E, I, D, Prepared>, Error> {
        let rss_config = ffi::Config::new(config)?;
        let buffer_size = rss_config.buffer_size()?;
        check_size(buffer, buffer_size)?;

        let temperature = ffi::calibration_temperature(calibration)?;
        let (processing, metadata) =
            ffi::Processing::create(&rss_config, config.subsweeps.len(), temperature)?;
        self.handle.prepare(&rss_config, calibration, buffer)?;

        Ok(self.map_state(|Idle| Prepared {
            _config: rss_config,
            processing,
            metadata,
            buffer_size,
        }))
    }
}

impl<'a, E, I, D> Sensor<'a, E, I, D, Prepared>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    /// Returns the frame layout of the config.
    #[must_use]
    pub fn metadata(&self) -> &Metadata {
        &self.state.metadata
    }

    /// Returns the buffer size in bytes that [`Sensor::read`] needs.
    #[must_use]
    pub fn buffer_size(&self) -> u32 {
        self.state.buffer_size
    }

    /// Starts a measurement. Wait for the interrupt, then call [`Sensor::read`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] or [`Operation::Measure`].
    pub fn measure(&mut self) -> Result<(), Error> {
        self.handle.measure()
    }

    /// Reads and processes the measured frame.
    ///
    /// The frame lies inside `buffer`. [`ResultInfo::tick`] is always 0: the library
    /// reports no time stamp.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferTooSmall`], [`Error::BufferMisaligned`], [`Error::Spi`],
    /// [`Operation::Read`], or [`Error::InvalidFrame`] if the frame does not match the
    /// metadata.
    pub fn read<'b>(&mut self, buffer: &'b mut [u8]) -> Result<(ResultInfo, Frame<'b>), Error> {
        check_size(buffer, self.state.buffer_size)?;
        self.handle.read(buffer)?;

        let frame_len = usize::try_from(self.state.metadata.frame_data_length)
            .map_err(|_| Error::InvalidFrame)?;
        let (info, data) = self.state.processing.execute(buffer, frame_len)?;
        let frame = Frame::with_metadata(data, &self.state.metadata).ok_or(Error::InvalidFrame)?;

        Ok((info, frame))
    }

    /// Puts the sensor into hibernation and disables it. The config stays.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`], [`Operation::HibernateOn`] or [`Error::Pin`]. The sensor is
    /// dropped then.
    pub fn hibernate(mut self) -> Result<Sensor<'a, E, I, D, Hibernating>, Error> {
        self.handle.hibernate_on()?;
        self.pins.disable()?;

        Ok(self.map_state(Hibernating))
    }

    /// Drops the config, for example to calibrate again.
    #[must_use]
    pub fn into_idle(self) -> Sensor<'a, E, I, D, Idle> {
        self.map_state(|_| Idle)
    }
}

impl<'a, E, I, D> Sensor<'a, E, I, D, Hibernating>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    /// Enables the sensor and ends the hibernation. The sensor can measure again.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Pin`], [`Error::Spi`] or [`Operation::HibernateOff`]. The sensor
    /// is dropped then.
    pub fn wake(mut self) -> Result<Sensor<'a, E, I, D, Prepared>, Error> {
        self.pins.enable()?;
        if let Err(e) = self.handle.hibernate_off() {
            // The sensor is dropped on error; leave it powered down.
            let _ = self.pins.disable();
            return Err(e);
        }

        Ok(self.map_state(|Hibernating(prepared)| prepared))
    }
}

/// Calls `step` until it returns `true`, and waits for the sensor interrupt after each
/// `false`.
///
/// The calibration functions of the library follow this pattern. The loop stops after
/// [`MAX_CALIBRATION_STEPS`] steps.
///
/// # Errors
///
/// Returns the error of `step` or of the interrupt wait, or [`Error::Rss`] with `operation`
/// if the step limit is reached.
pub(crate) fn run_steps<E, I, D>(
    pins: &mut SensorPins<E, I, D>,
    timeout_ms: u32,
    operation: Operation,
    mut step: impl FnMut() -> Result<bool, Error>,
) -> Result<(), Error>
where
    E: OutputPin,
    I: InputPin,
    D: DelayNs,
{
    for _ in 0..MAX_CALIBRATION_STEPS {
        if step()? {
            return Ok(());
        }

        pins.wait_for_interrupt(timeout_ms)?;
    }

    Err(Error::Rss(operation))
}

/// Checks that `buffer` holds at least `required` bytes.
///
/// # Errors
///
/// Returns [`Error::BufferMisaligned`] or [`Error::BufferTooSmall`].
pub(crate) fn check_size(buffer: &[u8], required: u32) -> Result<(), Error> {
    let available = checked_len(buffer)?;
    if available < required {
        return Err(Error::BufferTooSmall {
            required,
            available,
        });
    }

    Ok(())
}
