//! Safe wrappers around the RSS library calls.
//!
//! The bindings come from bindgen at build time (`OUT_DIR/bindings.rs`). This module and
//! [`crate::hal`] hold all `unsafe` code of the crate. Each wrapper owns its C handle and
//! destroys it on drop. The library is single-threaded: the wrappers are `!Send` because
//! they hold raw pointers.

use core::ffi::CStr;
use core::marker::PhantomData;
use core::ptr::NonNull;

use a121::metadata::SubsweepValues;
use a121::{IdleState, Iq, Metadata, Prf, Profile, ResultInfo, SensorConfig, SubsweepConfig};

use crate::buffer::checked_len;
use crate::config::{self, ConfigSink};
use crate::hal::{self, LogLevel};
use crate::{Calibration, Error, Operation};

mod complex;
pub(crate) mod distance;
pub(crate) mod presence;

/// The bindings that bindgen generates from the SDK headers.
#[allow(
    dead_code,
    missing_docs,
    non_camel_case_types,
    non_snake_case,
    non_upper_case_globals,
    clippy::pedantic,
    clippy::missing_docs_in_private_items,
    reason = "generated code: the names and docs follow the C headers"
)]
pub(crate) mod sys {
    include!(concat!(env!("OUT_DIR"), "/bindings.rs"));
}

const _: () = assert!(size_of::<Calibration>() == size_of::<sys::acc_cal_result_t>());
const _: () = assert!(align_of::<Calibration>() == align_of::<sys::acc_cal_result_t>());
const _: () = assert!(size_of::<Iq>() == size_of::<sys::acc_int16_complex_t>());
const _: () = assert!(align_of::<Iq>() == align_of::<sys::acc_int16_complex_t>());

/// Returns the RSS version string, for example `a121-v1.14.0`.
pub(crate) fn version() -> &'static CStr {
    // SAFETY: the call has no preconditions.
    let ptr = unsafe { sys::acc_version_get() };
    if ptr.is_null() {
        return c"";
    }

    // SAFETY: the library returns a NUL-terminated string in static memory.
    unsafe { CStr::from_ptr(ptr) }
}

/// Returns the RSS version as a number.
pub(crate) fn version_hex() -> u32 {
    // SAFETY: the call has no preconditions.
    unsafe { sys::acc_version_get_hex() }
}

/// Registers `table` as the HAL of the library. Returns `false` if the library rejects it.
pub(crate) fn register_hal(table: &'static sys::acc_hal_a121_t) -> bool {
    // SAFETY: `table` is valid for the rest of the program, so the library can keep it.
    unsafe { sys::acc_rss_hal_register(table) }
}

/// Sets the level of the library log output.
pub(crate) fn set_log_level(level: LogLevel) {
    // SAFETY: the call has no preconditions.
    unsafe { sys::acc_rss_set_log_level(level.raw()) }
}

/// Returns `true` if the sensor `sensor_id` answers over SPI. The sensor must be enabled.
pub(crate) fn sensor_connected(sensor_id: u32) -> bool {
    // SAFETY: the call has no pointer arguments; the HAL is registered.
    unsafe { sys::acc_sensor_connected(sensor_id) }
}

/// Returns the length of `points` base points in meters.
pub(crate) fn points_to_meter(points: i32) -> f32 {
    // SAFETY: the call has no preconditions.
    unsafe { sys::acc_processing_points_to_meter(points) }
}

/// Returns the sensor temperature at calibration, in degrees Celsius.
///
/// # Errors
///
/// Returns [`Operation::CalibrationInfo`] if the library rejects `calibration`.
pub(crate) fn calibration_temperature(calibration: &Calibration) -> Result<i16, Error> {
    let mut info = sys::acc_cal_info_t { temperature: 0 };

    // SAFETY: `Calibration` has the layout of `acc_cal_result_t` (asserted above), and
    // both pointers are valid for the call.
    let ok = unsafe { sys::acc_sensor_get_cal_info(cal_ptr(calibration), &raw mut info) };
    check(ok, Operation::CalibrationInfo)?;

    Ok(info.temperature)
}

/// Returns `true` if the library accepts `calibration` as a valid calibration result.
pub(crate) fn validate_calibration(calibration: &Calibration) -> bool {
    // SAFETY: `Calibration` has the layout of `acc_cal_result_t`, and the pointer is valid.
    unsafe { sys::acc_sensor_validate_calibration(cal_ptr(calibration)) }
}

/// Returns `calibration` as a pointer to `acc_cal_result_t`.
fn cal_ptr(calibration: &Calibration) -> *const sys::acc_cal_result_t {
    core::ptr::from_ref(calibration).cast()
}

/// Turns a `false` library result or an SPI failure into an error.
///
/// An SPI failure takes priority: it is the likely cause of a failed call.
fn check(ok: bool, operation: Operation) -> Result<(), Error> {
    if hal::take_spi_failure() {
        return Err(Error::Spi);
    }

    if ok {
        Ok(())
    } else {
        Err(Error::Rss(operation))
    }
}

/// Returns a pointer and length of `buffer` for the library.
///
/// # Errors
///
/// Returns [`Error::BufferMisaligned`] if `buffer` is not aligned.
fn raw_buffer(buffer: &mut [u8]) -> Result<(*mut core::ffi::c_void, u32), Error> {
    let len = checked_len(buffer)?;

    Ok((buffer.as_mut_ptr().cast(), len))
}

/// An owned `acc_config_t` handle.
pub(crate) struct Config(NonNull<sys::acc_config_t>);

impl Config {
    /// Creates an RSS config with the fields of `config`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Config`] if `config` is not valid, and [`Operation::ConfigCreate`]
    /// if the library is out of memory.
    pub(crate) fn new(config: &SensorConfig) -> Result<Self, Error> {
        // SAFETY: the call has no preconditions; the HAL is registered.
        let ptr = unsafe { sys::acc_config_create() };
        let mut handle = NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::ConfigCreate))?;

        config::apply(config, &mut handle)?;

        Ok(handle)
    }

    /// Returns the buffer size in bytes that this config needs.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::BufferSize`] if the library rejects the config.
    pub(crate) fn buffer_size(&self) -> Result<u32, Error> {
        let mut size = 0;

        // SAFETY: the handle is valid, and `size` is valid for writes.
        let ok = unsafe { sys::acc_rss_get_buffer_size(self.0.as_ptr(), &raw mut size) };
        check(ok, Operation::BufferSize)?;

        Ok(size)
    }

    /// Returns the handle as a pointer for read-only calls.
    fn as_ptr(&self) -> *const sys::acc_config_t {
        self.0.as_ptr()
    }

    /// Returns the handle as a pointer for setter calls.
    fn as_mut_ptr(&mut self) -> *mut sys::acc_config_t {
        self.0.as_ptr()
    }
}

impl Drop for Config {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_config_destroy(self.0.as_ptr()) }
    }
}

impl ConfigSink for Config {
    fn num_subsweeps(&mut self, count: u8) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_num_subsweeps_set(self.as_mut_ptr(), count) }
    }

    fn sweeps_per_frame(&mut self, sweeps: u16) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_sweeps_per_frame_set(self.as_mut_ptr(), sweeps) }
    }

    fn sweep_rate(&mut self, hz: f32) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_sweep_rate_set(self.as_mut_ptr(), hz) }
    }

    fn frame_rate(&mut self, hz: f32) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_frame_rate_set(self.as_mut_ptr(), hz) }
    }

    fn continuous_sweep_mode(&mut self, enabled: bool) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_continuous_sweep_mode_set(self.as_mut_ptr(), enabled) }
    }

    fn double_buffering(&mut self, enabled: bool) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_double_buffering_set(self.as_mut_ptr(), enabled) }
    }

    fn inter_frame_idle_state(&mut self, state: IdleState) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_inter_frame_idle_state_set(self.as_mut_ptr(), idle_state(state)) }
    }

    fn inter_sweep_idle_state(&mut self, state: IdleState) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_config_inter_sweep_idle_state_set(self.as_mut_ptr(), idle_state(state)) }
    }

    fn subsweep(&mut self, index: u8, subsweep: &SubsweepConfig) {
        let config = self.as_mut_ptr();

        // SAFETY (all calls below): the handle is valid, and `index` is below the subsweep
        // count that `config::apply` set before.
        unsafe {
            sys::acc_config_subsweep_start_point_set(config, subsweep.start_point, index);
            sys::acc_config_subsweep_num_points_set(config, subsweep.num_points, index);
            sys::acc_config_subsweep_step_length_set(config, subsweep.step_length, index);
            sys::acc_config_subsweep_profile_set(config, profile(subsweep.profile), index);
            sys::acc_config_subsweep_hwaas_set(config, subsweep.hwaas, index);
            sys::acc_config_subsweep_receiver_gain_set(config, subsweep.receiver_gain, index);
            sys::acc_config_subsweep_enable_tx_set(config, subsweep.enable_tx, index);
            sys::acc_config_subsweep_enable_loopback_set(config, subsweep.enable_loopback, index);
            sys::acc_config_subsweep_phase_enhancement_set(
                config,
                subsweep.phase_enhancement,
                index,
            );
            sys::acc_config_subsweep_iq_imbalance_compensation_set(
                config,
                subsweep.iq_imbalance_compensation,
                index,
            );
            sys::acc_config_subsweep_prf_set(config, prf(subsweep.prf), index);
        }
    }
}

/// Returns the RSS value of `profile`.
fn profile(profile: Profile) -> sys::acc_config_profile_t {
    match profile {
        Profile::Profile1 => sys::ACC_CONFIG_PROFILE_1,
        Profile::Profile2 => sys::ACC_CONFIG_PROFILE_2,
        Profile::Profile3 => sys::ACC_CONFIG_PROFILE_3,
        Profile::Profile4 => sys::ACC_CONFIG_PROFILE_4,
        Profile::Profile5 => sys::ACC_CONFIG_PROFILE_5,
    }
}

/// Returns the RSS value of `prf`.
fn prf(prf: Prf) -> sys::acc_config_prf_t {
    match prf {
        Prf::Prf19_5MHz => sys::ACC_CONFIG_PRF_19_5_MHZ,
        Prf::Prf15_6MHz => sys::ACC_CONFIG_PRF_15_6_MHZ,
        Prf::Prf13_0MHz => sys::ACC_CONFIG_PRF_13_0_MHZ,
        Prf::Prf8_7MHz => sys::ACC_CONFIG_PRF_8_7_MHZ,
        Prf::Prf6_5MHz => sys::ACC_CONFIG_PRF_6_5_MHZ,
        Prf::Prf5_2MHz => sys::ACC_CONFIG_PRF_5_2_MHZ,
    }
}

/// Returns the RSS value of `state`.
fn idle_state(state: IdleState) -> sys::acc_config_idle_state_t {
    match state {
        IdleState::DeepSleep => sys::ACC_CONFIG_IDLE_STATE_DEEP_SLEEP,
        IdleState::Sleep => sys::ACC_CONFIG_IDLE_STATE_SLEEP,
        IdleState::Ready => sys::ACC_CONFIG_IDLE_STATE_READY,
    }
}

impl LogLevel {
    /// Returns the RSS value of this level.
    fn raw(self) -> sys::acc_log_level_t {
        match self {
            Self::Error => sys::ACC_LOG_LEVEL_ERROR,
            Self::Warning => sys::ACC_LOG_LEVEL_WARNING,
            Self::Info => sys::ACC_LOG_LEVEL_INFO,
            Self::Verbose => sys::ACC_LOG_LEVEL_VERBOSE,
            Self::Debug => sys::ACC_LOG_LEVEL_DEBUG,
        }
    }

    /// Returns the level of an RSS value. An unknown value becomes [`LogLevel::Debug`].
    pub(crate) fn from_raw(raw: sys::acc_log_level_t) -> Self {
        match raw {
            sys::ACC_LOG_LEVEL_ERROR => Self::Error,
            sys::ACC_LOG_LEVEL_WARNING => Self::Warning,
            sys::ACC_LOG_LEVEL_INFO => Self::Info,
            sys::ACC_LOG_LEVEL_VERBOSE => Self::Verbose,
            _ => Self::Debug,
        }
    }
}

/// An owned `acc_sensor_t` handle.
pub(crate) struct SensorHandle(NonNull<sys::acc_sensor_t>);

impl SensorHandle {
    /// Creates the sensor instance for `sensor_id`. The sensor must be enabled.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::SensorCreate`] if the library fails.
    pub(crate) fn create(sensor_id: u32) -> Result<Self, Error> {
        // SAFETY: the call has no pointer arguments; the HAL is registered.
        let ptr = unsafe { sys::acc_sensor_create(sensor_id) };
        let handle = NonNull::new(ptr).map(Self);
        check(handle.is_some(), Operation::SensorCreate)?;

        handle.ok_or(Error::Rss(Operation::SensorCreate))
    }

    /// Runs one calibration step. Returns `true` if the calibration is complete.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::Calibrate`].
    pub(crate) fn calibrate_step(
        &mut self,
        calibration: &mut Calibration,
        buffer: &mut [u8],
    ) -> Result<bool, Error> {
        let (buffer, len) = raw_buffer(buffer)?;
        let mut complete = false;
        let calibration = core::ptr::from_mut(calibration).cast();

        // SAFETY: the handle is valid; `Calibration` has the layout of `acc_cal_result_t`;
        // the buffer is aligned and valid for `len` bytes during the call.
        let ok = unsafe {
            sys::acc_sensor_calibrate(self.0.as_ptr(), &raw mut complete, calibration, buffer, len)
        };
        check(ok, Operation::Calibrate)?;

        Ok(complete)
    }

    /// Prepares the sensor for measurements with `config` and `calibration`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::Prepare`].
    pub(crate) fn prepare(
        &mut self,
        config: &Config,
        calibration: &Calibration,
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        let (buffer, len) = raw_buffer(buffer)?;

        // SAFETY: the handles are valid; `Calibration` has the layout of
        // `acc_cal_result_t`; the buffer is aligned and valid for `len` bytes.
        let ok = unsafe {
            sys::acc_sensor_prepare(
                self.0.as_ptr(),
                config.as_ptr(),
                cal_ptr(calibration),
                buffer,
                len,
            )
        };

        check(ok, Operation::Prepare)
    }

    /// Starts a measurement.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] or [`Operation::Measure`].
    pub(crate) fn measure(&mut self) -> Result<(), Error> {
        // SAFETY: the handle is valid.
        let ok = unsafe { sys::acc_sensor_measure(self.0.as_ptr()) };

        check(ok, Operation::Measure)
    }

    /// Reads the measured data into `buffer`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::Read`].
    pub(crate) fn read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let (buffer, len) = raw_buffer(buffer)?;

        // SAFETY: the handle is valid; the buffer is aligned and valid for `len` bytes.
        let ok = unsafe { sys::acc_sensor_read(self.0.as_ptr(), buffer, len) };

        check(ok, Operation::Read)
    }

    /// Writes the sensor status to the library log.
    pub(crate) fn log_status(&self) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_sensor_status(self.0.as_ptr()) }
    }

    /// Puts the sensor into hibernation. Disable the sensor after this call.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] or [`Operation::HibernateOn`].
    pub(crate) fn hibernate_on(&mut self) -> Result<(), Error> {
        // SAFETY: the handle is valid.
        let ok = unsafe { sys::acc_sensor_hibernate_on(self.0.as_ptr()) };

        check(ok, Operation::HibernateOn)
    }

    /// Wakes the sensor from hibernation. Enable the sensor before this call.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] or [`Operation::HibernateOff`].
    pub(crate) fn hibernate_off(&mut self) -> Result<(), Error> {
        // SAFETY: the handle is valid.
        let ok = unsafe { sys::acc_sensor_hibernate_off(self.0.as_ptr()) };

        check(ok, Operation::HibernateOff)
    }
}

impl Drop for SensorHandle {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_sensor_destroy(self.0.as_ptr()) }
    }
}

/// An owned `acc_processing_t` handle.
pub(crate) struct Processing(NonNull<sys::acc_processing_t>);

impl Processing {
    /// Creates the processing for `config` and returns it with the frame metadata.
    ///
    /// `num_subsweeps` is the subsweep count of `config`, and `calibration_temperature`
    /// goes into [`Metadata::calibration_temperature`].
    ///
    /// # Errors
    ///
    /// Returns [`Operation::ProcessingCreate`] if the library fails.
    pub(crate) fn create(
        config: &Config,
        num_subsweeps: usize,
        calibration_temperature: i16,
    ) -> Result<(Self, Metadata), Error> {
        let mut raw = sys::acc_processing_metadata_t {
            frame_data_length: 0,
            sweep_data_length: 0,
            subsweep_data_offset: [0; 4],
            subsweep_data_length: [0; 4],
            max_sweep_rate: 0.0,
            high_speed_mode: false,
        };

        // SAFETY: the config handle is valid, and `raw` is valid for writes.
        let ptr = unsafe { sys::acc_processing_create(config.as_ptr(), &raw mut raw) };
        let processing = NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::ProcessingCreate))?;

        Ok((
            processing,
            metadata(&raw, num_subsweeps, calibration_temperature),
        ))
    }

    /// Processes the data that [`SensorHandle::read`] wrote into `buffer`.
    ///
    /// Returns the result info and the `frame_len` IQ points of the frame. The frame lies
    /// inside `buffer`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], or [`Error::InvalidFrame`] if the frame is not
    /// inside `buffer`.
    pub(crate) fn execute<'b>(
        &mut self,
        buffer: &'b mut [u8],
        frame_len: usize,
    ) -> Result<(ResultInfo, &'b [Iq]), Error> {
        let (ptr, _) = raw_buffer(buffer)?;
        let mut result = sys::acc_processing_result_t {
            data_saturated: false,
            frame_delayed: false,
            calibration_needed: false,
            temperature: 0,
            frame: core::ptr::null_mut(),
        };

        // SAFETY: the handle is valid; `buffer` holds the data of the last read; `result`
        // is valid for writes.
        unsafe { sys::acc_processing_execute(self.0.as_ptr(), ptr, &raw mut result) };

        let info = ResultInfo {
            tick: 0,
            data_saturated: result.data_saturated,
            frame_delayed: result.frame_delayed,
            calibration_needed: result.calibration_needed,
            temperature: result.temperature,
        };
        let frame =
            frame_in(buffer, result.frame.cast_const(), frame_len).ok_or(Error::InvalidFrame)?;

        Ok((info, frame))
    }
}

impl Drop for Processing {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_processing_destroy(self.0.as_ptr()) }
    }
}

/// Converts the RSS processing metadata into [`Metadata`].
fn metadata(
    raw: &sys::acc_processing_metadata_t,
    num_subsweeps: usize,
    calibration_temperature: i16,
) -> Metadata {
    Metadata {
        frame_data_length: u32::from(raw.frame_data_length),
        sweep_data_length: u32::from(raw.sweep_data_length),
        subsweep_data_offset: per_subsweep(&raw.subsweep_data_offset, num_subsweeps),
        subsweep_data_length: per_subsweep(&raw.subsweep_data_length, num_subsweeps),
        calibration_temperature,
        base_step_length_m: points_to_meter(1),
        max_sweep_rate: raw.max_sweep_rate,
        high_speed_mode: Some(raw.high_speed_mode),
        tick_period_us: 0,
    }
}

/// Returns the first `num_subsweeps` entries of a per-subsweep array.
fn per_subsweep(values: &[u16], num_subsweeps: usize) -> SubsweepValues {
    values
        .iter()
        .take(num_subsweeps)
        .map(|&value| u32::from(value))
        .collect()
}

/// A plain value type for which every bit pattern is a valid value.
///
/// [`slice_in`] reads library output as slices of these types.
pub(crate) trait Plain: Copy {}

impl Plain for Iq {}

impl Plain for f32 {}

/// Returns the `len` IQ points at `frame` as a slice of `buffer`.
///
/// Returns `None` if the points are not completely inside `buffer` or not aligned.
fn frame_in(buffer: &[u8], frame: *const sys::acc_int16_complex_t, len: usize) -> Option<&[Iq]> {
    slice_in(buffer, frame.cast(), len)
}

/// Returns the `len` values at `ptr` as a slice of `buffer`.
///
/// Returns `None` if the values are not completely inside `buffer` or not aligned.
pub(crate) fn slice_in<T: Plain>(buffer: &[u8], ptr: *const T, len: usize) -> Option<&[T]> {
    let offset = ptr.addr().checked_sub(buffer.as_ptr().addr())?;
    let end = offset.checked_add(len.checked_mul(size_of::<T>())?)?;
    let bytes = buffer.get(offset..end)?;
    let values = bytes.as_ptr().cast::<T>();
    if !values.is_aligned() {
        return None;
    }

    // SAFETY: `bytes` is inside `buffer` and holds `len * size_of::<T>()` bytes; `values`
    // is aligned; `T` is `Plain`, so every bit pattern is a valid `T`. For `Iq`, the layout
    // equals `acc_int16_complex_t` (asserted above).
    Some(unsafe { core::slice::from_raw_parts(values, len) })
}

/// State of an assembly test after one step.
pub(crate) enum TestState {
    /// Call the step function again.
    Ongoing,
    /// Disable and enable the sensor, then call the step function again.
    ToggleEnablePin,
    /// Wait for the sensor interrupt, then call the step function again.
    WaitForInterrupt,
    /// The test is complete.
    Complete,
}

/// An owned `acc_rss_assembly_test_t` handle that uses a borrowed buffer.
pub(crate) struct AssemblyTest<'b> {
    /// The handle.
    handle: NonNull<sys::acc_rss_assembly_test_t>,
    /// The library uses the buffer until the handle is destroyed.
    _buffer: PhantomData<&'b mut [u8]>,
}

impl<'b> AssemblyTest<'b> {
    /// Creates an assembly test for `sensor_id` with all tests enabled.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::BufferTooSmall`] if `buffer` is smaller
    /// than the library minimum, or [`Operation::AssemblyTestCreate`].
    pub(crate) fn create(sensor_id: u32, buffer: &'b mut [u8]) -> Result<Self, Error> {
        let (ptr, len) = raw_buffer(buffer)?;
        let required = sys::ACC_RSS_ASSEMBLY_TEST_MIN_BUFFER_SIZE;
        if len < required {
            return Err(Error::BufferTooSmall {
                required,
                available: len,
            });
        }

        // SAFETY: the buffer is aligned, valid for `len` bytes, and borrowed for `'b`,
        // which outlives the handle.
        let raw = unsafe { sys::acc_rss_assembly_test_create(sensor_id, ptr, len) };
        let handle = NonNull::new(raw).ok_or(Error::Rss(Operation::AssemblyTestCreate))?;

        // SAFETY: the handle is valid.
        unsafe { sys::acc_rss_assembly_test_enable_all_tests(handle.as_ptr()) };

        Ok(Self {
            handle,
            _buffer: PhantomData,
        })
    }

    /// Runs one test step. `timed_out` reports that the last interrupt wait timed out.
    pub(crate) fn step(&mut self, timed_out: bool) -> TestState {
        let status = if timed_out {
            sys::ACC_RSS_TEST_INTEGRATION_STATUS_TIMEOUT
        } else {
            sys::ACC_RSS_TEST_INTEGRATION_STATUS_OK
        };

        // SAFETY: the handle is valid.
        let state = unsafe { sys::acc_rss_assembly_test_execute(self.handle.as_ptr(), status) };

        match state {
            sys::ACC_RSS_TEST_STATE_TOGGLE_ENABLE_PIN => TestState::ToggleEnablePin,
            sys::ACC_RSS_TEST_STATE_WAIT_FOR_INTERRUPT => TestState::WaitForInterrupt,
            sys::ACC_RSS_TEST_STATE_COMPLETE => TestState::Complete,
            _ => TestState::Ongoing,
        }
    }

    /// Calls `visit` with the name and the pass flag of each test result.
    pub(crate) fn for_each_result(&self, mut visit: impl FnMut(&str, bool)) {
        let mut count = 0;

        // SAFETY: the handle is valid, and `count` is valid for writes.
        let results =
            unsafe { sys::acc_rss_assembly_test_get_results(self.handle.as_ptr(), &raw mut count) };
        if results.is_null() {
            return;
        }

        // SAFETY: the library returns `count` results that stay valid until the handle is
        // destroyed, and `&self` keeps the handle alive.
        let results = unsafe { core::slice::from_raw_parts(results, usize::from(count)) };

        for result in results {
            let name = if result.test_name.is_null() {
                c""
            } else {
                // SAFETY: the library gives NUL-terminated names with the life of the results.
                unsafe { CStr::from_ptr(result.test_name) }
            };
            visit(name.to_str().unwrap_or("?"), result.test_result);
        }
    }
}

impl Drop for AssemblyTest<'_> {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_rss_assembly_test_destroy(self.handle.as_ptr()) }
    }
}
