//! Safe wrappers around the distance detector library calls.

use core::ptr::NonNull;

use super::{SensorHandle, cal_ptr, check, profile, raw_buffer, sys};
use crate::distance::{
    Config, DetectorCalibration, DetectorResult, DynamicCalibration, PeakSorting, ReflectorShape,
    Setting, ThresholdMethod, reflectors,
};
use crate::{Calibration, Error, Operation};

const _: () =
    assert!(size_of::<DynamicCalibration>() == size_of::<sys::acc_detector_cal_result_dynamic_t>());
const _: () = assert!(
    align_of::<DynamicCalibration>() == align_of::<sys::acc_detector_cal_result_dynamic_t>()
);

/// An owned `acc_detector_distance_config_t` handle.
pub(crate) struct DistanceConfig(NonNull<sys::acc_detector_distance_config_t>);

impl DistanceConfig {
    /// Creates a detector config with the fields of `config` that are set.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidParameter`] if `config` is not valid, and
    /// [`Operation::DistanceConfigCreate`] if the library is out of memory.
    pub(crate) fn new(config: &Config) -> Result<Self, Error> {
        // SAFETY: the call has no preconditions; the HAL is registered.
        let ptr = unsafe { sys::acc_detector_distance_config_create() };
        let mut handle = NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::DistanceConfigCreate))?;

        config.apply(|setting| handle.set(setting))?;

        Ok(handle)
    }

    /// Calls the library setter of `setting`.
    fn set(&mut self, setting: Setting) {
        let config = self.0.as_ptr();

        // SAFETY (all calls below): the handle is valid, and the setters take plain values.
        unsafe {
            match setting {
                Setting::Start(m) => sys::acc_detector_distance_config_start_set(config, m),
                Setting::End(m) => sys::acc_detector_distance_config_end_set(config, m),
                Setting::MaxStepLength(points) => {
                    sys::acc_detector_distance_config_max_step_length_set(config, points);
                }
                Setting::CloseRangeLeakageCancellation(enabled) => {
                    sys::acc_detector_distance_config_close_range_leakage_cancellation_set(
                        config, enabled,
                    );
                }
                Setting::SignalQuality(db) => {
                    sys::acc_detector_distance_config_signal_quality_set(config, db);
                }
                Setting::MaxProfile(value) => {
                    sys::acc_detector_distance_config_max_profile_set(config, profile(value));
                }
                Setting::ThresholdMethod(method) => {
                    sys::acc_detector_distance_config_threshold_method_set(
                        config,
                        threshold_method(method),
                    );
                }
                Setting::PeakSorting(sorting) => {
                    sys::acc_detector_distance_config_peak_sorting_set(
                        config,
                        peak_sorting(sorting),
                    );
                }
                Setting::NumFramesRecordedThreshold(frames) => {
                    sys::acc_detector_distance_config_num_frames_recorded_threshold_set(
                        config, frames,
                    );
                }
                Setting::FixedAmplitudeThreshold(value) => {
                    sys::acc_detector_distance_config_fixed_amplitude_threshold_value_set(
                        config, value,
                    );
                }
                Setting::FixedStrengthThreshold(db) => {
                    sys::acc_detector_distance_config_fixed_strength_threshold_value_set(
                        config, db,
                    );
                }
                Setting::ThresholdSensitivity(value) => {
                    sys::acc_detector_distance_config_threshold_sensitivity_set(config, value);
                }
                Setting::ReflectorShape(shape) => {
                    sys::acc_detector_distance_config_reflector_shape_set(
                        config,
                        reflector_shape(shape),
                    );
                }
            }
        }
    }
}

impl Drop for DistanceConfig {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_detector_distance_config_destroy(self.0.as_ptr()) }
    }
}

/// Returns the library value of `method`.
fn threshold_method(method: ThresholdMethod) -> sys::acc_detector_distance_threshold_method_t {
    match method {
        ThresholdMethod::FixedAmplitude => {
            sys::ACC_DETECTOR_DISTANCE_THRESHOLD_METHOD_FIXED_AMPLITUDE
        }
        ThresholdMethod::FixedStrength => {
            sys::ACC_DETECTOR_DISTANCE_THRESHOLD_METHOD_FIXED_STRENGTH
        }
        ThresholdMethod::Recorded => sys::ACC_DETECTOR_DISTANCE_THRESHOLD_METHOD_RECORDED,
        ThresholdMethod::Cfar => sys::ACC_DETECTOR_DISTANCE_THRESHOLD_METHOD_CFAR,
    }
}

/// Returns the library value of `sorting`.
fn peak_sorting(sorting: PeakSorting) -> sys::acc_detector_distance_peak_sorting_t {
    match sorting {
        PeakSorting::Closest => sys::ACC_DETECTOR_DISTANCE_PEAK_SORTING_CLOSEST,
        PeakSorting::Strongest => sys::ACC_DETECTOR_DISTANCE_PEAK_SORTING_STRONGEST,
    }
}

/// Returns the library value of `shape`.
fn reflector_shape(shape: ReflectorShape) -> sys::acc_detector_distance_reflector_shape_t {
    match shape {
        ReflectorShape::Generic => sys::ACC_DETECTOR_DISTANCE_REFLECTOR_SHAPE_GENERIC,
        ReflectorShape::Planar => sys::ACC_DETECTOR_DISTANCE_REFLECTOR_SHAPE_PLANAR,
    }
}

/// An owned `acc_detector_distance_handle_t` handle.
pub(crate) struct DistanceHandle(NonNull<sys::acc_detector_distance_handle_t>);

impl DistanceHandle {
    /// Creates a detector for `config`.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::DistanceCreate`] if the library rejects the config or is out of
    /// memory.
    pub(crate) fn create(config: &DistanceConfig) -> Result<Self, Error> {
        // SAFETY: the config handle is valid.
        let ptr = unsafe { sys::acc_detector_distance_create(config.0.as_ptr()) };

        NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::DistanceCreate))
    }

    /// Returns the radar buffer size and the static calibration size, in bytes.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::DistanceSizes`] if the library fails.
    pub(crate) fn sizes(&self) -> Result<(u32, u32), Error> {
        let mut buffer_size = 0;
        let mut static_size = 0;

        // SAFETY: the handle is valid, and both sizes are valid for writes.
        let ok = unsafe {
            sys::acc_detector_distance_get_sizes(
                self.0.as_ptr(),
                &raw mut buffer_size,
                &raw mut static_size,
            )
        };
        check(ok, Operation::DistanceSizes)?;

        Ok((buffer_size, static_size))
    }

    /// Returns the number of frames that the detector measures for one result.
    pub(crate) fn frames_per_result(&self) -> u8 {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_detector_distance_get_num_frames_per_result(self.0.as_ptr()) }
    }

    /// Writes `config` and the sensor configs of the detector to the library log.
    pub(crate) fn log_config(&self, config: &DistanceConfig) {
        // SAFETY: both handles are valid.
        unsafe { sys::acc_detector_distance_config_log(self.0.as_ptr(), config.0.as_ptr()) }
    }

    /// Runs one step of the full detector calibration. Returns `true` when it is complete.
    ///
    /// `calibration` must have the static size of [`DistanceHandle::sizes`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or
    /// [`Operation::DistanceCalibrate`].
    pub(crate) fn calibrate_step(
        &mut self,
        sensor: &mut SensorHandle,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
        calibration: &mut DetectorCalibration,
    ) -> Result<bool, Error> {
        let (buffer, len) = raw_buffer(buffer)?;
        let mut complete = false;
        let dynamic = core::ptr::from_mut(&mut calibration.dynamic).cast();
        let (words, static_len) = calibration.static_words_mut();
        let static_len =
            u32::try_from(static_len).map_err(|_| Error::Rss(Operation::DistanceCalibrate))?;

        // SAFETY: the handles are valid; `Calibration` and `DynamicCalibration` have the
        // layouts of their C types (asserted); the buffer is aligned and valid for `len`
        // bytes; the static part is valid for `static_len` bytes.
        let ok = unsafe {
            sys::acc_detector_distance_calibrate(
                sensor.0.as_ptr(),
                self.0.as_ptr(),
                cal_ptr(sensor_calibration),
                buffer,
                len,
                words.as_mut_ptr().cast(),
                static_len,
                dynamic,
                &raw mut complete,
            )
        };
        check(ok, Operation::DistanceCalibrate)?;

        Ok(complete)
    }

    /// Runs one step of the calibration update. Returns `true` when it is complete.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or
    /// [`Operation::DistanceUpdateCalibration`].
    pub(crate) fn update_step(
        &mut self,
        sensor: &mut SensorHandle,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
        dynamic: &mut DynamicCalibration,
    ) -> Result<bool, Error> {
        let (buffer, len) = raw_buffer(buffer)?;
        let mut complete = false;

        // SAFETY: the handles are valid; the calibration types have the layouts of their C
        // types (asserted); the buffer is aligned and valid for `len` bytes.
        let ok = unsafe {
            sys::acc_detector_distance_update_calibration(
                sensor.0.as_ptr(),
                self.0.as_ptr(),
                cal_ptr(sensor_calibration),
                buffer,
                len,
                core::ptr::from_mut(dynamic).cast(),
                &raw mut complete,
            )
        };
        check(ok, Operation::DistanceUpdateCalibration)?;

        Ok(complete)
    }

    /// Prepares the sensor for the next frame of the detector.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::DistancePrepare`].
    pub(crate) fn prepare(
        &self,
        config: &DistanceConfig,
        sensor: &mut SensorHandle,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        let (buffer, len) = raw_buffer(buffer)?;

        // SAFETY: the handles are valid; `Calibration` has the layout of
        // `acc_cal_result_t`; the buffer is aligned and valid for `len` bytes.
        let ok = unsafe {
            sys::acc_detector_distance_prepare(
                self.0.as_ptr(),
                config.0.as_ptr(),
                sensor.0.as_ptr(),
                cal_ptr(sensor_calibration),
                buffer,
                len,
            )
        };

        check(ok, Operation::DistancePrepare)
    }

    /// Processes the frame that the sensor read into `buffer`.
    ///
    /// Returns `None` if the detector needs more frames for a result. The static part of
    /// `calibration` must have the size of [`DistanceHandle::sizes`]: the library does not
    /// get the size.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::DistanceProcess`].
    pub(crate) fn process(
        &mut self,
        buffer: &mut [u8],
        calibration: &mut DetectorCalibration,
    ) -> Result<Option<DetectorResult>, Error> {
        let (buffer, _) = raw_buffer(buffer)?;
        let mut available = false;
        let mut raw = empty_result();
        let dynamic = core::ptr::from_mut(&mut calibration.dynamic).cast();
        let (words, _) = calibration.static_words_mut();

        // SAFETY: the handle is valid; `buffer` holds the data of the last read; the
        // caller checked the static size; the outputs are valid for writes.
        let ok = unsafe {
            sys::acc_detector_distance_process(
                self.0.as_ptr(),
                buffer,
                words.as_mut_ptr().cast(),
                dynamic,
                &raw mut available,
                &raw mut raw,
            )
        };
        check(ok, Operation::DistanceProcess)?;

        Ok(available.then(|| DetectorResult {
            reflectors: reflectors(&raw.distances, &raw.strengths, raw.num_distances),
            near_start_edge: raw.near_start_edge_status,
            calibration_needed: raw.calibration_needed,
            temperature: raw.temperature,
        }))
    }
}

impl Drop for DistanceHandle {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_detector_distance_destroy(self.0.as_ptr()) }
    }
}

/// Returns a zeroed library result for the library to fill.
fn empty_result() -> sys::acc_detector_distance_result_t {
    sys::acc_detector_distance_result_t {
        distances: [0.0; crate::distance::MAX_DISTANCES],
        strengths: [0.0; crate::distance::MAX_DISTANCES],
        num_distances: 0,
        near_start_edge_status: false,
        calibration_needed: false,
        temperature: 0,
        processing_result: core::ptr::null_mut(),
        processing_metadata: core::ptr::null_mut(),
        sensor_config: core::ptr::null(),
    }
}
