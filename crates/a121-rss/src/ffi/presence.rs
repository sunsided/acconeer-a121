//! Safe wrappers around the presence detector library calls.

use core::ptr::NonNull;

use a121::{Profile, ResultInfo};

use super::{SensorHandle, cal_ptr, check, idle_state, profile, raw_buffer, slice_in, sys};
use crate::presence::{Config, DetectorMetadata, DetectorResult, Setting};
use crate::{Calibration, Error, Operation};

/// An owned `acc_detector_presence_config_t` handle.
pub(crate) struct PresenceConfig(NonNull<sys::acc_detector_presence_config_t>);

impl PresenceConfig {
    /// Creates a detector config with the fields of `config` that are set.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidParameter`] if `config` is not valid, and
    /// [`Operation::PresenceConfigCreate`] if the library is out of memory.
    pub(crate) fn new(config: &Config) -> Result<Self, Error> {
        // SAFETY: the call has no preconditions; the HAL is registered.
        let ptr = unsafe { sys::acc_detector_presence_config_create() };
        let mut handle = NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::PresenceConfigCreate))?;

        config.apply(|setting| handle.set(setting))?;

        Ok(handle)
    }

    /// Writes the config to the library log.
    pub(crate) fn log(&mut self) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_detector_presence_config_log(self.0.as_ptr()) }
    }

    /// Calls the library setter of `setting`.
    fn set(&mut self, setting: Setting) {
        match setting {
            Setting::Start(m) => self.call(sys::acc_detector_presence_config_start_set, m),
            Setting::End(m) => self.call(sys::acc_detector_presence_config_end_set, m),
            Setting::StepLength(points) => {
                self.call(sys::acc_detector_presence_config_step_length_set, points);
            }
            Setting::AutoStepLength(on) => {
                self.call(sys::acc_detector_presence_config_auto_step_length_set, on);
            }
            Setting::Profile(value) => {
                self.call(
                    sys::acc_detector_presence_config_profile_set,
                    profile(value),
                );
            }
            Setting::AutoProfile(on) => {
                self.call(sys::acc_detector_presence_config_auto_profile_set, on);
            }
            Setting::InterFrameIdleState(state) => self.call(
                sys::acc_detector_presence_config_inter_frame_idle_state_set,
                idle_state(state),
            ),
            Setting::Hwaas(hwaas) => self.call(sys::acc_detector_presence_config_hwaas_set, hwaas),
            Setting::SweepsPerFrame(sweeps) => {
                self.call(
                    sys::acc_detector_presence_config_sweeps_per_frame_set,
                    sweeps,
                );
            }
            Setting::FrameRate(hz) => {
                self.call(sys::acc_detector_presence_config_frame_rate_set, hz);
            }
            Setting::FrameRateAppDriven(on) => {
                self.call(
                    sys::acc_detector_presence_config_frame_rate_app_driven_set,
                    on,
                );
            }
            Setting::SensorId(id) => self.call(sys::acc_detector_presence_config_sensor_set, id),
            Setting::ResetFiltersOnPrepare(on) => {
                self.call(
                    sys::acc_detector_presence_config_reset_filters_on_prepare_set,
                    on,
                );
            }
            _ => self.set_detection(setting),
        }
    }

    /// Calls the library setter of a detection `setting`.
    ///
    /// [`PresenceConfig::set`] handles the range and sensor settings, and
    /// [`PresenceConfig::set_filter`] the filter settings.
    fn set_detection(&mut self, setting: Setting) {
        match setting {
            Setting::InterFramePresenceTimeout(s) => {
                self.call(
                    sys::acc_detector_presence_config_inter_frame_presence_timeout_set,
                    s,
                );
            }
            Setting::IntraDetection(on) => {
                self.call(sys::acc_detector_presence_config_intra_detection_set, on);
            }
            Setting::IntraDetectionThreshold(value) => {
                self.call(
                    sys::acc_detector_presence_config_intra_detection_threshold_set,
                    value,
                );
            }
            Setting::InterDetection(on) => {
                self.call(sys::acc_detector_presence_config_inter_detection_set, on);
            }
            Setting::InterDetectionThreshold(value) => {
                self.call(
                    sys::acc_detector_presence_config_inter_detection_threshold_set,
                    value,
                );
            }
            Setting::AutomaticSubsweeps(on) => {
                self.call(
                    sys::acc_detector_presence_config_automatic_subsweeps_set,
                    on,
                );
            }
            Setting::SignalQuality(db) => {
                self.call(sys::acc_detector_presence_config_signal_quality_set, db);
            }
            _ => self.set_filter(setting),
        }
    }

    /// Calls the library setter of a filter `setting`: a time constant or a cutoff.
    fn set_filter(&mut self, setting: Setting) {
        match setting {
            Setting::InterFrameDeviationTimeConst(s) => {
                self.call(
                    sys::acc_detector_presence_config_inter_frame_deviation_time_const_set,
                    s,
                );
            }
            Setting::InterFrameFastCutoff(hz) => {
                self.call(
                    sys::acc_detector_presence_config_inter_frame_fast_cutoff_set,
                    hz,
                );
            }
            Setting::InterFrameSlowCutoff(hz) => {
                self.call(
                    sys::acc_detector_presence_config_inter_frame_slow_cutoff_set,
                    hz,
                );
            }
            Setting::IntraFrameTimeConst(s) => {
                self.call(
                    sys::acc_detector_presence_config_intra_frame_time_const_set,
                    s,
                );
            }
            Setting::IntraOutputTimeConst(s) => {
                self.call(
                    sys::acc_detector_presence_config_intra_output_time_const_set,
                    s,
                );
            }
            Setting::InterOutputTimeConst(s) => {
                self.call(
                    sys::acc_detector_presence_config_inter_output_time_const_set,
                    s,
                );
            }
            // `set` and `set_detection` handle these; they never pass them here.
            _ => {}
        }
    }

    /// Calls the config setter `setter` with `value`.
    fn call<T>(
        &mut self,
        setter: unsafe extern "C" fn(*mut sys::acc_detector_presence_config_t, T),
        value: T,
    ) {
        // SAFETY: `setter` is a config setter of the library; the handle is valid.
        unsafe { setter(self.0.as_ptr(), value) }
    }
}

impl Drop for PresenceConfig {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_detector_presence_config_destroy(self.0.as_ptr()) }
    }
}

/// An owned `acc_detector_presence_handle_t` handle.
pub(crate) struct PresenceHandle(NonNull<sys::acc_detector_presence_handle_t>);

impl PresenceHandle {
    /// Creates a detector for `config` and returns it with its metadata.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::PresenceCreate`] if the library rejects the config or is out of
    /// memory.
    pub(crate) fn create(config: &mut PresenceConfig) -> Result<(Self, DetectorMetadata), Error> {
        let mut raw = sys::acc_detector_presence_metadata_t {
            start_m: 0.0,
            end_m: 0.0,
            step_length_m: 0.0,
            num_points: 0,
            profile: 0,
            sensor_config: core::ptr::null(),
            processing_metadata: core::ptr::null_mut(),
        };

        // SAFETY: the config handle is valid, and `raw` is valid for writes.
        let ptr = unsafe { sys::acc_detector_presence_create(config.0.as_ptr(), &raw mut raw) };
        let handle = NonNull::new(ptr)
            .map(Self)
            .ok_or(Error::Rss(Operation::PresenceCreate))?;

        let metadata = DetectorMetadata {
            start_m: raw.start_m,
            end_m: raw.end_m,
            step_length_m: raw.step_length_m,
            num_points: raw.num_points,
            profile: profile_from_raw(raw.profile),
        };

        Ok((handle, metadata))
    }

    /// Returns the radar buffer size in bytes.
    ///
    /// # Errors
    ///
    /// Returns [`Operation::PresenceBufferSize`] if the library fails.
    pub(crate) fn buffer_size(&self) -> Result<u32, Error> {
        let mut size = 0;

        // SAFETY: the handle is valid, and `size` is valid for writes.
        let ok =
            unsafe { sys::acc_detector_presence_get_buffer_size(self.0.as_ptr(), &raw mut size) };
        check(ok, Operation::PresenceBufferSize)?;

        Ok(size)
    }

    /// Prepares the sensor for the measurements of the detector.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`] or [`Operation::PresencePrepare`].
    pub(crate) fn prepare(
        &self,
        config: &mut PresenceConfig,
        sensor: &mut SensorHandle,
        sensor_calibration: &Calibration,
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        let (buffer, len) = raw_buffer(buffer)?;

        // SAFETY: the handles are valid; `Calibration` has the layout of
        // `acc_cal_result_t`; the buffer is aligned and valid for `len` bytes.
        let ok = unsafe {
            sys::acc_detector_presence_prepare(
                self.0.as_ptr(),
                config.0.as_ptr(),
                sensor.0.as_ptr(),
                cal_ptr(sensor_calibration),
                buffer,
                len,
            )
        };

        check(ok, Operation::PresencePrepare)
    }

    /// Resets the detector filters.
    pub(crate) fn reset_filters(&self) {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_detector_presence_reset_filters(self.0.as_ptr()) }
    }

    /// Returns the distance in meters of point `index` of the sweep.
    pub(crate) fn distance_m(&self, index: u16) -> f32 {
        // SAFETY: the handle is valid.
        unsafe { sys::acc_detector_presence_get_distance_m(self.0.as_ptr(), index) }
    }

    /// Processes the frame that the sensor read into `buffer`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BufferMisaligned`], [`Error::Spi`], [`Operation::PresenceProcess`],
    /// or [`Error::InvalidFrame`] if the depthwise scores are not inside `buffer`.
    pub(crate) fn process<'b>(
        &mut self,
        buffer: &'b mut [u8],
    ) -> Result<DetectorResult<'b>, Error> {
        let (ptr, _) = raw_buffer(buffer)?;
        let mut raw = empty_result();

        // SAFETY: the handle is valid; `buffer` holds the data of the last read; `raw` is
        // valid for writes.
        let ok = unsafe { sys::acc_detector_presence_process(self.0.as_ptr(), ptr, &raw mut raw) };
        check(ok, Operation::PresenceProcess)?;

        let buffer: &'b [u8] = buffer;
        let len = usize::try_from(raw.depthwise_presence_scores_length)
            .map_err(|_| Error::InvalidFrame)?;
        let intra = slice_in(
            buffer,
            raw.depthwise_intra_presence_scores.cast_const(),
            len,
        )
        .ok_or(Error::InvalidFrame)?;
        let inter = slice_in(
            buffer,
            raw.depthwise_inter_presence_scores.cast_const(),
            len,
        )
        .ok_or(Error::InvalidFrame)?;

        Ok(DetectorResult {
            detected: raw.presence_detected,
            intra_score: raw.intra_presence_score,
            inter_score: raw.inter_presence_score,
            distance_m: raw.presence_distance,
            depthwise_intra_scores: intra,
            depthwise_inter_scores: inter,
            info: ResultInfo {
                tick: 0,
                data_saturated: raw.processing_result.data_saturated,
                frame_delayed: raw.processing_result.frame_delayed,
                calibration_needed: raw.processing_result.calibration_needed,
                temperature: raw.processing_result.temperature,
            },
        })
    }
}

impl Drop for PresenceHandle {
    fn drop(&mut self) {
        // SAFETY: the handle is valid and is not used after this call.
        unsafe { sys::acc_detector_presence_destroy(self.0.as_ptr()) }
    }
}

/// Returns a zeroed library result for the library to fill.
fn empty_result() -> sys::acc_detector_presence_result_t {
    sys::acc_detector_presence_result_t {
        presence_detected: false,
        intra_presence_score: 0.0,
        inter_presence_score: 0.0,
        presence_distance: 0.0,
        depthwise_intra_presence_scores: core::ptr::null_mut(),
        depthwise_inter_presence_scores: core::ptr::null_mut(),
        depthwise_presence_scores_length: 0,
        processing_result: sys::acc_processing_result_t {
            data_saturated: false,
            frame_delayed: false,
            calibration_needed: false,
            temperature: 0,
            frame: core::ptr::null_mut(),
        },
    }
}

/// Returns the profile of a library value, or `None` for an unknown value.
fn profile_from_raw(raw: sys::acc_config_profile_t) -> Option<Profile> {
    match raw {
        sys::ACC_CONFIG_PROFILE_1 => Some(Profile::Profile1),
        sys::ACC_CONFIG_PROFILE_2 => Some(Profile::Profile2),
        sys::ACC_CONFIG_PROFILE_3 => Some(Profile::Profile3),
        sys::ACC_CONFIG_PROFILE_4 => Some(Profile::Profile4),
        sys::ACC_CONFIG_PROFILE_5 => Some(Profile::Profile5),
        _ => None,
    }
}
