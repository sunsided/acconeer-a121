//! Frame layout that the sensor reports after setup, equal to `acc_processing_metadata_t`.

use heapless::Vec;

use crate::MAX_SUBSWEEPS;

/// One value per subsweep, for example offsets or lengths.
pub type SubsweepValues = Vec<u32, MAX_SUBSWEEPS>;

/// Layout of the frames of a set-up session.
///
/// All lengths and offsets count IQ points, not bytes.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Metadata {
    /// Number of points in one frame.
    pub frame_data_length: u32,
    /// Number of points in one sweep. Never zero for a valid session.
    pub sweep_data_length: u32,
    /// Offset of each subsweep within a sweep.
    pub subsweep_data_offset: SubsweepValues,
    /// Number of points of each subsweep.
    pub subsweep_data_length: SubsweepValues,
    /// Sensor temperature at calibration, in degrees Celsius.
    pub calibration_temperature: i16,
    /// Exact distance between two base points, in meters.
    pub base_step_length_m: f32,
    /// Highest sweep rate this configuration allows, in hertz.
    pub max_sweep_rate: f32,
    /// `Some(true)` if the sensor uses high speed mode. `None` if the server does not report it.
    pub high_speed_mode: Option<bool>,
    /// Tick period as the server reports it, in microseconds. The XM125 server sends 0.
    ///
    /// Prefer `ticks_per_second` from the server system info to convert
    /// [`ResultInfo::tick`](crate::ResultInfo::tick).
    pub tick_period_us: u32,
}

impl Metadata {
    /// Returns the number of sweeps in one frame, or 0 if the sweep length is 0.
    #[must_use]
    pub fn sweeps_per_frame(&self) -> u32 {
        self.frame_data_length
            .checked_div(self.sweep_data_length)
            .unwrap_or(0)
    }
}
