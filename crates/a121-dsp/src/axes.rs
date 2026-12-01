//! Physical axes of a frame: distance per point and velocity per FFT bin.

use a121::{Metadata, SensorConfig, SubsweepConfig};

use crate::prelude::*;

/// Half the A121 wavelength (60.5 GHz), in meters. One full phase turn per sweep
/// equals this distance of radial motion.
pub const HALF_WAVELENGTH_M: f32 = 2.5e-3;

/// Returns the distance of each point of one subsweep, in meters.
#[must_use]
pub fn subsweep_distances_m(subsweep: &SubsweepConfig, metadata: &Metadata) -> Vec<f32> {
    (0..subsweep.num_points)
        .map(|index| subsweep.distance_m(index, metadata.base_step_length_m))
        .collect()
}

/// Returns the distance of each point of a sweep (all subsweeps in order), in meters.
#[must_use]
pub fn distances_m(config: &SensorConfig, metadata: &Metadata) -> Vec<f32> {
    config
        .subsweeps
        .iter()
        .flat_map(|subsweep| subsweep_distances_m(subsweep, metadata))
        .collect()
}

/// Velocity axis of a distance-velocity map.
#[derive(Debug, Clone, PartialEq)]
pub struct VelocityAxis {
    /// Velocity of each row, in meters per second, ascending. Positive values move away.
    pub velocities_mps: Vec<f32>,
    /// Distance between two adjacent bins, in meters per second.
    pub resolution_mps: f32,
}

/// Returns the velocity axis for the rows of [`SparseIq`](crate::sparse_iq::SparseIq) maps.
///
/// The sweep rate is the configured one, or the maximum sweep rate of the metadata
/// if it is not set. This is `get_approx_fft_vels` of the Python tool.
#[must_use]
#[expect(
    clippy::cast_precision_loss,
    clippy::cast_possible_wrap,
    reason = "sweeps per frame is at most 4095, which is exact in f32 and i64"
)]
pub fn velocity_axis(config: &SensorConfig, metadata: &Metadata) -> VelocityAxis {
    let sweep_rate = config.sweep_rate.unwrap_or(metadata.max_sweep_rate);
    let spf = usize::from(config.sweeps_per_frame);
    let f_to_v = HALF_WAVELENGTH_M * sweep_rate;
    let half = (spf / 2) as i64;

    let velocities_mps = (0..spf as i64)
        .map(|k| (k - half) as f32 / spf as f32 * f_to_v)
        .collect();

    VelocityAxis {
        velocities_mps,
        resolution_mps: f_to_v / spf as f32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_axis_matches_fftshifted_fftfreq() {
        let config = a121::SensorConfig {
            sweeps_per_frame: 4,
            sweep_rate: Some(1000.0),
            ..a121::SensorConfig::default()
        };
        let metadata = Metadata {
            frame_data_length: 0,
            sweep_data_length: 0,
            subsweep_data_offset: heapless_empty(),
            subsweep_data_length: heapless_empty(),
            calibration_temperature: 0,
            base_step_length_m: 0.0025,
            max_sweep_rate: 0.0,
            high_speed_mode: None,
            tick_period_us: 0,
        };
        let axis = velocity_axis(&config, &metadata);

        // fftshift(fftfreq(4)) = [-0.5, -0.25, 0, 0.25], times 2.5e-3 * 1000.
        assert_eq!(axis.velocities_mps, vec![-1.25, -0.625, 0.0, 0.625]);
        assert!((axis.resolution_mps - 0.625).abs() < 1e-6);
    }

    /// Returns an empty bounded vector.
    fn heapless_empty() -> a121::metadata::SubsweepValues {
        a121::metadata::SubsweepValues::new()
    }
}
