//! Configuration of one sensor: subsweeps, frame layout, rates and idle states.

use heapless::Vec;

use super::{ConfigError, IdleState, SubsweepConfig};
use crate::SENSOR_BUFFER_POINTS;

/// Largest number of subsweeps in one sweep.
pub const MAX_SUBSWEEPS: usize = 4;

/// Configuration of one sensor, equal to `acc_config_t` in the C SDK.
///
/// A frame holds `sweeps_per_frame` sweeps. A sweep holds all subsweeps in order.
///
/// # Examples
///
/// ```
/// use a121::{Profile, SensorConfig};
///
/// let mut config = SensorConfig::default();
/// config.sweeps_per_frame = 16;
/// config.subsweeps[0].profile = Profile::Profile1;
/// config.subsweeps[0].num_points = 40;
/// assert_eq!(config.validate(), Ok(()));
/// ```
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorConfig {
    /// The subsweeps of one sweep. Must hold 1 to [`MAX_SUBSWEEPS`] entries.
    ///
    /// The PRF must not increase from one subsweep to the next.
    pub subsweeps: Vec<SubsweepConfig, MAX_SUBSWEEPS>,
    /// Number of sweeps in one frame. Must be 1 or more.
    pub sweeps_per_frame: u16,
    /// Sweep rate in hertz. `None` measures sweeps as fast as possible.
    pub sweep_rate: Option<f32>,
    /// Frame rate in hertz. `None` measures frames as fast as the host reads them.
    pub frame_rate: Option<f32>,
    /// Measures a continuous stream of sweeps without a gap between frames.
    ///
    /// Needs a sweep rate, no frame rate, and equal idle states.
    pub continuous_sweep_mode: bool,
    /// Splits the sensor buffer in two halves, so the host reads one half while the
    /// sensor writes the other. Halves the available buffer.
    pub double_buffering: bool,
    /// Idle state between frames. Must be deeper than or equal to `inter_sweep_idle_state`.
    pub inter_frame_idle_state: IdleState,
    /// Idle state between sweeps.
    pub inter_sweep_idle_state: IdleState,
}

impl Default for SensorConfig {
    fn default() -> Self {
        let mut subsweeps = Vec::new();
        subsweeps
            .push(SubsweepConfig::default())
            .expect("capacity is MAX_SUBSWEEPS, which is 1 or more");

        Self {
            subsweeps,
            sweeps_per_frame: 1,
            sweep_rate: None,
            frame_rate: None,
            continuous_sweep_mode: false,
            double_buffering: false,
            inter_frame_idle_state: IdleState::DeepSleep,
            inter_sweep_idle_state: IdleState::Ready,
        }
    }
}

impl SensorConfig {
    /// Returns the number of points in one sweep (all subsweeps together).
    #[must_use]
    pub fn sweep_points(&self) -> u32 {
        self.subsweeps.iter().map(|s| u32::from(s.num_points)).sum()
    }

    /// Returns the number of points in one frame.
    #[must_use]
    pub fn frame_points(&self) -> u32 {
        self.sweep_points()
            .saturating_mul(u32::from(self.sweeps_per_frame))
    }

    /// Checks all rules of this configuration and its subsweeps.
    ///
    /// # Errors
    ///
    /// Returns the first [`ConfigError`] that applies.
    pub fn validate(&self) -> Result<(), ConfigError> {
        self.validate_layout()?;
        self.validate_rates()?;
        self.validate_idle_states()?;
        self.validate_continuous_sweep_mode()?;

        for (index, subsweep) in self.subsweeps.iter().enumerate() {
            subsweep.validate(index)?;
        }

        Ok(())
    }

    /// Checks the subsweep count, the PRF order and the buffer usage.
    fn validate_layout(&self) -> Result<(), ConfigError> {
        if self.subsweeps.is_empty() {
            return Err(ConfigError::NoSubsweeps);
        }

        if self.sweeps_per_frame == 0 {
            return Err(ConfigError::SweepsPerFrameZero);
        }

        for (index, pair) in self.subsweeps.windows(2).enumerate() {
            if pair[1].prf.frequency_hz() > pair[0].prf.frequency_hz() {
                return Err(ConfigError::PrfNotDescending {
                    subsweep: index + 1,
                });
            }
        }

        let available = self.available_buffer_points();
        let required = self.frame_points();
        if required > available {
            return Err(ConfigError::BufferTooLarge {
                required,
                available,
            });
        }

        Ok(())
    }

    /// Returns the number of buffer points one frame can use.
    fn available_buffer_points(&self) -> u32 {
        if self.double_buffering {
            SENSOR_BUFFER_POINTS / 2 - 1
        } else {
            SENSOR_BUFFER_POINTS - 1
        }
    }

    /// Checks that the rates are valid and compatible.
    fn validate_rates(&self) -> Result<(), ConfigError> {
        let is_valid = |rate: Option<f32>| rate.is_none_or(|r| r.is_finite() && r > 0.0);
        if !is_valid(self.sweep_rate) || !is_valid(self.frame_rate) {
            return Err(ConfigError::InvalidRate);
        }

        if let (Some(sweep_rate), Some(frame_rate)) = (self.sweep_rate, self.frame_rate) {
            let max_frame_rate = sweep_rate / f32::from(self.sweeps_per_frame);
            if frame_rate > max_frame_rate {
                return Err(ConfigError::FrameRateTooHigh);
            }
        }

        Ok(())
    }

    /// Checks that the inter frame idle state is deeper than or equal to the inter sweep one.
    fn validate_idle_states(&self) -> Result<(), ConfigError> {
        if self.inter_frame_idle_state > self.inter_sweep_idle_state {
            return Err(ConfigError::IdleStateOrder);
        }

        Ok(())
    }

    /// Checks the rules of continuous sweep mode, if it is enabled.
    fn validate_continuous_sweep_mode(&self) -> Result<(), ConfigError> {
        if !self.continuous_sweep_mode {
            return Ok(());
        }

        if self.frame_rate.is_some() {
            return Err(ConfigError::ContinuousSweepWithFrameRate);
        }

        if self.sweep_rate.is_none() {
            return Err(ConfigError::ContinuousSweepWithoutSweepRate);
        }

        if self.inter_frame_idle_state != self.inter_sweep_idle_state {
            return Err(ConfigError::ContinuousSweepIdleStatesDiffer);
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Prf;

    #[test]
    fn default_is_valid() {
        assert_eq!(SensorConfig::default().validate(), Ok(()));
    }

    #[test]
    fn buffer_limit() {
        let config = SensorConfig {
            sweeps_per_frame: 26,
            ..SensorConfig::default()
        };
        assert_eq!(
            config.validate(),
            Err(ConfigError::BufferTooLarge {
                required: 4160,
                available: 4095
            })
        );
    }

    #[test]
    fn prf_must_not_increase() {
        let mut config = SensorConfig::default();
        config.subsweeps[0].prf = Prf::Prf13_0MHz;
        config
            .subsweeps
            .push(SubsweepConfig::default())
            .expect("capacity is 4");
        assert_eq!(
            config.validate(),
            Err(ConfigError::PrfNotDescending { subsweep: 1 })
        );
    }

    #[test]
    fn idle_state_order() {
        let config = SensorConfig {
            inter_frame_idle_state: IdleState::Ready,
            inter_sweep_idle_state: IdleState::Sleep,
            ..SensorConfig::default()
        };
        assert_eq!(config.validate(), Err(ConfigError::IdleStateOrder));
    }

    #[test]
    fn frame_rate_bound_by_sweep_rate() {
        let config = SensorConfig {
            sweeps_per_frame: 10,
            sweep_rate: Some(100.0),
            frame_rate: Some(20.0),
            ..SensorConfig::default()
        };
        assert_eq!(config.validate(), Err(ConfigError::FrameRateTooHigh));
    }
}
