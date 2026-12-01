//! Conversion of an [`a121::SensorConfig`] into the setter calls of an RSS config.
//!
//! The conversion does not call the library: it writes into a [`ConfigSink`]. The FFI
//! module implements the sink for an `acc_config_t` handle; the tests record the calls.

use a121::{ConfigError, IdleState, SensorConfig, SubsweepConfig};

/// Receiver of the setter calls of one RSS config, in the order the library needs.
pub(crate) trait ConfigSink {
    /// Sets the number of subsweeps. The conversion calls it before any subsweep setter.
    fn num_subsweeps(&mut self, count: u8);
    /// Sets the number of sweeps in one frame.
    fn sweeps_per_frame(&mut self, sweeps: u16);
    /// Sets the sweep rate in hertz. 0 means "as fast as possible".
    fn sweep_rate(&mut self, hz: f32);
    /// Sets the frame rate in hertz. 0 means "as fast as the host reads".
    fn frame_rate(&mut self, hz: f32);
    /// Enables or disables continuous sweep mode.
    fn continuous_sweep_mode(&mut self, enabled: bool);
    /// Enables or disables double buffering.
    fn double_buffering(&mut self, enabled: bool);
    /// Sets the idle state between frames.
    fn inter_frame_idle_state(&mut self, state: IdleState);
    /// Sets the idle state between sweeps.
    fn inter_sweep_idle_state(&mut self, state: IdleState);
    /// Sets all parameters of subsweep `index`.
    fn subsweep(&mut self, index: u8, subsweep: &SubsweepConfig);
}

/// Validates `config` and writes all its fields into `sink`.
///
/// # Errors
///
/// Returns the first rule of [`SensorConfig::validate`] that `config` breaks. Then `sink`
/// receives no calls.
pub(crate) fn apply(config: &SensorConfig, sink: &mut impl ConfigSink) -> Result<(), ConfigError> {
    config.validate()?;

    let count = u8::try_from(config.subsweeps.len())
        .expect("a SensorConfig holds at most MAX_SUBSWEEPS (4) subsweeps");

    sink.num_subsweeps(count);
    sink.sweeps_per_frame(config.sweeps_per_frame);
    sink.sweep_rate(rate_or_off(config.sweep_rate));
    sink.frame_rate(rate_or_off(config.frame_rate));
    sink.continuous_sweep_mode(config.continuous_sweep_mode);
    sink.double_buffering(config.double_buffering);
    sink.inter_frame_idle_state(config.inter_frame_idle_state);
    sink.inter_sweep_idle_state(config.inter_sweep_idle_state);

    for (index, subsweep) in (0..count).zip(&config.subsweeps) {
        sink.subsweep(index, subsweep);
    }

    Ok(())
}

/// Returns the rate in hertz, or 0 (the RSS value for "off") for `None`.
fn rate_or_off(rate: Option<f32>) -> f32 {
    rate.unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use a121::{Prf, Profile};

    use super::*;

    /// One recorded setter call.
    #[derive(Debug, Clone, PartialEq)]
    enum Call {
        /// [`ConfigSink::num_subsweeps`].
        NumSubsweeps(u8),
        /// [`ConfigSink::sweeps_per_frame`].
        SweepsPerFrame(u16),
        /// [`ConfigSink::sweep_rate`].
        SweepRate(f32),
        /// [`ConfigSink::frame_rate`].
        FrameRate(f32),
        /// [`ConfigSink::continuous_sweep_mode`].
        ContinuousSweepMode(bool),
        /// [`ConfigSink::double_buffering`].
        DoubleBuffering(bool),
        /// [`ConfigSink::inter_frame_idle_state`].
        InterFrameIdleState(IdleState),
        /// [`ConfigSink::inter_sweep_idle_state`].
        InterSweepIdleState(IdleState),
        /// [`ConfigSink::subsweep`].
        Subsweep(u8, SubsweepConfig),
    }

    /// A sink that records all calls in order.
    #[derive(Default)]
    struct Recorder(Vec<Call>);

    impl ConfigSink for Recorder {
        fn num_subsweeps(&mut self, count: u8) {
            self.0.push(Call::NumSubsweeps(count));
        }

        fn sweeps_per_frame(&mut self, sweeps: u16) {
            self.0.push(Call::SweepsPerFrame(sweeps));
        }

        fn sweep_rate(&mut self, hz: f32) {
            self.0.push(Call::SweepRate(hz));
        }

        fn frame_rate(&mut self, hz: f32) {
            self.0.push(Call::FrameRate(hz));
        }

        fn continuous_sweep_mode(&mut self, enabled: bool) {
            self.0.push(Call::ContinuousSweepMode(enabled));
        }

        fn double_buffering(&mut self, enabled: bool) {
            self.0.push(Call::DoubleBuffering(enabled));
        }

        fn inter_frame_idle_state(&mut self, state: IdleState) {
            self.0.push(Call::InterFrameIdleState(state));
        }

        fn inter_sweep_idle_state(&mut self, state: IdleState) {
            self.0.push(Call::InterSweepIdleState(state));
        }

        fn subsweep(&mut self, index: u8, subsweep: &SubsweepConfig) {
            self.0.push(Call::Subsweep(index, *subsweep));
        }
    }

    /// Returns a valid config with two subsweeps and non-default values.
    fn two_subsweeps() -> SensorConfig {
        let second = SubsweepConfig {
            start_point: 200,
            num_points: 20,
            step_length: 2,
            profile: Profile::Profile4,
            hwaas: 32,
            receiver_gain: 10,
            prf: Prf::Prf13_0MHz,
            ..SubsweepConfig::default()
        };
        let mut config = SensorConfig {
            sweeps_per_frame: 4,
            sweep_rate: Some(100.0),
            frame_rate: None,
            double_buffering: true,
            inter_frame_idle_state: IdleState::Sleep,
            inter_sweep_idle_state: IdleState::Ready,
            ..SensorConfig::default()
        };
        config.subsweeps.push(second).expect("capacity is 4");

        config
    }

    #[test]
    fn writes_all_fields_in_order() {
        let config = two_subsweeps();
        let mut recorder = Recorder::default();

        apply(&config, &mut recorder).expect("the config is valid");

        assert_eq!(
            recorder.0,
            [
                Call::NumSubsweeps(2),
                Call::SweepsPerFrame(4),
                Call::SweepRate(100.0),
                Call::FrameRate(0.0),
                Call::ContinuousSweepMode(false),
                Call::DoubleBuffering(true),
                Call::InterFrameIdleState(IdleState::Sleep),
                Call::InterSweepIdleState(IdleState::Ready),
                Call::Subsweep(0, config.subsweeps[0]),
                Call::Subsweep(1, config.subsweeps[1]),
            ]
        );
    }

    #[test]
    fn invalid_config_makes_no_calls() {
        let config = SensorConfig {
            sweeps_per_frame: 0,
            ..SensorConfig::default()
        };
        let mut recorder = Recorder::default();

        assert_eq!(
            apply(&config, &mut recorder),
            Err(ConfigError::SweepsPerFrameZero)
        );
        assert_eq!(recorder.0, []);
    }
}
