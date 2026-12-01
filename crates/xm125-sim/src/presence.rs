//! Behavior of the I²C Presence Detector application.
//!
//! After `START_DETECTOR`, each [`Xm125Model::run_frame`] evaluates the target of
//! [`Xm125Model::set_presence`] against the configured interval and thresholds, and
//! updates the result registers.

use xm125_registers::common::ApplicationId;
use xm125_registers::presence::Command;

use crate::{RESULT_ADDRESS, Xm125Model};

/// Address of the actual frame rate register.
pub(crate) const ACTUAL_FRAME_RATE_ADDRESS: u16 = 0x0020;

/// Number of result registers from [`RESULT_ADDRESS`]: result, distance, intra and inter
/// score.
const RESULT_COUNT: u16 = 4;

/// Address of the sweeps per frame register.
const SWEEPS_PER_FRAME: u16 = 0x0040;

/// Address of the inter-frame presence timeout register.
const PRESENCE_TIMEOUT: u16 = 0x0041;

/// Address of the intra detection enable register.
const INTRA_ENABLED: u16 = 0x0043;

/// Address of the inter detection enable register.
const INTER_ENABLED: u16 = 0x0044;

/// Address of the frame rate register.
const FRAME_RATE: u16 = 0x0045;

/// Address of the intra detection threshold register.
const INTRA_THRESHOLD: u16 = 0x0046;

/// Address of the inter detection threshold register.
const INTER_THRESHOLD: u16 = 0x0047;

/// Address of the start register.
const START: u16 = 0x0052;

/// Address of the end register.
const END: u16 = 0x0053;

/// Address of the HWAAS register.
const HWAAS: u16 = 0x0055;

/// Address of the detection on GPIO register.
const DETECTION_ON_GPIO: u16 = 0x0080;

/// Detector status: all setup steps OK (bits 0 to 7).
const ALL_OK: u32 = 0x0000_00ff;

/// Detector status: the configuration apply failed.
const CONFIG_APPLY_ERROR: u32 = 1 << 23;

/// Detector status: the detector failed and needs a restart.
const DETECTOR_ERROR: u32 = 1 << 28;

/// Presence result: presence in the last frame.
const DETECTED: u32 = 1 << 0;

/// Presence result: presence since the last read of the result register.
const DETECTED_STICKY: u32 = 1 << 1;

/// Presence result: the detector failed.
const RESULT_DETECTOR_ERROR: u32 = 1 << 15;

/// Largest inter-frame presence timeout, in seconds.
const MAX_PRESENCE_TIMEOUT: u32 = 30;

/// Largest HWAAS value of the A121.
const MAX_HWAAS: u32 = 511;

/// Configuration registers of the presence detector and their power-up defaults.
pub(crate) const CONFIG_DEFAULTS: [(u16, u32); 24] = [
    (SWEEPS_PER_FRAME, 16),
    (PRESENCE_TIMEOUT, 3), // seconds
    (INTRA_ENABLED, 1),
    (INTER_ENABLED, 1),
    (FRAME_RATE, 12_000), // mHz
    (INTRA_THRESHOLD, 1300),
    (INTER_THRESHOLD, 1000),
    (0x0048, 500),  // inter-frame deviation time constant, ms
    (0x0049, 6000), // inter-frame fast cutoff, mHz
    (0x004a, 200),  // inter-frame slow cutoff, mHz
    (0x004b, 150),  // intra-frame time constant, ms
    (0x004c, 300),  // intra output time constant, ms
    (0x004d, 2000), // inter output time constant, ms
    (0x004e, 1),    // auto profile
    (0x004f, 1),    // auto step length
    (0x0050, 4),    // manual profile
    (0x0051, 72),   // manual step length
    (START, 300),   // mm
    (END, 2500),    // mm
    (0x0054, 1),    // reset filters on prepare
    (HWAAS, 32),
    (0x0056, 1),     // automatic subsweeps
    (0x0057, 15000), // signal quality, milli-dB
    (DETECTION_ON_GPIO, 0),
];

/// A moving target in front of the simulated presence detector.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Presence {
    /// Distance in millimeters.
    pub distance_mm: u32,
    /// Fast motion score, in milli-units.
    pub intra_score: u32,
    /// Slow motion score, in milli-units.
    pub inter_score: u32,
}

/// State of the presence detector that is not in a register.
#[derive(Debug, Copy, Clone, Default)]
pub(crate) struct State {
    /// `START_DETECTOR` ran and `STOP_DETECTOR` did not.
    pub(crate) running: bool,
    /// The simulated target. `None` is an empty room.
    pub(crate) target: Option<Presence>,
    /// The next frame reports a detector error.
    pub(crate) fail_next: bool,
    /// The frame rate the detector achieves, in millihertz. 0 until the first start.
    pub(crate) actual_frame_rate: u32,
}

impl State {
    /// Returns the state after `RESET_MODULE`: the target stays, everything else resets.
    pub(crate) fn after_restart(self) -> Self {
        Self {
            target: self.target,
            ..Self::default()
        }
    }
}

/// Returns `true` if `address` is a read-only result register of the presence detector.
pub(crate) fn is_result(address: u16) -> bool {
    (RESULT_ADDRESS..RESULT_ADDRESS + RESULT_COUNT).contains(&address)
        || address == ACTUAL_FRAME_RATE_ADDRESS
}

/// Returns `true` if `command` is a presence detector command.
pub(crate) fn is_command(command: u32) -> bool {
    Command::try_from(command).is_ok()
}

impl Xm125Model {
    /// Sets the target that the next frames see. `None` is an empty room.
    pub fn set_presence(&mut self, target: Option<Presence>) {
        self.presence.target = target;
    }

    /// Makes the next frame fail: a detector error in the presence result, or an
    /// application error in the status of the breathing application.
    pub fn fail_detector(&mut self) {
        self.presence.fail_next = true;
    }

    /// Returns `true` while the presence detector or the breathing application runs.
    #[must_use]
    pub fn is_running(&self) -> bool {
        self.presence.running
    }

    /// Returns the level of `MISC_GPIO0`: high while presence is detected and the detection
    /// on GPIO is enabled.
    #[must_use]
    pub fn gpio_high(&self) -> bool {
        self.presence.running
            && self.config_value(DETECTION_ON_GPIO) != 0
            && self.result[0] & DETECTED != 0
    }

    /// Runs one frame of a running presence detector or breathing application and updates
    /// the result registers. Does nothing while the application is stopped.
    pub fn run_frame(&mut self) {
        if !self.presence.running {
            return;
        }

        if self.application == ApplicationId::RefAppBreathing {
            self.run_breathing_frame();
            return;
        }

        let temperature = u32::from(self.temperature.cast_unsigned()) << 16;
        let sticky = self.result[0] & DETECTED_STICKY;
        if core::mem::take(&mut self.presence.fail_next) {
            self.result[0] = temperature | sticky | RESULT_DETECTOR_ERROR;
            return;
        }

        let (detected, distance, intra, inter) = match self.visible_target() {
            Some(target) => (
                self.is_detected(target),
                target.distance_mm,
                target.intra_score,
                target.inter_score,
            ),
            None => (false, 0, 0, 0),
        };

        let flags = if detected {
            DETECTED | DETECTED_STICKY
        } else {
            0
        };
        self.result[0] = temperature | sticky | flags;
        self.result[1] = if detected { distance } else { 0 };
        self.result[2] = intra;
        self.result[3] = inter;
        self.measure_counter = self.measure_counter.wrapping_add(1);
    }

    /// Runs a presence detector command after its busy phase.
    pub(crate) fn run_presence_command(&mut self, command: u32) {
        match Command::try_from(command) {
            Ok(Command::ApplyConfiguration) => self.apply_presence_configuration(),
            Ok(Command::StartDetector) => self.start_presence_detector(),
            Ok(Command::StopDetector) => self.presence.running = false,
            _ => {}
        }
    }

    /// Clears the sticky detection flag after a read of the result register.
    pub(crate) fn clear_sticky(&mut self) {
        self.result[0] &= !DETECTED_STICKY;
    }

    /// Applies the configuration: fails for values that the detector rejects.
    fn apply_presence_configuration(&mut self) {
        let valid = self.config_value(START) < self.config_value(END)
            && self.config_value(FRAME_RATE) > 0
            && self.config_value(SWEEPS_PER_FRAME) > 0
            && self.config_value(PRESENCE_TIMEOUT) <= MAX_PRESENCE_TIMEOUT
            && (1..=MAX_HWAAS).contains(&self.config_value(HWAAS));

        if !valid {
            self.detector_status |= CONFIG_APPLY_ERROR;
            return;
        }

        self.detector_status |= ALL_OK;
        self.configured = true;
    }

    /// Starts the detector and runs the first frame. Fails without a configuration.
    fn start_presence_detector(&mut self) {
        if !self.configured {
            self.detector_status |= DETECTOR_ERROR;
            return;
        }

        self.presence.running = true;
        self.presence.actual_frame_rate = self.config_value(FRAME_RATE);
        self.run_frame();
    }

    /// Returns the target if it is inside the configured interval.
    fn visible_target(&self) -> Option<Presence> {
        let interval = self.config_value(START)..=self.config_value(END);
        self.presence
            .target
            .filter(|target| interval.contains(&target.distance_mm))
    }

    /// Returns `true` if an enabled score of `target` exceeds its threshold.
    fn is_detected(&self, target: Presence) -> bool {
        let intra = self.config_value(INTRA_ENABLED) != 0
            && target.intra_score > self.config_value(INTRA_THRESHOLD);
        let inter = self.config_value(INTER_ENABLED) != 0
            && target.inter_score > self.config_value(INTER_THRESHOLD);

        intra || inter
    }

    /// Returns a configuration register, or 0 for an address without one.
    pub(crate) fn config_value(&self, address: u16) -> u32 {
        self.config.get(&address).copied().unwrap_or(0)
    }
}

#[cfg(test)]
mod tests {
    use crate::tests::{read, wait, write};
    use crate::{Presence, Xm125Model};

    /// A person at 1 m with fast and slow motion above the default thresholds.
    const PERSON: Presence = Presence {
        distance_mm: 1000,
        intra_score: 2000,
        inter_score: 1500,
    };

    /// Applies the configuration and starts the detector.
    fn start(model: &mut Xm125Model) -> u32 {
        write(model, 0x0100, &[1]);
        wait(model);
        write(model, 0x0100, &[2]);
        wait(model)
    }

    #[test]
    fn identifies_and_has_defaults() {
        let mut model = Xm125Model::presence();
        assert_eq!(read(&mut model, 0xffff, 1), vec![2]);
        assert_eq!(read(&mut model, 0x0052, 2), vec![300, 2500]);
        assert_eq!(read(&mut model, 0x0045, 1), vec![12_000]);
    }

    #[test]
    fn detects_a_person_and_keeps_the_sticky_flag() {
        let mut model = Xm125Model::presence();
        model.set_presence(Some(PERSON));
        assert_eq!(start(&mut model), 0xff);

        let result = read(&mut model, 0x0010, 4);
        assert_eq!(result[0] & 0x3, 0x3);
        assert_eq!(&result[1..], &[1000, 2000, 1500]);

        model.set_presence(None);
        model.run_frame();
        model.set_presence(Some(PERSON));
        model.run_frame();
        model.set_presence(None);
        model.run_frame();
        assert_eq!(read(&mut model, 0x0010, 1)[0] & 0x3, 0x2, "sticky only");
        assert_eq!(
            read(&mut model, 0x0010, 1)[0] & 0x3,
            0x0,
            "cleared by the read"
        );
        assert_eq!(read(&mut model, 0x0020, 1), vec![12_000]);
        assert_eq!(read(&mut model, 0x0002, 1), vec![4]);
    }

    #[test]
    fn rejects_an_empty_interval() {
        let mut model = Xm125Model::presence();
        write(&mut model, 0x0052, &[2000, 1000]);
        write(&mut model, 0x0100, &[1]);
        assert_eq!(wait(&mut model), 1 << 23);
    }

    #[test]
    fn start_without_configuration_fails() {
        let mut model = Xm125Model::presence();
        write(&mut model, 0x0100, &[2]);
        assert_eq!(wait(&mut model), 1 << 28);
        assert!(!model.is_running());
    }

    #[test]
    fn gpio_follows_the_detection() {
        let mut model = Xm125Model::presence();
        write(&mut model, 0x0080, &[1]);
        model.set_presence(Some(PERSON));
        start(&mut model);
        assert!(model.gpio_high());

        write(&mut model, 0x0100, &[3]);
        wait(&mut model);
        assert!(!model.gpio_high());
    }
}
