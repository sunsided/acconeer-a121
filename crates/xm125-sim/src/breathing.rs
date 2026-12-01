//! Behavior of the I²C Breathing Reference Application.
//!
//! After `START_APP` the application is in the `INIT` state. Each
//! [`Xm125Model::run_frame`] then evaluates the person of [`Xm125Model::set_breather`]:
//!
//! - nobody in the interval: `NO_PRESENCE`;
//! - a fast motion score above the intra detection threshold: `INTRA_PRESENCE`;
//! - the first frame with a still person: `DETERMINE_DISTANCE`;
//! - later frames: `ESTIMATE_BREATHING_RATE` with the rate of the person, if the rate is
//!   inside the configured breathing rate limits.
//!
//! The model does not wait for the distance determination duration or the time series
//! length; one frame stands for each phase.

use xm125_registers::breathing::{AppState, Command};

use crate::{RESULT_ADDRESS, Xm125Model};

/// Number of result registers from [`RESULT_ADDRESS`]: result, breathing rate and state.
const RESULT_COUNT: u16 = 3;

/// Address of the start register.
const START: u16 = 0x0040;

/// Address of the end register.
const END: u16 = 0x0041;

/// Address of the register with the number of distances to analyze.
const NUM_DISTANCES: u16 = 0x0042;

/// Address of the lowest breathing rate register.
const LOWEST_RATE: u16 = 0x0045;

/// Address of the highest breathing rate register.
const HIGHEST_RATE: u16 = 0x0046;

/// Address of the time series length register.
const TIME_SERIES_LENGTH: u16 = 0x0047;

/// Address of the frame rate register.
const FRAME_RATE: u16 = 0x0048;

/// Address of the sweeps per frame register.
const SWEEPS_PER_FRAME: u16 = 0x0049;

/// Address of the HWAAS register.
const HWAAS: u16 = 0x004a;

/// Address of the profile register.
const PROFILE: u16 = 0x004b;

/// Address of the intra detection threshold register.
const INTRA_THRESHOLD: u16 = 0x004c;

/// Application status: all setup steps OK (bits 0 to 7).
const ALL_OK: u32 = 0x0000_00ff;

/// Application status: the configuration apply failed.
const CONFIG_APPLY_ERROR: u32 = 1 << 23;

/// Application status: the application failed and needs a restart.
const APP_ERROR: u32 = 1 << 28;

/// Breathing result: a new rate in the last frame, and since the last read.
const RESULT_READY_BOTH: u32 = 0b11;

/// Breathing result: a new rate since the last read of the result register.
const RESULT_READY_STICKY: u32 = 1 << 1;

/// Largest HWAAS value of the A121.
const MAX_HWAAS: u32 = 511;

/// Configuration registers of the breathing application and their power-up defaults.
pub(crate) const CONFIG_DEFAULTS: [(u16, u32); 13] = [
    (START, 300), // mm
    (END, 1500),  // mm
    (NUM_DISTANCES, 3),
    (0x0043, 5),              // distance determination duration, s
    (0x0044, 1),              // use presence processor
    (LOWEST_RATE, 6),         // breaths per minute
    (HIGHEST_RATE, 60),       // breaths per minute
    (TIME_SERIES_LENGTH, 20), // s
    (FRAME_RATE, 10_000),     // mHz
    (SWEEPS_PER_FRAME, 16),
    (HWAAS, 32),
    (PROFILE, 3),
    (INTRA_THRESHOLD, 6000), // milli-units
];

/// A breathing person in front of the simulated breathing application.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Breather {
    /// Distance in millimeters.
    pub distance_mm: u32,
    /// Breathing rate, in milli-breaths per minute.
    pub rate_millibpm: u32,
    /// Fast motion score, in milli-units. Above the intra detection threshold, the person
    /// moves too much for a breathing estimate.
    pub intra_score: u32,
}

/// State of the breathing application that is not in a register.
///
/// The `running` and `fail_next` flags of the presence state serve this application too.
#[derive(Debug, Copy, Clone, Default)]
pub(crate) struct State {
    /// The simulated person. `None` is an empty room.
    target: Option<Breather>,
    /// Frames in a row with a still person in the interval.
    still_frames: u32,
}

impl State {
    /// Returns the state after `RESET_MODULE`: the person stays, everything else resets.
    pub(crate) fn after_restart(self) -> Self {
        Self {
            target: self.target,
            ..Self::default()
        }
    }
}

/// Returns `true` if `address` is a read-only result register of the breathing application.
pub(crate) fn is_result(address: u16) -> bool {
    (RESULT_ADDRESS..RESULT_ADDRESS + RESULT_COUNT).contains(&address)
}

/// Returns `true` if `command` is a breathing application command.
pub(crate) fn is_command(command: u32) -> bool {
    Command::try_from(command).is_ok()
}

impl Xm125Model {
    /// Sets the person that the next frames of the breathing application see. `None` is an
    /// empty room.
    pub fn set_breather(&mut self, target: Option<Breather>) {
        self.breathing.target = target;
    }

    /// Runs a breathing application command after its busy phase.
    pub(crate) fn run_breathing_command(&mut self, command: u32) {
        match Command::try_from(command) {
            Ok(Command::ApplyConfiguration) => self.apply_breathing_configuration(),
            Ok(Command::StartApp) => self.start_breathing_app(),
            Ok(Command::StopApp) => self.presence.running = false,
            _ => {}
        }
    }

    /// Runs one frame of the running breathing application.
    pub(crate) fn run_breathing_frame(&mut self) {
        if core::mem::take(&mut self.presence.fail_next) {
            self.detector_status |= APP_ERROR;
            self.presence.running = false;
            return;
        }

        let (state, rate) = self.next_breathing_state();
        let temperature = u32::from(self.temperature.cast_unsigned()) << 16;
        let sticky = self.result[0] & RESULT_READY_STICKY;
        let ready = if rate > 0 { RESULT_READY_BOTH } else { 0 };

        self.result[0] = temperature | sticky | ready;
        self.result[1] = rate;
        self.result[2] = state as u32;
        self.measure_counter = self.measure_counter.wrapping_add(1);
    }

    /// Advances the state machine by one frame. Returns the state and the new breathing
    /// rate in milli-breaths per minute, or 0 without a new rate.
    fn next_breathing_state(&mut self) -> (AppState, u32) {
        let interval = self.config_value(START)..=self.config_value(END);
        let target = self
            .breathing
            .target
            .filter(|target| interval.contains(&target.distance_mm));

        let Some(target) = target else {
            self.breathing.still_frames = 0;
            return (AppState::NoPresence, 0);
        };

        if target.intra_score > self.config_value(INTRA_THRESHOLD) {
            self.breathing.still_frames = 0;
            return (AppState::IntraPresence, 0);
        }

        self.breathing.still_frames = self.breathing.still_frames.saturating_add(1);
        if self.breathing.still_frames == 1 {
            return (AppState::DetermineDistance, 0);
        }

        (AppState::EstimateBreathingRate, self.rate_in_limits(target))
    }

    /// Returns the rate of `target`, or 0 if it is outside the configured limits.
    fn rate_in_limits(&self, target: Breather) -> u32 {
        let lowest = self.config_value(LOWEST_RATE).saturating_mul(1000);
        let highest = self.config_value(HIGHEST_RATE).saturating_mul(1000);
        if (lowest..=highest).contains(&target.rate_millibpm) {
            target.rate_millibpm
        } else {
            0
        }
    }

    /// Applies the configuration: fails for values that the application rejects.
    fn apply_breathing_configuration(&mut self) {
        let valid = self.config_value(START) < self.config_value(END)
            && self.config_value(LOWEST_RATE) < self.config_value(HIGHEST_RATE)
            && self.config_value(NUM_DISTANCES) > 0
            && self.config_value(TIME_SERIES_LENGTH) > 0
            && self.config_value(FRAME_RATE) > 0
            && self.config_value(SWEEPS_PER_FRAME) > 0
            && (1..=MAX_HWAAS).contains(&self.config_value(HWAAS))
            && (1..=5).contains(&self.config_value(PROFILE));

        if !valid {
            self.detector_status |= CONFIG_APPLY_ERROR;
            return;
        }

        self.detector_status |= ALL_OK;
        self.configured = true;
    }

    /// Starts the application in the `INIT` state. Fails without a configuration.
    fn start_breathing_app(&mut self) {
        if !self.configured {
            self.detector_status |= APP_ERROR;
            return;
        }

        self.presence.running = true;
        self.breathing.still_frames = 0;
        self.result[..3].copy_from_slice(&[0, 0, AppState::Init as u32]);
    }
}

#[cfg(test)]
mod tests {
    use crate::tests::{read, wait, write};
    use crate::{Breather, Xm125Model};

    /// A still person at 0.8 m who breathes 15 times per minute.
    const PERSON: Breather = Breather {
        distance_mm: 800,
        rate_millibpm: 15_000,
        intra_score: 1000,
    };

    /// Applies the configuration and starts the application.
    fn start(model: &mut Xm125Model) -> u32 {
        write(model, 0x0100, &[1]);
        wait(model);
        write(model, 0x0100, &[2]);
        wait(model)
    }

    #[test]
    fn identifies_and_has_defaults() {
        let mut model = Xm125Model::breathing();
        assert_eq!(read(&mut model, 0xffff, 1), vec![3]);
        assert_eq!(read(&mut model, 0x0040, 2), vec![300, 1500]);
        assert_eq!(read(&mut model, 0x004c, 1), vec![6000]);
    }

    #[test]
    fn goes_through_the_states() {
        let mut model = Xm125Model::breathing();
        model.set_breather(Some(PERSON));
        assert_eq!(start(&mut model), 0xff);
        assert_eq!(read(&mut model, 0x0010, 3)[1..], [0, 0], "init");

        model.run_frame();
        assert_eq!(read(&mut model, 0x0010, 3)[1..], [0, 3], "distance");

        model.run_frame();
        let result = read(&mut model, 0x0010, 3);
        assert_eq!(result[0] & 0x3, 0x3);
        assert_eq!(result[1..], [15_000, 4], "rate");
        assert_eq!(read(&mut model, 0x0010, 1)[0] & 0x3, 0x1, "sticky cleared");
    }

    #[test]
    fn motion_and_empty_room() {
        let mut model = Xm125Model::breathing();
        model.set_breather(Some(Breather {
            intra_score: 7000,
            ..PERSON
        }));
        start(&mut model);
        model.run_frame();
        assert_eq!(read(&mut model, 0x0012, 1), vec![2]);

        model.set_breather(None);
        model.run_frame();
        assert_eq!(read(&mut model, 0x0012, 1), vec![1]);
    }

    #[test]
    fn rejects_inverted_rate_limits() {
        let mut model = Xm125Model::breathing();
        write(&mut model, 0x0045, &[30, 20]);
        write(&mut model, 0x0100, &[1]);
        assert_eq!(wait(&mut model), 1 << 23);
    }
}
