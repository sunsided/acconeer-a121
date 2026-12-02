//! Behavior of the I²C Cargo Example Application.
//!
//! The application measures on command only. `MEASURE_UTILIZATION_LEVEL` takes the closest
//! reflector of [`Xm125Model::set_scene`] as the front of the cargo. `MEASURE_PRESENCE`
//! reports the target of [`Xm125Model::set_presence`] as the result of a whole burst.
//!
//! The user guide gives no power-up values for the configuration registers. The model
//! uses its own values for them, except that presence is off until the host enables it.
//! It takes the nominal container lengths (10, 20 and 40 ft) as the fill level scale.

use xm125_registers::cargo::{ApplicationStatus, Command};

use crate::{Layout, Xm125Model};

/// Address of the actual presence update rate register.
pub(crate) const ACTUAL_UPDATE_RATE_ADDRESS: u16 = 0x0003;

/// Address of the result header register.
const RESULT_HEADER: u16 = 0x0020;

/// Number of result registers from [`RESULT_HEADER`]: header, three fill level and three
/// presence registers.
const RESULT_COUNT: u16 = 7;

/// Status, command and result registers of the cargo application.
pub(crate) const LAYOUT: Layout = Layout {
    status: 0x0004,
    command: 0x0030,
    result: RESULT_HEADER,
    busy: 1 << 18,
    error_mask: ApplicationStatus::ERROR_MASK,
};

/// Address of the container size register.
const CONTAINER_SIZE: u16 = 0x0010;

/// Address of the register that enables the fill level measurement.
const ACTIVATE_UTILIZATION: u16 = 0x0011;

/// Address of the register that enables the presence burst.
const ACTIVATE_PRESENCE: u16 = 0x0014;

/// Address of the presence update rate register.
const PRESENCE_UPDATE_RATE: u16 = 0x0015;

/// Address of the presence sweeps per frame register.
const PRESENCE_SWEEPS: u16 = 0x0016;

/// Address of the presence inter detection threshold register.
const INTER_THRESHOLD: u16 = 0x0018;

/// Address of the presence intra detection threshold register.
const INTRA_THRESHOLD: u16 = 0x0019;

/// Application status: all setup steps OK (bits 0 to 7).
const ALL_OK: u32 = 0x0000_00ff;

/// Application status: the configuration apply failed.
const CONFIG_APPLY_ERROR: u32 = 1 << 16;

/// Application status: the application failed and needs a restart.
const APPLICATION_ERROR: u32 = 1 << 17;

/// Result header: the fill level registers are valid.
const UTILIZATION_VALID: u32 = 1 << 17;

/// Result header: the presence registers are valid.
const PRESENCE_VALID: u32 = 1 << 18;

/// Container length per 10 ft, in millimeters.
///
/// Not the nominal 3048 mm: on hardware (2026-12-02, 10 ft container) the fill level plus the
/// distance always added up to 2999 mm, so the module uses about 3.0 m per 10 ft. The model
/// rounds that to 3000 mm. The 20 ft and 40 ft lengths are scaled from it, unchecked.
const MM_PER_10_FT: u32 = 3000;

/// Configuration registers of the cargo application and the model's power-up values.
pub(crate) const CONFIG_DEFAULTS: [(u16, u32); 10] = [
    (CONTAINER_SIZE, 20), // ft
    (ACTIVATE_UTILIZATION, 1),
    (0x0012, 20_000), // utilization signal quality, milli-dB
    (0x0013, 500),    // utilization threshold sensitivity, milli-units
    (ACTIVATE_PRESENCE, 0),
    (PRESENCE_UPDATE_RATE, 12_000), // mHz
    (PRESENCE_SWEEPS, 16),
    (0x0017, 15_000),        // presence signal quality, milli-dB
    (INTER_THRESHOLD, 1000), // milli-units
    (INTRA_THRESHOLD, 1300), // milli-units
];

/// Returns `true` if `address` is a read-only result register of the cargo application.
pub(crate) fn is_result(address: u16) -> bool {
    (RESULT_HEADER..RESULT_HEADER + RESULT_COUNT).contains(&address)
        || address == ACTUAL_UPDATE_RATE_ADDRESS
}

/// Returns `true` if `command` is a cargo application command.
pub(crate) fn is_command(command: u32) -> bool {
    Command::try_from(command).is_ok()
}

impl Xm125Model {
    /// Runs a cargo application command after its busy phase.
    pub(crate) fn run_cargo_command(&mut self, command: u32) {
        match Command::try_from(command) {
            Ok(Command::ApplyConfiguration) => self.apply_cargo_configuration(),
            Ok(Command::MeasureUtilizationLevel) => self.measure_utilization(),
            Ok(Command::MeasurePresence) => self.measure_cargo_presence(),
            _ => {}
        }
    }

    /// Applies the configuration: fails for values that the application rejects.
    fn apply_cargo_configuration(&mut self) {
        let valid = matches!(self.config_value(CONTAINER_SIZE), 10 | 20 | 40)
            && self.config_value(PRESENCE_UPDATE_RATE) > 0
            && self.config_value(PRESENCE_SWEEPS) > 0;

        if !valid {
            self.detector_status |= CONFIG_APPLY_ERROR;
            return;
        }

        self.detector_status |= ALL_OK;
        self.configured = true;
    }

    /// Measures the fill level once. The closest reflector is the front of the cargo; with
    /// no reflector inside the container, the container is empty.
    fn measure_utilization(&mut self) {
        if !self.start_cargo_measurement(ACTIVATE_UTILIZATION, UTILIZATION_VALID) {
            return;
        }

        let length = self.config_value(CONTAINER_SIZE) / 10 * MM_PER_10_FT;
        let distance = self
            .scene
            .iter()
            .map(|reflector| reflector.distance_mm)
            .filter(|&distance| distance <= length)
            .min()
            .unwrap_or(length);
        let level = length - distance;

        self.result[1] = distance;
        self.result[2] = level;
        self.result[3] = level * 100 / length;
        self.result[0] |= UTILIZATION_VALID;
    }

    /// Runs one presence burst. The target scores are the largest scores of the burst.
    fn measure_cargo_presence(&mut self) {
        if !self.start_cargo_measurement(ACTIVATE_PRESENCE, PRESENCE_VALID) {
            return;
        }

        let (intra, inter) = self
            .presence
            .target
            .map_or((0, 0), |target| (target.intra_score, target.inter_score));
        let detected = intra > self.config_value(INTRA_THRESHOLD)
            || inter > self.config_value(INTER_THRESHOLD);

        self.result[4] = u32::from(detected);
        self.result[5] = inter;
        self.result[6] = intra;
        self.result[0] |= PRESENCE_VALID;
        self.presence.actual_frame_rate = self.config_value(PRESENCE_UPDATE_RATE);
    }

    /// Checks a measurement command and updates the header. Returns `false` if the
    /// measurement does not run: without a configuration (an application error), or if the
    /// register `activate` disables it (the `valid` bit clears).
    fn start_cargo_measurement(&mut self, activate: u16, valid: u32) -> bool {
        if !self.configured {
            self.detector_status |= APPLICATION_ERROR;
            return false;
        }

        let temperature = u32::from(self.temperature.cast_unsigned());
        self.result[0] = (self.result[0] & !(valid | 0xffff)) | temperature;
        if self.config_value(activate) == 0 {
            return false;
        }

        self.measure_counter = self.measure_counter.wrapping_add(1);
        true
    }
}

#[cfg(test)]
mod tests {
    use crate::tests::{read, write};
    use crate::{Presence, Reflector, Xm125Model};

    /// Reads the status until the busy bit (18) clears.
    fn wait(model: &mut Xm125Model) -> u32 {
        loop {
            let status = read(model, 0x0004, 1)[0];
            if status & 1 << 18 == 0 {
                return status;
            }
        }
    }

    /// Runs `command` and waits for it.
    fn run(model: &mut Xm125Model, command: u32) -> u32 {
        write(model, 0x0030, &[command]);
        wait(model)
    }

    #[test]
    fn identifies_and_uses_its_own_layout() {
        let mut model = Xm125Model::cargo();
        assert_eq!(read(&mut model, 0xffff, 1), vec![4]);
        assert_eq!(read(&mut model, 0x0010, 1), vec![20]);

        write(&mut model, 0x0004, &[1]);
        write(&mut model, 0x0100, &[1]);
        assert_eq!(read(&mut model, 0x0001, 1)[0], 0x10 | 0x04);
    }

    #[test]
    fn measures_the_fill_level() {
        let mut model = Xm125Model::cargo();
        model.set_scene(&[
            Reflector {
                distance_mm: 4500,
                strength_mdb: 0,
            },
            Reflector {
                distance_mm: 9000,
                strength_mdb: 0,
            },
        ]);
        assert_eq!(run(&mut model, 1), 0xff);
        assert_eq!(run(&mut model, 4), 0xff);

        let result = read(&mut model, 0x0020, 4);
        assert_eq!(result[0], 1 << 17 | 0x19, "valid, 25 °C");
        assert_eq!(result[1..], [4500, 1500, 25]);
    }

    #[test]
    fn presence_needs_activation() {
        let mut model = Xm125Model::cargo();
        model.set_presence(Some(Presence {
            distance_mm: 2000,
            intra_score: 500,
            inter_score: 1500,
        }));
        run(&mut model, 1);
        run(&mut model, 5);
        assert_eq!(read(&mut model, 0x0020, 1)[0] & 1 << 18, 0);

        write(&mut model, 0x0030, &[crate::RESET_MODULE_COMMAND]);
        write(&mut model, 0x0014, &[1]);
        run(&mut model, 1);
        run(&mut model, 5);
        let result = read(&mut model, 0x0020, 7);
        assert_ne!(result[0] & 1 << 18, 0);
        assert_eq!(result[4..], [1, 1500, 500]);
        assert_eq!(read(&mut model, 0x0003, 1), vec![12_000]);
    }

    #[test]
    fn measure_without_configuration_fails() {
        let mut model = Xm125Model::cargo();
        assert_eq!(run(&mut model, 4), 1 << 17);
        assert_eq!(run(&mut model, 4), 1 << 17, "blocked until a reset");
    }
}
