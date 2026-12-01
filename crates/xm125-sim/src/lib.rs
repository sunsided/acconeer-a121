//! # Acconeer XM125 I²C application model
//!
//! A register-level model of the XM125 I²C applications, for host tests of drivers on a
//! [`fake_bus::FakeI2c`] bus ([`FakeI2c`]). [`Xm125Model::new`] runs the distance detector,
//! [`Xm125Model::presence`] the presence detector, [`Xm125Model::breathing`] the breathing
//! reference application and [`Xm125Model::cargo`] the cargo example application.
//!
//! The model implements, following the XM125 I²C user guides of these applications:
//!
//! - the register protocol: 16-bit big-endian address, then 32-bit big-endian values, with
//!   the address incremented by one per four bytes; the address of a write stays selected
//!   for a following read;
//! - the protocol status flags: packet length, address, write-to-read-only and write
//!   errors;
//! - the configuration registers with their documented defaults, locked after a
//!   configuration was applied, until `RESET_MODULE`;
//! - the commands with a `busy` phase of a configurable number of status reads, and their
//!   effect on the detector status and the result registers.
//!
//! Distance measurements report the reflectors of a scene ([`Xm125Model::set_scene`]) that
//! lie in the configured interval, sorted as configured. The presence detector reports a
//! moving target ([`Xm125Model::set_presence`]) once per [`Xm125Model::run_frame`]. The
//! breathing application reports a breathing person ([`Xm125Model::set_breather`]) once per
//! [`Xm125Model::run_frame`]. The cargo application measures the closest reflector of the
//! scene as the cargo front, and the presence target in its presence burst.
//!
//! ## Not modelled
//!
//! Timing, the `WAKE_UP` and `MCU_INT` pins, low power modes, the debug UART, the
//! threshold methods (every reflector in the interval is a peak), and the presence filters
//! (the scores are the scores of the target), and the breathing analysis (the rate is the
//! rate of the breather).

mod breathing;
mod bus;
mod cargo;
mod presence;

use std::collections::BTreeMap;

pub use breathing::Breather;
pub use bus::FakeI2c;
pub use presence::Presence;
use xm125_registers::DEFAULT_DEVICE_ADDRESS;
use xm125_registers::common::{ApplicationId, RESET_MODULE_COMMAND};
use xm125_registers::distance::{Command, DetectorStatus, MAX_PEAKS, PeakSorting};

/// Protocol status bit: unexpected transfer.
pub const PROTOCOL_STATE_ERROR: u32 = 1 << 0;
/// Protocol status bit: a write was not 2 + 4·n bytes long.
pub const PACKET_LENGTH_ERROR: u32 = 1 << 1;
/// Protocol status bit: no register at the address.
pub const ADDRESS_ERROR: u32 = 1 << 2;
/// Protocol status bit: the register rejected the write.
pub const WRITE_FAILED: u32 = 1 << 3;
/// Protocol status bit: write to a read-only register.
pub const WRITE_TO_READ_ONLY: u32 = 1 << 4;

/// RSS version the model reports: 1.14.0.
pub const MODEL_VERSION: u32 = 0x0001_0e00;

/// Addresses of the read-only registers that all applications have.
const READ_ONLY: [u16; 4] = [0x0000, 0x0001, 0x0002, 0xffff];

/// Address of the result register, in all applications but the cargo example.
const RESULT_ADDRESS: u16 = 0x0010;

/// Where an application has its status, command and result registers.
#[derive(Debug, Copy, Clone)]
struct Layout {
    /// Address of the status register.
    status: u16,
    /// Address of the command register.
    command: u16,
    /// Address of the first result register.
    result: u16,
    /// The busy bit of the status register.
    busy: u32,
    /// The error bits of the status register. They block all commands but a reset.
    error_mask: u32,
}

/// Layout of the distance detector.
const DISTANCE_LAYOUT: Layout = Layout {
    status: 0x0003,
    command: 0x0100,
    result: RESULT_ADDRESS,
    busy: 1 << 31,
    error_mask: DetectorStatus::ERROR_MASK,
};

/// Layout of the presence detector and the breathing application.
const PRESENCE_LAYOUT: Layout = Layout {
    error_mask: xm125_registers::presence::DetectorStatus::ERROR_MASK,
    ..DISTANCE_LAYOUT
};

/// Number of distance result registers: result, then ten distances and ten strengths.
const DISTANCE_RESULT_COUNT: u16 = 1 + 2 * 10;

/// Configuration registers of the distance detector and their power-up defaults.
const CONFIG_DEFAULTS: [(u16, u32); 14] = [
    (0x0040, 250),     // start, mm
    (0x0041, 3000),    // end, mm
    (0x0042, 0),       // max step length
    (0x0043, 1),       // close range leakage cancellation
    (0x0044, 20800),   // signal quality
    (0x0045, 5),       // max profile
    (0x0046, 3),       // threshold method: CFAR
    (0x0047, 2),       // peak sorting: strongest
    (0x0048, 100),     // num frames recorded threshold
    (0x0049, 100_000), // fixed amplitude threshold
    (0x004a, 500),     // threshold sensitivity
    (0x004b, 1),       // reflector shape: generic
    (0x004c, 0),       // fixed strength threshold
    (0x0080, 0),       // measure on wakeup
];

/// A reflector in the simulated scene.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Reflector {
    /// Distance in millimeters.
    pub distance_mm: u32,
    /// Strength in milli-dB.
    pub strength_mdb: i32,
}

/// Where the model is in a transaction.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum Phase {
    /// No transaction, or a read.
    Idle,
    /// A write: number of bytes received so far.
    Write(usize),
}

/// The register-level model of one XM125 I²C application.
#[derive(Debug, Clone)]
pub struct Xm125Model {
    /// The application, and so the register map.
    application: ApplicationId,
    /// I²C address.
    address: u8,
    /// The selected register address.
    pointer: u16,
    /// State of the current transfer.
    phase: Phase,
    /// High address byte of a write in progress.
    address_high: u8,
    /// Data bytes of a register write in progress.
    data: [u8; 4],
    /// Bytes of the current read register already sent.
    read_index: usize,
    /// The protocol status register.
    protocol_status: u32,
    /// The detector status register, without the busy bit.
    detector_status: u32,
    /// Number of measurements.
    measure_counter: u32,
    /// Configuration registers.
    config: BTreeMap<u16, u32>,
    /// The configuration was applied and is locked.
    configured: bool,
    /// Result registers from `0x0010`. Distance: result, then ten distances and ten
    /// strengths. Presence: result, distance, intra score and inter score.
    result: [u32; 1 + 2 * MAX_PEAKS],
    /// The command that runs, and the status reads until it ends.
    pending: Option<(u32, u32)>,
    /// Status reads a command stays busy.
    busy_polls: u32,
    /// The simulated reflectors.
    scene: Vec<Reflector>,
    /// The next measurement reports `calibration_needed`.
    calibration_needed: bool,
    /// Sensor temperature in degrees Celsius.
    temperature: i16,
    /// State of the presence detector, also the presence target of the cargo application.
    presence: presence::State,
    /// State of the breathing application.
    breathing: breathing::State,
}

impl Default for Xm125Model {
    fn default() -> Self {
        Self::new()
    }
}

impl Xm125Model {
    /// Creates a distance detector model at the default address 0x52, freshly powered on.
    #[must_use]
    pub fn new() -> Self {
        Self::with_application(ApplicationId::DistanceDetector)
    }

    /// Creates a presence detector model at the default address 0x52, freshly powered on.
    #[must_use]
    pub fn presence() -> Self {
        Self::with_application(ApplicationId::PresenceDetector)
    }

    /// Creates a breathing reference application model at the default address 0x52,
    /// freshly powered on.
    #[must_use]
    pub fn breathing() -> Self {
        Self::with_application(ApplicationId::RefAppBreathing)
    }

    /// Creates a cargo example application model at the default address 0x52, freshly
    /// powered on.
    #[must_use]
    pub fn cargo() -> Self {
        Self::with_application(ApplicationId::ExampleCargo)
    }

    /// Creates a model of `application`, freshly powered on. The door open detection gets
    /// the distance detector behavior.
    fn with_application(application: ApplicationId) -> Self {
        let defaults: &[(u16, u32)] = match application {
            ApplicationId::PresenceDetector => &presence::CONFIG_DEFAULTS,
            ApplicationId::RefAppBreathing => &breathing::CONFIG_DEFAULTS,
            ApplicationId::ExampleCargo => &cargo::CONFIG_DEFAULTS,
            _ => &CONFIG_DEFAULTS,
        };

        Self {
            application,
            address: DEFAULT_DEVICE_ADDRESS,
            pointer: 0,
            phase: Phase::Idle,
            address_high: 0,
            data: [0; 4],
            read_index: 0,
            protocol_status: 0,
            detector_status: 0,
            measure_counter: 0,
            config: defaults.iter().copied().collect(),
            configured: false,
            result: [0; 1 + 2 * MAX_PEAKS],
            pending: None,
            busy_polls: 2,
            scene: Vec::new(),
            calibration_needed: false,
            temperature: 25,
            presence: presence::State::default(),
            breathing: breathing::State::default(),
        }
    }

    /// Returns where the application has its status, command and result registers.
    fn layout(&self) -> Layout {
        match self.application {
            ApplicationId::PresenceDetector | ApplicationId::RefAppBreathing => PRESENCE_LAYOUT,
            ApplicationId::ExampleCargo => cargo::LAYOUT,
            _ => DISTANCE_LAYOUT,
        }
    }

    /// Returns the I²C address.
    #[must_use]
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Sets the reflectors that measurements report.
    pub fn set_scene(&mut self, scene: &[Reflector]) {
        self.scene = scene.to_vec();
    }

    /// Sets how many status reads a command stays busy.
    pub fn set_busy_polls(&mut self, polls: u32) {
        self.busy_polls = polls;
    }

    /// Makes the next measurements report `calibration_needed` until a recalibration.
    pub fn require_calibration(&mut self) {
        self.calibration_needed = true;
    }

    /// Sets the sensor temperature in degrees Celsius.
    pub fn set_temperature(&mut self, temperature: i16) {
        self.temperature = temperature;
    }

    /// Returns the value a read of `address` returns, without side effects.
    #[must_use]
    pub fn peek(&self, address: u16) -> Option<u32> {
        match address {
            0x0000 => Some(MODEL_VERSION),
            0x0001 => Some(self.protocol_status),
            0x0002 => Some(self.measure_counter),
            a if a == self.layout().status => Some(self.status_value()),
            0xffff => Some(self.application as u32),
            a if self.is_result(a) => self.result_value(a),
            a => self.config.get(&a).copied(),
        }
    }

    /// Returns `true` if `address` is a read-only result register of the application.
    fn is_result(&self, address: u16) -> bool {
        match self.application {
            ApplicationId::PresenceDetector => presence::is_result(address),
            ApplicationId::RefAppBreathing => breathing::is_result(address),
            ApplicationId::ExampleCargo => cargo::is_result(address),
            _ => (RESULT_ADDRESS..RESULT_ADDRESS + DISTANCE_RESULT_COUNT).contains(&address),
        }
    }

    /// Returns the value of a result register.
    fn result_value(&self, address: u16) -> Option<u32> {
        let actual_rate = match self.application {
            ApplicationId::PresenceDetector => Some(presence::ACTUAL_FRAME_RATE_ADDRESS),
            ApplicationId::ExampleCargo => Some(cargo::ACTUAL_UPDATE_RATE_ADDRESS),
            _ => None,
        };

        if actual_rate == Some(address) {
            return Some(self.presence.actual_frame_rate);
        }

        let index = address.checked_sub(self.layout().result)?;
        self.result.get(usize::from(index)).copied()
    }

    /// Returns the detector status with the busy bit.
    fn status_value(&self) -> u32 {
        let busy = if self.pending.is_some() {
            self.layout().busy
        } else {
            0
        };

        self.detector_status | busy
    }

    /// Handles a start condition. Always acknowledges.
    pub fn i2c_start(&mut self, is_read: bool) -> bool {
        self.phase = if is_read {
            Phase::Idle
        } else {
            Phase::Write(0)
        };
        self.read_index = 0;
        true
    }

    /// Receives one byte of a write.
    pub fn i2c_write(&mut self, byte: u8) -> bool {
        let Phase::Write(count) = self.phase else {
            self.protocol_status |= PROTOCOL_STATE_ERROR;
            return false;
        };

        match count {
            0 => self.address_high = byte,
            1 => self.pointer = u16::from_be_bytes([self.address_high, byte]),
            n => {
                self.data[(n - 2) % 4] = byte;
                if (n - 2) % 4 == 3 {
                    self.write_register(self.pointer, u32::from_be_bytes(self.data));
                    self.pointer = self.pointer.wrapping_add(1);
                }
            }
        }

        self.phase = Phase::Write(count + 1);
        true
    }

    /// Sends one byte of a read. Reading the status register advances a busy command.
    pub fn i2c_read(&mut self) -> u8 {
        if self.read_index == 0 && self.pointer == self.layout().status {
            self.advance_command();
        }

        let value = self.read_value(self.pointer);
        let byte = value.to_be_bytes()[self.read_index];
        self.read_index += 1;
        if self.read_index == 4 {
            self.read_index = 0;
            self.register_read(self.pointer);
            self.pointer = self.pointer.wrapping_add(1);
        }

        byte
    }

    /// Handles the stop condition: checks the length of a write.
    pub fn i2c_stop(&mut self) {
        if let Phase::Write(count) = self.phase
            && count != 2
            && (count < 2 || (count - 2) % 4 != 0)
        {
            self.protocol_status |= PACKET_LENGTH_ERROR;
        }

        self.phase = Phase::Idle;
    }

    /// Returns the value of a register for a read, and flags unknown addresses.
    fn read_value(&mut self, address: u16) -> u32 {
        if address == self.layout().command {
            return 0;
        }

        self.peek(address).unwrap_or_else(|| {
            self.protocol_status |= ADDRESS_ERROR;
            0
        })
    }

    /// Applies the side effect of a complete read of a register.
    fn register_read(&mut self, address: u16) {
        let has_sticky_flag = matches!(
            self.application,
            ApplicationId::PresenceDetector | ApplicationId::RefAppBreathing
        );

        // Both applications keep the sticky flag in bit 1 of the first result register.
        if has_sticky_flag && address == RESULT_ADDRESS {
            self.clear_sticky();
        }
    }

    /// Writes one register.
    fn write_register(&mut self, address: u16, value: u32) {
        let layout = self.layout();
        if READ_ONLY.contains(&address) || address == layout.status || self.is_result(address) {
            self.protocol_status |= WRITE_TO_READ_ONLY;
            return;
        }

        if address == layout.command {
            self.start_command(value);
            return;
        }

        if !self.config.contains_key(&address) {
            self.protocol_status |= ADDRESS_ERROR;
            return;
        }

        if self.configured {
            self.protocol_status |= WRITE_FAILED;
            return;
        }

        self.config.insert(address, value);
    }

    /// Starts a command. Commands during a busy phase or after a detector error fail.
    fn start_command(&mut self, command: u32) {
        let blocked = self.pending.is_some()
            || (self.detector_status & self.layout().error_mask != 0
                && command != RESET_MODULE_COMMAND);

        if blocked || !self.is_command(command) {
            self.protocol_status |= WRITE_FAILED;
            return;
        }

        if command == RESET_MODULE_COMMAND {
            *self = Self {
                scene: core::mem::take(&mut self.scene),
                busy_polls: self.busy_polls,
                temperature: self.temperature,
                presence: self.presence.after_restart(),
                breathing: self.breathing.after_restart(),
                ..Self::with_application(self.application)
            };
            return;
        }

        self.pending = Some((command, self.busy_polls));
    }

    /// Counts one status read of a busy command and runs it when the count ends.
    fn advance_command(&mut self) {
        let Some((command, polls)) = self.pending else {
            return;
        };

        if polls > 0 {
            self.pending = Some((command, polls - 1));
            return;
        }

        self.pending = None;
        match self.application {
            ApplicationId::PresenceDetector => self.run_presence_command(command),
            ApplicationId::RefAppBreathing => self.run_breathing_command(command),
            ApplicationId::ExampleCargo => self.run_cargo_command(command),
            _ => self.run_distance_command(command),
        }
    }

    /// Runs a distance detector command after its busy phase.
    fn run_distance_command(&mut self, command: u32) {
        match Command::try_from(command) {
            Ok(Command::ApplyConfigAndCalibrate) => {
                self.apply_configuration();
                self.calibrate();
            }
            Ok(Command::ApplyConfiguration) => self.apply_configuration(),
            Ok(Command::Calibrate | Command::Recalibrate) => self.calibrate(),
            Ok(Command::MeasureDistance) => self.measure(),
            _ => {}
        }
    }

    /// Returns `true` if `command` is a command of the application.
    fn is_command(&self, command: u32) -> bool {
        match self.application {
            ApplicationId::PresenceDetector => presence::is_command(command),
            ApplicationId::RefAppBreathing => breathing::is_command(command),
            ApplicationId::ExampleCargo => cargo::is_command(command),
            _ => Command::try_from(command).is_ok(),
        }
    }

    /// Applies the configuration: fails for an empty interval.
    fn apply_configuration(&mut self) {
        let (start, end) = (self.config[&0x0040], self.config[&0x0041]);
        if start >= end {
            self.detector_status |= 1 << 23; // CONFIG_APPLY_ERROR
            return;
        }

        self.detector_status |= 0x00ff; // register, create, buffer and apply OK
        self.configured = true;
    }

    /// Calibrates: needs an applied configuration.
    fn calibrate(&mut self) {
        if !self.configured {
            self.detector_status |= 1 << 24; // SENSOR_CALIBRATE_ERROR
            return;
        }

        self.detector_status |= 0x0300; // sensor and detector calibrate OK
        self.calibration_needed = false;
    }

    /// Measures: reports the reflectors in the interval.
    fn measure(&mut self) {
        self.result = [0; 1 + 2 * MAX_PEAKS];
        let calibrated =
            self.detector_status & DetectorStatus::ALL_OK_MASK == DetectorStatus::ALL_OK_MASK;
        let mut flags = u32::from(self.temperature.cast_unsigned()) << 16;
        if self.calibration_needed {
            flags |= 1 << 9;
        }

        if !calibrated {
            self.result[0] = flags | 1 << 10; // MEASURE_DISTANCE_ERROR
            return;
        }

        let peaks = self.visible_peaks();
        for (index, peak) in peaks.iter().enumerate() {
            self.result[1 + index] = peak.distance_mm;
            self.result[1 + MAX_PEAKS + index] = peak.strength_mdb.cast_unsigned();
        }

        let count = u32::try_from(peaks.len()).expect("at most 10 peaks");
        self.result[0] = flags | count;
        self.measure_counter = self.measure_counter.wrapping_add(1);
    }

    /// Returns the reflectors in the interval, sorted and limited to ten.
    fn visible_peaks(&self) -> Vec<Reflector> {
        let (start, end) = (self.config[&0x0040], self.config[&0x0041]);
        let mut peaks: Vec<Reflector> = self
            .scene
            .iter()
            .copied()
            .filter(|r| (start..=end).contains(&r.distance_mm))
            .collect();

        if self.config[&0x0047] == PeakSorting::Closest as u32 {
            peaks.sort_by_key(|r| r.distance_mm);
        } else {
            peaks.sort_by_key(|r| core::cmp::Reverse(r.strength_mdb));
        }

        peaks.truncate(MAX_PEAKS);
        peaks
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes `values` from `address` in one transaction.
    pub(crate) fn write(model: &mut Xm125Model, address: u16, values: &[u32]) {
        model.i2c_start(false);
        for byte in address.to_be_bytes() {
            model.i2c_write(byte);
        }
        for value in values {
            for byte in value.to_be_bytes() {
                model.i2c_write(byte);
            }
        }
        model.i2c_stop();
    }

    /// Reads `count` registers from `address`.
    pub(crate) fn read(model: &mut Xm125Model, address: u16, count: usize) -> Vec<u32> {
        write(model, address, &[]);
        model.i2c_start(true);
        let values = (0..count)
            .map(|_| u32::from_be_bytes(core::array::from_fn(|_| model.i2c_read())))
            .collect();
        model.i2c_stop();
        values
    }

    /// Reads the status until the busy bit clears.
    pub(crate) fn wait(model: &mut Xm125Model) -> u32 {
        loop {
            let status = read(model, 0x0003, 1)[0];
            if status & 1 << 31 == 0 {
                return status;
            }
        }
    }

    #[test]
    fn identifies_and_has_defaults() {
        let mut model = Xm125Model::new();
        assert_eq!(read(&mut model, 0xffff, 1), vec![1]);
        assert_eq!(read(&mut model, 0x0040, 2), vec![250, 3000]);
    }

    #[test]
    fn full_measurement_cycle() {
        let mut model = Xm125Model::new();
        model.set_scene(&[
            Reflector {
                distance_mm: 800,
                strength_mdb: -5000,
            },
            Reflector {
                distance_mm: 400,
                strength_mdb: 2000,
            },
            Reflector {
                distance_mm: 5000,
                strength_mdb: 9000,
            },
        ]);

        write(&mut model, 0x0040, &[300, 2000]);
        write(&mut model, 0x0100, &[1]);
        assert_eq!(wait(&mut model), DetectorStatus::ALL_OK_MASK);

        write(&mut model, 0x0100, &[2]);
        wait(&mut model);
        let result = read(&mut model, 0x0010, 21);
        assert_eq!(result[0] & 0xf, 2);
        assert_eq!((result[1], result[2]), (400, 800));
        assert_eq!(result[11].cast_signed(), 2000);
        assert_eq!(read(&mut model, 0x0002, 1), vec![1]);
    }

    #[test]
    fn protocol_errors() {
        let mut model = Xm125Model::new();
        write(&mut model, 0x0003, &[1]);
        write(&mut model, 0x0040, &[]);
        model.i2c_start(false);
        model.i2c_write(0);
        model.i2c_write(0x40);
        model.i2c_write(1);
        model.i2c_stop();

        let status = read(&mut model, 0x0001, 1)[0];
        assert_eq!(status, WRITE_TO_READ_ONLY | PACKET_LENGTH_ERROR);
    }

    #[test]
    fn config_locks_until_reset() {
        let mut model = Xm125Model::new();
        write(&mut model, 0x0100, &[1]);
        wait(&mut model);
        write(&mut model, 0x0040, &[100]);
        assert_eq!(read(&mut model, 0x0001, 1)[0], WRITE_FAILED);

        write(&mut model, 0x0100, &[RESET_MODULE_COMMAND]);
        assert_eq!(read(&mut model, 0x0001, 1)[0], 0);
        write(&mut model, 0x0040, &[100]);
        assert_eq!(read(&mut model, 0x0040, 1), vec![100]);
    }
}
