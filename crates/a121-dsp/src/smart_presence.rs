//! Smart presence: presence per distance zone, with a low power wake up config.
//!
//! Port of `acconeer.exptool.a121.algo.smart_presence` (Clear BSD, Copyright Acconeer
//! AB).
//!
//! The range of the presence detector is split into zones. A zone has fast (intra) or
//! slow (inter) presence when a point in it has a depthwise score above the threshold.
//!
//! In the wake up mode, the app measures with a low power wake up config until enough
//! zones had presence in the last 2 seconds. Then it switches to the nominal config, and
//! back when the presence is gone. The app does not talk to a sensor: a result says when
//! the caller must measure with the other config, and [`App::sensor_config`] gives it.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> WakeUp: wake up mode
//!     [*] --> Nominal: no wake up mode
//!     WakeUp --> Nominal: enough zones with presence
//!     Nominal --> Nominal: switch delay
//!     Nominal --> WakeUp: no presence
//! ```

use a121::{Frame, SensorConfig};

use crate::algo::{linspace, trunc_to_i64};
use crate::prelude::*;
use crate::presence::{
    DetectorConfig, DetectorMetadata, Presence, PresenceDetectorError, PresenceResult,
};

/// Time that a zone detection counts for the wake up, in seconds.
const WAKE_UP_HOLD_S: f64 = 2.0;

/// A presence detector config with zones.
///
/// The default is the default of the Acconeer presence detector with 7 zones.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ZoneConfig {
    /// The presence detector config.
    pub detector: DetectorConfig,
    /// Largest number of zones. Must be 1 or more. The app uses at most one zone per
    /// point.
    pub num_zones: usize,
}

impl Default for ZoneConfig {
    fn default() -> Self {
        Self {
            detector: DetectorConfig::default(),
            num_zones: 7,
        }
    }
}

/// The wake up config: a zone config and the zones needed to wake up.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct WakeUpConfig {
    /// The zone config of the wake up measurement.
    pub zones: ZoneConfig,
    /// Number of zones with presence that switch to the nominal config. Must be 1 to
    /// `num_zones`.
    pub num_zones_for_wake_up: usize,
}

impl Default for WakeUpConfig {
    fn default() -> Self {
        Self {
            zones: ZoneConfig::default(),
            num_zones_for_wake_up: 1,
        }
    }
}

/// Configuration of the smart presence application.
///
/// The default is the default of the Acconeer smart presence reference application. Its
/// setting to draw all detected zones is a GUI setting and not here.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Config that keeps the presence.
    pub nominal: ZoneConfig,
    /// Config of the wake up mode.
    pub wake_up: WakeUpConfig,
    /// Starts with the wake up config and switches between the two configs. Without it,
    /// the app always uses the nominal config.
    pub wake_up_mode: bool,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            nominal: ZoneConfig::default(),
            wake_up: WakeUpConfig::default(),
            wake_up_mode: true,
        }
    }
}

/// Returns the detector config shared by the presets, with a range, a frame rate and
/// thresholds.
fn preset_detector(
    (start_m, end_m): (f64, f64),
    frame_rate: f32,
    (intra_threshold, inter_threshold): (f32, f32),
) -> DetectorConfig {
    DetectorConfig {
        start_m,
        end_m,
        frame_rate,
        automatic_subsweeps: true,
        intra_detection_threshold: intra_threshold,
        inter_detection_threshold: inter_threshold,
        ..DetectorConfig::default()
    }
}

/// Returns a wake up config with `num_zones` zones.
fn wake_up(
    detector: DetectorConfig,
    num_zones: usize,
    num_zones_for_wake_up: usize,
) -> WakeUpConfig {
    WakeUpConfig {
        zones: ZoneConfig {
            detector,
            num_zones,
        },
        num_zones_for_wake_up,
    }
}

impl AppConfig {
    /// Returns the preset for short ranges: wake up at 0.5 m to 1 m, nominal 0.06 m to
    /// 1 m with 5 zones.
    #[must_use]
    pub fn short_range() -> Self {
        let common = DetectorConfig {
            signal_quality: 30.0,
            hwaas: 16,
            inter_frame_fast_cutoff_hz: 5.0,
            ..DetectorConfig::default()
        };

        Self {
            wake_up: wake_up(
                with_common(preset_detector((0.5, 1.0), 2.0, (1.5, 1.0)), &common),
                1,
                1,
            ),
            nominal: ZoneConfig {
                detector: with_common(preset_detector((0.06, 1.0), 10.0, (1.4, 1.0)), &common),
                num_zones: 5,
            },
            wake_up_mode: true,
        }
    }

    /// Returns the preset for medium ranges: wake up at 1.5 m to 2.5 m, nominal 0.3 m
    /// to 2.5 m with 6 zones.
    #[must_use]
    pub fn medium_range() -> Self {
        let common = DetectorConfig {
            signal_quality: 20.0,
            ..DetectorConfig::default()
        };

        Self {
            wake_up: wake_up(
                with_common(preset_detector((1.5, 2.5), 2.0, (1.5, 1.0)), &common),
                1,
                1,
            ),
            nominal: ZoneConfig {
                detector: with_common(preset_detector((0.3, 2.5), 12.0, (1.3, 1.0)), &common),
                num_zones: 6,
            },
            wake_up_mode: true,
        }
    }

    /// Returns the preset for long ranges: wake up at 3 m to 5 m with 5 zones, nominal
    /// 2 m to 5 m with 5 zones.
    #[must_use]
    pub fn long_range() -> Self {
        let common = DetectorConfig {
            sweeps_per_frame: 32,
            signal_quality: 10.0,
            hwaas: 48,
            ..DetectorConfig::default()
        };

        Self {
            wake_up: wake_up(
                with_common(preset_detector((3.0, 5.0), 2.0, (1.4, 1.0)), &common),
                5,
                2,
            ),
            nominal: ZoneConfig {
                detector: with_common(preset_detector((2.0, 5.0), 12.0, (1.2, 0.8)), &common),
                num_zones: 5,
            },
            wake_up_mode: true,
        }
    }

    /// Returns the preset for a sensor in the ceiling: wake up at 2 m to 3.5 m, nominal
    /// 1.5 m to 3.5 m with 1 zone.
    #[must_use]
    pub fn ceiling() -> Self {
        let common = DetectorConfig {
            signal_quality: 13.0,
            ..DetectorConfig::default()
        };

        Self {
            wake_up: wake_up(
                DetectorConfig {
                    sweeps_per_frame: 24,
                    hwaas: 32,
                    intra_output_time_const_s: 0.25,
                    inter_output_time_const_s: 0.5,
                    ..with_common(preset_detector((2.0, 3.5), 4.0, (1.5, 1.0)), &common)
                },
                1,
                1,
            ),
            nominal: ZoneConfig {
                detector: DetectorConfig {
                    sweeps_per_frame: 18,
                    hwaas: 18,
                    ..with_common(preset_detector((1.5, 3.5), 12.0, (1.2, 0.8)), &common)
                },
                num_zones: 1,
            },
            wake_up_mode: true,
        }
    }

    /// Returns the preset for low power: wake up with profile 5 at 0.7 Hz, nominal at
    /// 5 Hz, both 0.38 m to 0.67 m with 1 zone.
    #[must_use]
    pub fn low_power() -> Self {
        Self {
            wake_up: wake_up(DetectorConfig::low_power(), 1, 1),
            nominal: ZoneConfig {
                detector: DetectorConfig {
                    signal_quality: 20.0,
                    hwaas: 8,
                    inter_frame_fast_cutoff_hz: 5.0,
                    ..preset_detector((0.38, 0.67), 5.0, (1.4, 1.0))
                },
                num_zones: 1,
            },
            wake_up_mode: true,
        }
    }

    /// Checks both configs.
    ///
    /// # Errors
    ///
    /// Returns [`PresenceDetectorError::Zones`] for 0 zones or more zones for the wake
    /// up than wake up zones, and the errors of [`DetectorConfig::validate`].
    pub fn validate(&self) -> Result<(), PresenceDetectorError> {
        let wake_up = &self.wake_up;

        if self.nominal.num_zones == 0
            || wake_up.zones.num_zones == 0
            || wake_up.num_zones_for_wake_up > wake_up.zones.num_zones
        {
            return Err(PresenceDetectorError::Zones);
        }

        self.nominal.detector.validate()?;

        if self.wake_up_mode {
            wake_up.zones.detector.validate()?;
        }

        Ok(())
    }
}

/// Returns `config` with the signal quality, sweeps per frame, HWAAS and fast cutoff of
/// `common`.
fn with_common(config: DetectorConfig, common: &DetectorConfig) -> DetectorConfig {
    DetectorConfig {
        signal_quality: common.signal_quality,
        sweeps_per_frame: common.sweeps_per_frame,
        hwaas: common.hwaas,
        inter_frame_fast_cutoff_hz: common.inter_frame_fast_cutoff_hz,
        ..config
    }
}

/// The config that the app measures with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Mode {
    /// The low power wake up config.
    WakeUp,
    /// The nominal config.
    Nominal,
}

/// Zone detections of one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ZoneResult {
    /// Upper limit of each zone, in meters.
    pub zone_limits: Vec<f64>,
    /// Zone of the largest score: the intra zone if known, else the inter zone. `None`
    /// without presence.
    pub max_presence_zone: Option<usize>,
    /// Per zone: 1 with fast or slow presence, else 0.
    pub total_zone_detections: Vec<u8>,
    /// Per zone: 1 with slow presence, else 0.
    pub inter_zone_detections: Vec<u8>,
    /// Zone of the largest inter score. `None` without slow presence.
    pub max_inter_zone: Option<usize>,
    /// Per zone: 1 with fast presence, else 0.
    pub intra_zone_detections: Vec<u8>,
    /// Zone of the largest intra score. `None` without fast presence.
    pub max_intra_zone: Option<usize>,
}

/// The zone processor: zone detections from the depthwise presence scores.
#[derive(Debug, Clone)]
pub struct ZoneProcessor {
    /// Distance of each point, evenly spaced from the first to the last point, in
    /// meters.
    distances: Vec<f64>,
    /// Upper limit of each zone, in meters.
    zone_limits: Vec<f64>,
    /// Enables the slow presence zones.
    inter_enable: bool,
    /// Inter score above which a point has presence.
    inter_threshold: f32,
    /// Enables the fast presence zones.
    intra_enable: bool,
    /// Intra score above which a point has presence.
    intra_threshold: f32,
    /// Slow presence per zone.
    inter_zones: Vec<u8>,
    /// Zone of the largest inter score.
    max_inter_zone: Option<usize>,
    /// Fast presence per zone.
    intra_zones: Vec<u8>,
    /// Zone of the largest intra score.
    max_intra_zone: Option<usize>,
}

impl ZoneProcessor {
    /// Creates a zone processor for a detector config and the measured range.
    ///
    /// The app uses at most one zone per point.
    #[must_use]
    pub fn new(detector: &DetectorConfig, metadata: &DetectorMetadata, num_zones: usize) -> Self {
        let num_points = metadata.num_points;
        let num_zones = num_zones.min(num_points);
        let distances: Vec<f64> = linspace(metadata.start_m, metadata.end_m, num_points).collect();
        let zone_limits = zone_limits(&distances, num_zones);

        Self {
            distances,
            inter_enable: detector.inter_enable,
            inter_threshold: detector.inter_detection_threshold,
            intra_enable: detector.intra_enable,
            intra_threshold: detector.intra_detection_threshold,
            inter_zones: vec![0; zone_limits.len()],
            max_inter_zone: None,
            intra_zones: vec![0; zone_limits.len()],
            max_intra_zone: None,
            zone_limits,
        }
    }

    /// Returns the number of zones.
    #[must_use]
    pub fn num_zones(&self) -> usize {
        self.zone_limits.len()
    }

    /// Processes the presence result of one frame.
    pub fn process(&mut self, result: &PresenceResult) -> ZoneResult {
        let zeros = vec![0; self.num_zones()];

        if !result.presence_detected {
            self.inter_zones.clone_from(&zeros);
            self.intra_zones.clone_from(&zeros);
            self.max_inter_zone = None;
            self.max_intra_zone = None;

            return self.result(None, zeros);
        }

        if self.inter_enable {
            (self.inter_zones, self.max_inter_zone) = self.update(
                result.inter_presence_score,
                &result.inter,
                self.inter_threshold,
                self.max_inter_zone,
            );
        }

        if self.intra_enable {
            (self.intra_zones, self.max_intra_zone) = self.update(
                result.intra_presence_score,
                &result.intra,
                self.intra_threshold,
                self.max_intra_zone,
            );
        }

        let total = self
            .inter_zones
            .iter()
            .zip(&self.intra_zones)
            .map(|(a, b)| *a.max(b))
            .collect();

        self.result(self.max_intra_zone.or(self.max_inter_zone), total)
    }

    /// Returns the zones and the zone of the largest score of one detection type.
    ///
    /// Without a zone above the threshold, the previous largest zone keeps the
    /// presence. Without a previous zone, all zones get it: the Python tool indexes
    /// with `None`, which selects the whole array.
    fn update(
        &self,
        score: f32,
        depthwise: &[f32],
        threshold: f32,
        previous_max: Option<usize>,
    ) -> (Vec<u8>, Option<usize>) {
        if score <= threshold {
            return (vec![0; self.num_zones()], None);
        }

        let mut zones = self.zone_detections(depthwise, threshold);

        if zones.contains(&1) {
            return (zones, Some(self.max_presence_zone(depthwise)));
        }

        match previous_max.and_then(|zone| zones.get_mut(zone)) {
            Some(zone) => *zone = 1,
            None => zones.fill(1),
        }

        (zones, previous_max)
    }

    /// Returns per zone whether its first points before the first score above the
    /// threshold have presence, as the Python tool scans them.
    fn zone_detections(&self, depthwise: &[f32], threshold: f32) -> Vec<u8> {
        let mut zones = vec![0; self.num_zones()];
        let mut detected = false;
        let mut limit = 0;

        for (&distance, &score) in self.distances.iter().zip(depthwise) {
            if self.zone_limits.get(limit).is_some_and(|&l| distance > l) {
                limit += 1;
                detected = false;
            }

            if !detected && let Some(zone) = zones.get_mut(limit) {
                detected = score > threshold;
                *zone = u8::from(detected);
            }
        }

        zones
    }

    /// Returns the zone of the point with the largest score.
    fn max_presence_zone(&self, depthwise: &[f32]) -> usize {
        let index = argmax(depthwise);
        let distance = self.distances.get(index).copied().unwrap_or_default();
        let mut zone = 0;

        while zone + 1 < self.num_zones() && distance > self.zone_limits[zone] {
            zone += 1;
        }

        zone
    }

    /// Builds the result.
    fn result(&self, max_presence_zone: Option<usize>, total: Vec<u8>) -> ZoneResult {
        ZoneResult {
            zone_limits: self.zone_limits.clone(),
            max_presence_zone,
            total_zone_detections: total,
            inter_zone_detections: self.inter_zones.clone(),
            max_inter_zone: self.max_inter_zone,
            intra_zone_detections: self.intra_zones.clone(),
            max_intra_zone: self.max_intra_zone,
        }
    }
}

/// Returns the upper limit of each zone: evenly spaced over the distances, or the
/// distances themselves with one zone per point.
fn zone_limits(distances: &[f64], num_zones: usize) -> Vec<f64> {
    match (distances.first(), distances.last()) {
        (Some(&first), Some(&last)) if num_zones < distances.len() => {
            linspace(first, last, num_zones + 1).skip(1).collect()
        }
        _ => distances.to_vec(),
    }
}

/// Returns the index of the first largest value, as `numpy.argmax`. 0 if empty.
fn argmax(values: &[f32]) -> usize {
    values
        .iter()
        .enumerate()
        .fold((0, f32::NEG_INFINITY), |best, (i, &v)| {
            if v > best.1 { (i, v) } else { best }
        })
        .0
}

/// Output of the application for one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppResult {
    /// The zone detections.
    pub zones: ZoneResult,
    /// The presence detector has presence.
    pub presence_detected: bool,
    /// Smoothed slow motion score.
    pub inter_presence_score: f32,
    /// Smoothed fast motion score.
    pub intra_presence_score: f32,
    /// The config of the frame.
    pub used_config: Mode,
    /// Per wake up zone: frames that its last detection still counts for. `None` without
    /// the wake up mode.
    pub wake_up_detections: Option<Vec<u32>>,
    /// The frame is in the switch delay after a switch to the nominal config.
    pub switch_delay: bool,
    /// The config to measure from the next frame on. `None` keeps the config. Get the
    /// sensor config from [`App::sensor_config`].
    pub switch_to: Option<Mode>,
}

/// The parts of one config: sensor config, presence detector and zone processor.
#[derive(Debug, Clone)]
struct ModeSetup {
    /// The zone config.
    config: ZoneConfig,
    /// Sensor config of the measurement.
    sensor_config: SensorConfig,
    /// Measured range.
    metadata: DetectorMetadata,
}

impl ModeSetup {
    /// Translates a zone config.
    fn new(config: ZoneConfig, base_step_length_m: f64) -> Result<Self, PresenceDetectorError> {
        let sensor_config = config.detector.sensor_config()?;

        Ok(Self {
            metadata: DetectorMetadata::new(&sensor_config, base_step_length_m),
            sensor_config,
            config,
        })
    }

    /// Returns a new presence detector and zone processor for this config.
    fn start(&self, base_step_length_m: f64) -> Result<Running, PresenceDetectorError> {
        Ok(Running {
            presence: self.config.detector.presence(base_step_length_m)?,
            zones: ZoneProcessor::new(&self.config.detector, &self.metadata, self.config.num_zones),
        })
    }
}

/// The detector and processor of the current config.
#[derive(Debug, Clone)]
struct Running {
    /// The presence detector.
    presence: Presence,
    /// The zone processor.
    zones: ZoneProcessor,
}

/// The smart presence application.
///
/// Measure with [`App::sensor_config`] and feed every frame to [`App::process`]. When a
/// result has [`AppResult::switch_to`], measure the next frames with the new
/// [`App::sensor_config`].
#[derive(Debug, Clone)]
pub struct App {
    /// Distance between base points, in meters.
    base_step_length_m: f64,
    /// The nominal config.
    nominal: ModeSetup,
    /// The wake up config, with the zones needed for the wake up. `None` without the
    /// wake up mode.
    wake_up: Option<(ModeSetup, usize)>,
    /// The config that the app measures with.
    mode: Mode,
    /// Detector and processor of the current config. A switch starts new ones.
    running: Running,
    /// Per wake up zone: frames that its last detection still counts for.
    wake_up_detections: Option<Vec<u32>>,
    /// Frames that a zone detection counts for the wake up: 2 s of wake up frames.
    max_zone_time_n: u32,
    /// Frames of the switch delay: the settle time of the nominal filters, in frames.
    max_switch_delay_n: f64,
    /// Frames since the switch to the nominal config, 0 outside the switch delay.
    delay_count: u32,
}

impl App {
    /// Creates the application.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`].
    pub fn new(config: &AppConfig, base_step_length_m: f64) -> Result<Self, PresenceDetectorError> {
        config.validate()?;

        let nominal = ModeSetup::new(config.nominal, base_step_length_m)?;
        let wake_up = if config.wake_up_mode {
            let setup = ModeSetup::new(config.wake_up.zones, base_step_length_m)?;
            let zones = config
                .wake_up
                .zones
                .num_zones
                .min(setup.metadata.num_points);
            Some((setup, config.wake_up.num_zones_for_wake_up.min(zones)))
        } else {
            None
        };
        let (mode, running) = match &wake_up {
            Some((setup, _)) => (Mode::WakeUp, setup.start(base_step_length_m)?),
            None => (Mode::Nominal, nominal.start(base_step_length_m)?),
        };
        let wake_up_frame_rate = f64::from(config.wake_up.zones.detector.frame_rate);

        Ok(Self {
            base_step_length_m,
            max_switch_delay_n: switch_delay_frames(&config.nominal.detector),
            max_zone_time_n: u32::try_from(trunc_to_i64(
                (WAKE_UP_HOLD_S * wake_up_frame_rate).round_ties_even(),
            ))
            .unwrap_or(u32::MAX),
            // The Python tool sizes this before it limits the zones to the points.
            wake_up_detections: config
                .wake_up_mode
                .then(|| vec![0; config.wake_up.zones.num_zones]),
            nominal,
            wake_up,
            mode,
            running,
            delay_count: 0,
        })
    }

    /// Returns the config that the app measures with.
    #[must_use]
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Returns the sensor config to measure the next frame with.
    #[must_use]
    pub fn sensor_config(&self) -> &SensorConfig {
        &self.setup(self.mode).sensor_config
    }

    /// Returns the setup of a mode. Without the wake up mode, both modes are nominal.
    fn setup(&self, mode: Mode) -> &ModeSetup {
        match (mode, &self.wake_up) {
            (Mode::WakeUp, Some((setup, _))) => setup,
            _ => &self.nominal,
        }
    }

    /// Processes one frame of [`App::sensor_config`].
    ///
    /// # Errors
    ///
    /// Returns [`PresenceDetectorError::Presence`] if the frame does not fit the sensor
    /// config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<AppResult, PresenceDetectorError> {
        let presence = self.running.presence.process(frame)?;
        let zones = self.running.zones.process(&presence);
        let used_config = self.mode;
        let switch_to = if self.wake_up.is_some() {
            self.determine_switch(presence.presence_detected, &zones.total_zone_detections)?
        } else {
            None
        };

        Ok(AppResult {
            zones,
            presence_detected: presence.presence_detected,
            inter_presence_score: presence.inter_presence_score,
            intra_presence_score: presence.intra_presence_score,
            used_config,
            wake_up_detections: self.wake_up_detections.clone(),
            switch_delay: self.delay_count > 0,
            switch_to,
        })
    }

    /// Runs the wake up state machine, and switches the config if needed.
    ///
    /// Returns the new mode after a switch.
    fn determine_switch(
        &mut self,
        presence_detected: bool,
        total_zones: &[u8],
    ) -> Result<Option<Mode>, PresenceDetectorError> {
        if self.delay_count > 0 {
            self.advance_switch_delay(presence_detected);
            return Ok(None);
        }

        let next = match self.mode {
            Mode::WakeUp => {
                let wake = presence_detected && self.count_wake_up_zones(total_zones);

                if wake {
                    self.delay_count = 1;
                }

                wake.then_some(Mode::Nominal)
            }
            Mode::Nominal => (!presence_detected).then_some(Mode::WakeUp),
        };

        if let Some(mode) = next {
            self.switch(mode)?;
        }

        Ok(next)
    }

    /// Refreshes the wake up zone timers and counts the zones that still count.
    ///
    /// Returns `true` if enough zones count for the wake up.
    fn count_wake_up_zones(&mut self, total_zones: &[u8]) -> bool {
        let Some(detections) = self.wake_up_detections.as_mut() else {
            return false;
        };
        let mut count = 0;

        for (timer, &zone) in detections.iter_mut().zip(total_zones) {
            if zone == 1 {
                *timer = self.max_zone_time_n;
            }

            if *timer > 0 {
                count += 1;
                *timer -= 1;
            }
        }

        let needed = self.wake_up.as_ref().map_or(usize::MAX, |(_, n)| *n);

        count >= needed
    }

    /// Counts a frame of the switch delay. The delay ends after its frames or with
    /// presence.
    fn advance_switch_delay(&mut self, presence_detected: bool) {
        if self.delay_count == 1
            && let Some(detections) = self.wake_up_detections.as_mut()
        {
            detections.fill(0);
        }

        self.delay_count = self.delay_count.saturating_add(1);

        if f64::from(self.delay_count) >= self.max_switch_delay_n + 1.0 || presence_detected {
            self.delay_count = 0;
        }
    }

    /// Switches to a mode with a new presence detector and zone processor.
    fn switch(&mut self, mode: Mode) -> Result<(), PresenceDetectorError> {
        self.running = self.setup(mode).start(self.base_step_length_m)?;
        self.mode = mode;

        Ok(())
    }
}

/// Returns the frames of the switch delay: the longer of the inter and the intra filter
/// time constants of the nominal config, in frames.
fn switch_delay_frames(nominal: &DetectorConfig) -> f64 {
    let inter = f64::from(nominal.inter_frame_deviation_time_const_s)
        + f64::from(nominal.inter_output_time_const_s);
    let intra =
        f64::from(nominal.intra_frame_time_const_s) + f64::from(nominal.intra_output_time_const_s);

    inter.max(intra) * f64::from(nominal.frame_rate)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_valid() {
        for config in [
            AppConfig::default(),
            AppConfig::short_range(),
            AppConfig::medium_range(),
            AppConfig::long_range(),
            AppConfig::ceiling(),
            AppConfig::low_power(),
        ] {
            assert_eq!(config.validate(), Ok(()), "{config:?}");
            assert!(App::new(&config, 0.0025).is_ok());
        }
    }

    #[test]
    fn zone_limits_split_the_range() {
        let distances: Vec<f64> = linspace(1.0, 2.0, 5).collect();
        assert_eq!(zone_limits(&distances, 2), [1.5, 2.0]);
        assert_eq!(zone_limits(&distances, 5), distances);
    }
}
