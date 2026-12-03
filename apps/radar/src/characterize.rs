//! Hardware-in-the-loop characterization (roadmap M9).
//!
//! [`run`] reads frames from a [`Source`], applies one [`Measure`] and returns a
//! [`Report`]. The report goes to a dated JSON file under `docs/characterization/`.
//! The numeric work is in [`analysis`]; this module only collects frames.
//!
//! The results are measured through Acconeer software, so they are for local use with our
//! own implementation only: never published or committed, and never benchmarks.
//!
//! ```mermaid
//! flowchart LR
//!     Source --> Collect[collect N frames]
//!     Collect --> Analysis[analysis: profile, peak, phase, ticks]
//!     Analysis --> Measurement
//!     Measurement --> Report[Report: setup notes, tool, measurement]
//!     Report --> File[docs/characterization/*.json]
//! ```

use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use a121::{Frame, Metadata, Profile, ResultInfo, SessionConfig};
use a121_dsp::algo::distances_m;
use serde::Serialize;

use crate::cli::SourceArgs;
use crate::detector::{DetectorOutput, DetectorRunner, DetectorSetup};
use crate::record::Recorder;
use crate::{Error, Frames, ReplaySource, Setup, Source};

pub mod analysis;
pub mod compensation;

use analysis::Stats;

/// Value of the `format` key of a report.
pub const FORMAT: &str = "a121-characterization";

/// Format version of a report.
pub const VERSION: u32 = 1;

/// The rule that every report repeats.
pub const NOTICE: &str = "Measured through Acconeer software, for local use with our own \
                      implementation only. Not a benchmark; do not publish or commit it.";

/// Default directory of the reports, relative to the working directory.
pub const DEFAULT_DIR: &str = "docs/characterization";

/// Largest number of frames per run. It limits the memory of the collected frames.
const MAX_FRAMES: u32 = 10_000;

/// Largest name suffix that [`Report::save`] tries for a dated report.
const MAX_NAME_SUFFIX: u32 = 100;

/// Largest number of calibration runs.
const MAX_RUNS: u32 = 1_000;

/// What to measure.
#[derive(Debug, Clone, PartialEq, clap::Subcommand)]
pub enum Measure {
    /// Distance of a fixed reflector against a tape-measured reference distance.
    DistanceBias {
        /// Distance from the sensor front to the reflector, measured with a tape, in m.
        #[arg(long, value_parser = positive_m)]
        reference_m: f64,
    },
    /// Phase stability at the reflector over the frames.
    PhaseNoise {
        /// Approximate distance of the reflector, in m.
        #[arg(long, value_parser = positive_m)]
        distance_m: f64,
    },
    /// Peak amplitude at the reflector against the noise floor of the profile.
    Snr {
        /// Approximate distance of the reflector, in m.
        #[arg(long, value_parser = positive_m)]
        distance_m: f64,
    },
    /// Repeats setup and calibration, and measures the reflector after each one. Live
    /// sources only.
    CalibrationRepeatability {
        /// Number of calibrations.
        #[arg(long, value_parser = clap::value_parser!(u32).range(1..=i64::from(MAX_RUNS)))]
        runs: u32,
        /// Approximate distance of the reflector, in m. Without it, the strongest point
        /// of the profile counts.
        #[arg(long, value_parser = positive_m)]
        distance_m: Option<f64>,
    },
    /// Frame interval statistics from the sensor ticks, and the host-side delivery jitter.
    Timing,
    /// Direct leakage residual of a still scene (needs `--preset loopback`): subtracts the
    /// first frame as the leakage from each later frame, rotated by the loopback phases
    /// and without the rotation.
    LeakageResidual,
    /// Residual after a coherent background of a still scene (needs `--preset loopback`).
    /// The backgrounds come from the first frames; the frames after the largest one are
    /// the test frames.
    CoherentBackground {
        /// Frames in each background, comma separated.
        #[arg(long, value_delimiter = ',', default_values_t = [1, 10, 50], value_parser = clap::value_parser!(u32).range(1..=i64::from(MAX_FRAMES)))]
        background_frames: Vec<u32>,
        /// Sets the sensor up again after the backgrounds and tests them on `--frames` new
        /// frames: new calibration and phase jitter. Live sources only.
        #[arg(long)]
        restart: bool,
    },
    /// Mean amplitude of a fixed reflector per sensor temperature, against the signal
    /// factor of `temperature_adjustment_factors`.
    TemperatureAmplitude {
        /// Approximate distance of the reflector, in m.
        #[arg(long, value_parser = positive_m)]
        distance_m: f64,
        /// Reference temperature, in °C. Default: the temperature of the first frame.
        #[arg(long, allow_hyphen_values = true)]
        reference_c: Option<i16>,
    },
}

impl Measure {
    /// Returns the kebab-case name of the measurement, as in the file name.
    #[must_use]
    pub fn name(&self) -> &'static str {
        match self {
            Self::DistanceBias { .. } => "distance-bias",
            Self::PhaseNoise { .. } => "phase-noise",
            Self::Snr { .. } => "snr",
            Self::CalibrationRepeatability { .. } => "calibration-repeatability",
            Self::Timing => "timing",
            Self::LeakageResidual => "leakage-residual",
            Self::CoherentBackground { .. } => "coherent-background",
            Self::TemperatureAmplitude { .. } => "temperature-amplitude",
        }
    }
}

/// Options that all measurements share. They are global, so they can also follow the
/// measurement name.
#[derive(Debug, Clone, clap::Args)]
pub struct Options {
    /// Frames per measurement (per run for calibration-repeatability).
    #[arg(long, global = true, default_value_t = 100, value_parser = clap::value_parser!(u32).range(2..=i64::from(MAX_FRAMES)))]
    pub frames: u32,
    /// Half width of the search window around the reflector distance, in m. It is also
    /// the guard around the peak for the noise floor.
    #[arg(long, global = true, default_value_t = 0.15, value_parser = positive_m)]
    pub window_m: f64,
    /// Firmware on the module. The server does not report it, so it is declared here;
    /// without it the report holds `null`.
    #[arg(long, global = true, value_enum)]
    pub firmware: Option<Firmware>,
    /// Free-text setup note: reflector, mount, room, anything that helps to repeat it.
    #[arg(long, global = true)]
    pub note: Option<String>,
    /// Report file. Default: a dated file in docs/characterization/.
    #[arg(long, global = true)]
    pub out: Option<PathBuf>,
}

/// The firmware that serves the Exploration Server protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, clap::ValueEnum)]
#[serde(rename_all = "kebab-case")]
pub enum Firmware {
    /// The stock Acconeer Exploration Server.
    ExplorationServer,
    /// Our own `firmware/xm125-fw`.
    Xm125Fw,
}

/// A characterization report, as written to the JSON file.
#[derive(Debug, Clone, Serialize)]
pub struct Report {
    /// Always [`FORMAT`].
    pub format: &'static str,
    /// Always [`VERSION`].
    pub version: u32,
    /// Always [`NOTICE`].
    pub notice: &'static str,
    /// Creation time in UTC, as `YYYY-MM-DDThh:mm:ssZ`.
    pub created_utc: String,
    /// The tool that wrote the report.
    pub tool: Tool,
    /// How the measurement was set up.
    pub setup: SetupNotes,
    /// The measured values.
    pub measurement: Measurement,
}

/// The tool that wrote a report.
#[derive(Debug, Clone, Serialize)]
pub struct Tool {
    /// Crate name and binary.
    pub name: &'static str,
    /// Crate version.
    pub version: &'static str,
    /// Output of `git describe --always --dirty` in the working directory. `None` outside
    /// a git checkout.
    pub commit: Option<String>,
}

/// Setup notes of a report.
#[derive(Debug, Clone, Serialize)]
pub struct SetupNotes {
    /// The source, for example `live /dev/ttyUSB0`.
    pub source: String,
    /// Firmware on the module, as declared with `--firmware`. `None` if not declared.
    ///
    /// The stock Exploration Server and `xm125-fw` send the same system info keys and
    /// values, so the tool cannot detect the firmware.
    pub firmware: Option<Firmware>,
    /// RSS version that the server reports. `None` for a replay.
    pub rss_version: Option<String>,
    /// The preset of a live source. `None` for a replay, which uses the recorded setup.
    pub preset: Option<&'static str>,
    /// Name of the detector of the setup, if any.
    pub detector: Option<&'static str>,
    /// The session configuration.
    pub session: SessionConfig,
    /// The metadata of the first sensor, with the calibration temperature.
    pub metadata: Metadata,
    /// Tick rate of the server, in ticks per second.
    pub ticks_per_second: u32,
    /// Free-text note from the command line.
    pub note: Option<String>,
}

/// The values of one measurement. Temperatures are sensor readings in °C, relative
/// accuracy only.
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "mode", rename_all = "kebab-case")]
pub enum Measurement {
    /// See [`Measure::DistanceBias`].
    DistanceBias {
        /// Tape-measured reference distance, in m.
        reference_m: f64,
        /// Search window half width, in m.
        window_m: f64,
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Interpolated peak of the coherent range profile per frame, in m.
        profile_peak_m: Option<Stats>,
        /// Mean profile peak minus the reference, in m.
        profile_bias_m: Option<f64>,
        /// Detected distance nearest to the reference per frame, in m. `None` without a
        /// distance detector or without detections in the window.
        detector_m: Option<Stats>,
        /// Mean detector distance minus the reference, in m.
        detector_bias_m: Option<f64>,
        /// Frames where the distance detector found nothing in the window.
        detector_misses: usize,
    },
    /// See [`Measure::PhaseNoise`].
    PhaseNoise {
        /// Requested reflector distance, in m.
        distance_m: f64,
        /// Distance of the point that was tracked, in m.
        point_m: f64,
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Amplitude at the tracked point per frame.
        amplitude: Option<Stats>,
        /// Standard deviation of the unwrapped phase, in rad.
        phase_std_rad: Option<f64>,
        /// The phase standard deviation as radial displacement, in µm.
        displacement_std_um: Option<f64>,
    },
    /// See [`Measure::Snr`].
    Snr {
        /// Requested reflector distance, in m.
        distance_m: f64,
        /// Search window half width and noise guard, in m.
        window_m: f64,
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Interpolated peak amplitude per frame.
        peak_amplitude: Option<Stats>,
        /// Median profile amplitude outside the guard per frame.
        noise_floor: Option<Stats>,
        /// Peak over noise floor per frame, in dB.
        snr_db: Option<Stats>,
    },
    /// See [`Measure::CalibrationRepeatability`].
    CalibrationRepeatability {
        /// Requested reflector distance, in m. `None` uses the strongest point.
        distance_m: Option<f64>,
        /// One entry per calibration, in order.
        runs: Vec<CalibrationRun>,
        /// Statistics of the mean peak distance of each run, in m.
        peak_m_over_runs: Option<Stats>,
        /// Statistics of the mean peak amplitude of each run.
        peak_amplitude_over_runs: Option<Stats>,
    },
    /// See [`Measure::Timing`].
    Timing {
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Frame interval from the sensor ticks, in ms.
        interval_ms: Option<Stats>,
        /// Peak-to-peak frame interval, in ms.
        jitter_ms: Option<f64>,
        /// Frames with the `frame_delayed` flag.
        delayed_frames: usize,
        /// Intervals longer than 1.5 times the median: lost frames.
        long_gaps: usize,
        /// Interval between two frames at the host, in ms.
        host_interval_ms: Option<Stats>,
        /// Host receive time minus sensor time, relative to the first frame, in ms.
        host_minus_sensor_ms: Option<Stats>,
    },
    /// See [`Measure::LeakageResidual`]. RMS values are per frame over the points of the
    /// subsweep, in sensor units.
    LeakageResidual {
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Standard deviation of the unwrapped loopback phase of the first sweep, in rad.
        loopback_phase_std_rad: Option<f64>,
        /// RMS of the regular subsweep before the subtraction, frames 2 and later.
        raw_rms: Option<Stats>,
        /// RMS after subtracting the leakage rotated by the loopback phases.
        residual_rms: Option<Stats>,
        /// RMS after subtracting the leakage without the rotation.
        residual_without_phases_rms: Option<Stats>,
        /// RMS of the subsweep with the transmitter off: the noise level.
        tx_off_rms: Option<Stats>,
    },
    /// See [`Measure::CoherentBackground`].
    CoherentBackground {
        /// Whether the test frames come after a new setup and calibration.
        restart: bool,
        /// Number of test frames.
        test_frames: usize,
        /// Sensor temperature of all frames.
        temperature_c: Option<Stats>,
        /// RMS of the subsweep with the transmitter off in the test frames: the noise level.
        tx_off_rms: Option<Stats>,
        /// One entry per background size.
        backgrounds: Vec<BackgroundRun>,
    },
    /// See [`Measure::TemperatureAmplitude`].
    TemperatureAmplitude {
        /// Requested reflector distance, in m.
        distance_m: f64,
        /// Search window half width, in m.
        window_m: f64,
        /// Distance of the point that was tracked, in m.
        point_m: f64,
        /// Profile of the subsweep of the tracked point, for the temperature model.
        profile: Profile,
        /// Sensor temperature per frame.
        temperature_c: Option<Stats>,
        /// Mean amplitude per temperature, against the model. Empty if no frame has the
        /// reference temperature.
        bins: Vec<compensation::TemperatureBin>,
    },
}

/// The residual of one background size in [`Measurement::CoherentBackground`].
#[derive(Debug, Clone, Serialize)]
pub struct BackgroundRun {
    /// Frames in the background.
    pub frames: u32,
    /// RMS per test frame after subtracting the background with the loopback phases.
    pub residual_rms: Option<Stats>,
    /// RMS per test frame after subtracting the plain mean background.
    pub residual_without_phases_rms: Option<Stats>,
}

/// The result of one calibration in [`Measurement::CalibrationRepeatability`].
#[derive(Debug, Clone, Serialize)]
pub struct CalibrationRun {
    /// Sensor temperature at the calibration, in °C.
    pub calibration_temperature_c: i16,
    /// Sensor temperature per frame.
    pub temperature_c: Option<Stats>,
    /// Interpolated profile peak per frame, in m.
    pub peak_m: Option<Stats>,
    /// Interpolated peak amplitude per frame.
    pub peak_amplitude: Option<Stats>,
}

/// One collected measurement.
struct Sample {
    /// One frame per group.
    frames: Frames,
    /// Host time of arrival, in seconds since the first sample.
    host_s: f64,
}

impl Sample {
    /// Returns the status of the first group.
    fn info(&self) -> Option<&ResultInfo> {
        self.frames.first().map(|(info, _)| info)
    }
}

/// Opens the source of `args`. A replay plays once, so ticks do not jump back.
///
/// # Errors
///
/// Returns the open errors of the source.
pub fn open(args: &SourceArgs) -> Result<Box<dyn Source>, Error> {
    match &args.replay {
        Some(path) => Ok(Box::new(ReplaySource::open(path, false)?)),
        None => args.open(),
    }
}

/// Runs `measure` on `source` and builds the report.
///
/// `args` gives the preset for a new calibration and the recording file.
///
/// # Errors
///
/// - [`Error::Unsupported`] for a recording during calibration-repeatability, and for a
///   new calibration on a replay.
/// - [`Error::Format`] if the source gives fewer than 2 frames or frames that do not fit
///   the setup.
/// - Source, recording and detector errors.
pub fn run(
    source: &mut dyn Source,
    args: &SourceArgs,
    measure: &Measure,
    options: &Options,
) -> Result<Report, Error> {
    let measurement = if let Measure::CalibrationRepeatability { runs, distance_m } = measure {
        if args.record.is_some() {
            return Err(Error::Unsupported(
                "recording during calibration-repeatability",
            ));
        }

        calibration_repeatability(source, args, *runs, *distance_m, options)?
    } else if let Measure::CoherentBackground {
        background_frames,
        restart: true,
    } = measure
    {
        if args.record.is_some() {
            return Err(Error::Unsupported("recording with --restart"));
        }

        let before = collect(source, options.frames, None)?;
        let setup = source.setup().clone();
        source.reconfigure(&args.preset.mode())?;
        let after = collect(source, options.frames, None)?;
        coherent_background(
            &setup,
            &before,
            Some((source.setup(), &after)),
            background_frames,
        )?
    } else {
        let mut recorder = args
            .record
            .as_deref()
            .map(|path| Recorder::create(path, source.setup()))
            .transpose()?;
        let samples = collect(source, options.frames, recorder.as_mut())?;

        if let Some(recorder) = &mut recorder {
            recorder.flush()?;
        }

        analyse(source.setup(), &samples, measure, options)?
    };

    Ok(Report {
        format: FORMAT,
        version: VERSION,
        notice: NOTICE,
        created_utc: utc_timestamp(unix_seconds()),
        tool: Tool {
            name: "radar-characterize",
            version: env!("CARGO_PKG_VERSION"),
            commit: git_commit(),
        },
        setup: setup_notes(source, args, options),
        measurement,
    })
}

impl Report {
    /// Writes the report as pretty JSON to `out`, or to a dated file in [`DEFAULT_DIR`].
    /// Creates the parent directory. Returns the path.
    ///
    /// Never overwrites a file. If the dated file exists (two runs in one second), the
    /// name gets a suffix `-2`, `-3` and so on, up to `-100`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the directory or file cannot be written, if `out` exists,
    /// or if all suffixed names exist.
    pub fn save(&self, out: Option<&Path>) -> Result<PathBuf, Error> {
        let mut json = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        json.push('\n');

        if let Some(path) = out {
            create_dirs_and_write_new(path, &json)?;
            return Ok(path.to_path_buf());
        }

        for suffix in 1..=MAX_NAME_SUFFIX {
            let path = self.default_path(suffix);
            match create_dirs_and_write_new(&path, &json) {
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {}
                other => return other.map(|()| path).map_err(Error::from),
            }
        }

        Err(io::Error::new(io::ErrorKind::AlreadyExists, "all report names are in use").into())
    }

    /// Returns `docs/characterization/<date>T<time>Z-<mode>.json`, with `-<suffix>` before
    /// the extension if `suffix` is greater than 1.
    fn default_path(&self, suffix: u32) -> PathBuf {
        let stamp = self.created_utc.replace(':', "");
        let mode = serde_json::to_value(&self.measurement)
            .ok()
            .and_then(|v| v.get("mode")?.as_str().map(String::from))
            .unwrap_or_default();
        let suffix = if suffix > 1 {
            format!("-{suffix}")
        } else {
            String::new()
        };

        Path::new(DEFAULT_DIR).join(format!("{stamp}-{mode}{suffix}.json"))
    }
}

/// Creates the parent directory of `path` and writes `text` into a new file.
///
/// Fails with [`io::ErrorKind::AlreadyExists`] if the file exists.
fn create_dirs_and_write_new(path: &Path, text: &str) -> io::Result<()> {
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }

    fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)?
        .write_all(text.as_bytes())
}

/// Builds the setup notes from the source and the command line.
fn setup_notes(source: &dyn Source, args: &SourceArgs, options: &Options) -> SetupNotes {
    let setup = source.setup();

    SetupNotes {
        source: source.describe(),
        firmware: options.firmware,
        rss_version: source.rss_version(),
        preset: args.replay.is_none().then(|| args.preset.name()),
        detector: setup.detector.as_ref().map(|d| match d {
            DetectorSetup::Distance { .. } => "distance",
            DetectorSetup::Speed { .. } => "speed",
        }),
        session: setup.session.clone(),
        metadata: setup.metadata.clone(),
        ticks_per_second: setup.ticks_per_second,
        note: options.note.clone(),
    }
}

/// Reads up to `count` measurements and records them if a recorder is given.
///
/// A replay can end earlier. Fewer than 2 measurements is an error.
fn collect(
    source: &mut dyn Source,
    count: u32,
    mut recorder: Option<&mut Recorder>,
) -> Result<Vec<Sample>, Error> {
    let start = Instant::now();
    let mut samples = Vec::new();

    for _ in 0..count {
        let measurement = match source.next_measurement() {
            Ok(measurement) => measurement,
            Err(Error::EndOfRecording) => break,
            Err(error) => return Err(error),
        };

        if let Some(recorder) = recorder.as_deref_mut() {
            recorder.write(&measurement)?;
        }

        samples.push(Sample {
            frames: crate::source::first_sensors(measurement)?,
            host_s: start.elapsed().as_secs_f64(),
        });
    }

    if samples.len() < 2 {
        return Err(Error::Format("fewer than 2 frames to analyse".into()));
    }

    Ok(samples)
}

/// Applies a single-run measurement to the collected samples.
fn analyse(
    setup: &Setup,
    samples: &[Sample],
    measure: &Measure,
    options: &Options,
) -> Result<Measurement, Error> {
    let window_m = options.window_m;

    Ok(match *measure {
        Measure::DistanceBias { reference_m } => {
            distance_bias(setup, samples, reference_m, window_m)?
        }
        Measure::PhaseNoise { distance_m } => phase_noise(setup, samples, distance_m, window_m)?,
        Measure::Snr { distance_m } => snr(setup, samples, distance_m, window_m)?,
        Measure::Timing => timing(setup, samples),
        Measure::LeakageResidual => leakage_residual(setup, samples)?,
        Measure::CoherentBackground {
            ref background_frames,
            ..
        } => coherent_background(setup, samples, None, background_frames)?,
        Measure::TemperatureAmplitude {
            distance_m,
            reference_c,
        } => temperature_amplitude(setup, samples, distance_m, reference_c, window_m)?,
        Measure::CalibrationRepeatability { .. } => {
            return Err(Error::Unsupported(
                "calibration-repeatability on collected frames",
            ));
        }
    })
}

/// The coherent profile and the distance axis of each sample, first group only.
struct Profiles {
    /// Distance of each point of a sweep, in m.
    distances_m: Vec<f64>,
    /// One profile per sample.
    profiles: Vec<analysis::Profile>,
}

impl Profiles {
    /// Computes the profiles of the first group of each sample.
    fn of(setup: &Setup, samples: &[Sample]) -> Result<Self, Error> {
        let distances_m = distances_m(setup.config(), f64::from(setup.metadata.base_step_length_m));
        let profiles = samples
            .iter()
            .map(|sample| {
                let (_, data) = sample
                    .frames
                    .first()
                    .ok_or_else(|| Error::Format("measurement without frames".into()))?;
                let frame = Frame::with_metadata(data, &setup.metadata)
                    .filter(|f| f.sweep_len() == distances_m.len())
                    .ok_or_else(|| Error::Format("frame does not match the setup".into()))?;

                Ok(analysis::profile(&frame))
            })
            .collect::<Result<_, Error>>()?;

        Ok(Self {
            distances_m,
            profiles,
        })
    }

    /// Returns the interpolated peak `(distance m, amplitude)` of each profile in the
    /// window. Profiles without a point in the window give no entry.
    fn peaks(&self, center_m: Option<f64>, window_m: f64) -> Vec<(f64, f64)> {
        self.profiles
            .iter()
            .filter_map(|p| {
                let index =
                    analysis::peak_index(&p.amplitudes, &self.distances_m, center_m, window_m)?;
                analysis::interpolate_peak(&p.amplitudes, &self.distances_m, index)
            })
            .collect()
    }
}

/// Measures the distance bias against `reference_m`.
fn distance_bias(
    setup: &Setup,
    samples: &[Sample],
    reference_m: f64,
    window_m: f64,
) -> Result<Measurement, Error> {
    let peaks = Profiles::of(setup, samples)?.peaks(Some(reference_m), window_m);
    let profile_peak_m = Stats::of(&firsts(&peaks));
    let detected = detector_distances(setup, samples, reference_m, window_m)?;
    let detector_m = Stats::of(&detected);

    Ok(Measurement::DistanceBias {
        reference_m,
        window_m,
        temperature_c: temperatures(samples),
        profile_peak_m,
        profile_bias_m: profile_peak_m.map(|s| s.mean - reference_m),
        detector_m,
        detector_bias_m: detector_m.map(|s| s.mean - reference_m),
        detector_misses: match setup.detector {
            Some(DetectorSetup::Distance { .. }) => samples.len() - detected.len(),
            _ => 0,
        },
    })
}

/// Runs the distance detector of the setup, if any, and returns per frame the detected
/// distance nearest to `reference_m` within the window.
fn detector_distances(
    setup: &Setup,
    samples: &[Sample],
    reference_m: f64,
    window_m: f64,
) -> Result<Vec<f64>, Error> {
    let Some(detector @ DetectorSetup::Distance { .. }) = &setup.detector else {
        return Ok(Vec::new());
    };

    let mut runner = DetectorRunner::new(setup, detector)?;
    let mut distances = Vec::new();

    for sample in samples {
        let DetectorOutput::Distance(result) = runner.process(&sample.frames)?.output else {
            continue;
        };

        let nearest = result
            .distances
            .iter()
            .copied()
            .filter(|d| (d - reference_m).abs() <= window_m)
            .min_by(|a, b| (a - reference_m).abs().total_cmp(&(b - reference_m).abs()));
        distances.extend(nearest);
    }

    Ok(distances)
}

/// Measures the phase noise at the point of the strongest summed amplitude near
/// `distance_m`.
fn phase_noise(
    setup: &Setup,
    samples: &[Sample],
    distance_m: f64,
    window_m: f64,
) -> Result<Measurement, Error> {
    let profiles = Profiles::of(setup, samples)?;
    let summed = summed_amplitudes(&profiles.profiles)?;
    let index = analysis::peak_index(&summed, &profiles.distances_m, Some(distance_m), window_m)
        .ok_or_else(|| Error::Format("no profile point in the window".into()))?;

    let at_point = |values: fn(&analysis::Profile) -> &[f64]| -> Vec<f64> {
        profiles
            .profiles
            .iter()
            .filter_map(|p| values(p).get(index).copied())
            .collect()
    };
    let phase_std_rad = analysis::phase_std_rad(&at_point(|p| p.phases.as_slice()));

    Ok(Measurement::PhaseNoise {
        distance_m,
        point_m: profiles.distances_m.get(index).copied().unwrap_or_default(),
        temperature_c: temperatures(samples),
        amplitude: Stats::of(&at_point(|p| p.amplitudes.as_slice())),
        phase_std_rad,
        displacement_std_um: phase_std_rad.map(|p| analysis::displacement_m(p) * 1e6),
    })
}

/// Returns the sum of the amplitudes per point over all profiles. Its largest point is
/// also the largest point of the mean.
///
/// Returns [`Error::Format`] if the profiles have different lengths.
fn summed_amplitudes(profiles: &[analysis::Profile]) -> Result<Vec<f64>, Error> {
    let len = profiles.first().map_or(0, |p| p.amplitudes.len());
    let mut sums = vec![0.0; len];

    for profile in profiles {
        if profile.amplitudes.len() != len {
            return Err(Error::Format("profiles of different lengths".into()));
        }

        for (sum, a) in sums.iter_mut().zip(&profile.amplitudes) {
            *sum += a;
        }
    }

    Ok(sums)
}

/// Measures the SNR of the reflector near `distance_m`.
fn snr(
    setup: &Setup,
    samples: &[Sample],
    distance_m: f64,
    window_m: f64,
) -> Result<Measurement, Error> {
    let profiles = Profiles::of(setup, samples)?;
    let mut peaks = Vec::new();
    let mut floors = Vec::new();
    let mut snrs = Vec::new();

    for profile in &profiles.profiles {
        let amplitudes = &profile.amplitudes;
        let Some((peak_m, peak)) = analysis::peak_index(
            amplitudes,
            &profiles.distances_m,
            Some(distance_m),
            window_m,
        )
        .and_then(|i| analysis::interpolate_peak(amplitudes, &profiles.distances_m, i)) else {
            continue;
        };

        let Some(floor) =
            analysis::noise_floor(amplitudes, &profiles.distances_m, peak_m, window_m)
        else {
            continue;
        };

        peaks.push(peak);
        floors.push(floor);
        snrs.extend(analysis::snr_db(peak, floor));
    }

    Ok(Measurement::Snr {
        distance_m,
        window_m,
        temperature_c: temperatures(samples),
        peak_amplitude: Stats::of(&peaks),
        noise_floor: Stats::of(&floors),
        snr_db: Stats::of(&snrs),
    })
}

/// Measures frame timing from the ticks and the host arrival times.
fn timing(setup: &Setup, samples: &[Sample]) -> Measurement {
    let ticks: Vec<u32> = samples
        .iter()
        .filter_map(|s| s.info())
        .map(|i| i.tick)
        .collect();
    let sensor_s = analysis::tick_times_s(&ticks, setup.ticks_per_second);
    let host_s: Vec<f64> = samples.iter().map(|s| s.host_s).collect();
    let intervals = analysis::intervals(&sensor_s);
    let interval_ms = Stats::of(&to_ms(&intervals));

    Measurement::Timing {
        temperature_c: temperatures(samples),
        interval_ms,
        jitter_ms: interval_ms.map(|s| s.range()),
        delayed_frames: samples
            .iter()
            .filter(|s| s.info().is_some_and(|i| i.frame_delayed))
            .count(),
        long_gaps: analysis::long_gaps(&intervals),
        host_interval_ms: Stats::of(&to_ms(&analysis::intervals(&host_s))),
        host_minus_sensor_ms: Stats::of(&to_ms(&analysis::clock_offsets(&host_s, &sensor_s))),
    }
}

/// Splits the first frame of each sample into loopback phases and subsweeps.
///
/// Returns [`Error::Format`] if the setup has no loopback subsweep 0 followed by a regular
/// subsweep, or a frame does not fit the setup.
fn loopback_frames(
    setup: &Setup,
    samples: &[Sample],
) -> Result<Vec<compensation::LoopbackFrame>, Error> {
    let layout = compensation::Layout::of(setup.config(), &setup.metadata).ok_or_else(|| {
        Error::Format(
            "needs a loopback subsweep 0 and a regular subsweep (--preset loopback)".into(),
        )
    })?;

    samples
        .iter()
        .map(|sample| {
            sample
                .frames
                .first()
                .and_then(|(_, data)| Frame::with_metadata(data, &setup.metadata))
                .and_then(|frame| compensation::split(&frame, &layout))
                .ok_or_else(|| Error::Format("frame does not match the setup".into()))
        })
        .collect()
}

/// Returns the RMS statistics of the transmitter-off points of `frames`.
fn tx_off_rms(frames: &[compensation::LoopbackFrame]) -> Option<Stats> {
    let values: Vec<f64> = frames
        .iter()
        .filter_map(|f| compensation::rms(&f.tx_off))
        .collect();

    Stats::of(&values)
}

/// Measures the leakage residual with the first frame as the leakage.
fn leakage_residual(setup: &Setup, samples: &[Sample]) -> Result<Measurement, Error> {
    let frames = loopback_frames(setup, samples)?;
    let residuals = compensation::leakage_residuals(&frames)
        .map_err(|e| Error::Format(format!("leakage subtraction: {e}")))?;
    let first_phases: Vec<f64> = frames
        .iter()
        .filter_map(|f| f.phases.first().copied())
        .collect();

    Ok(Measurement::LeakageResidual {
        temperature_c: temperatures(samples),
        loopback_phase_std_rad: analysis::phase_std_rad(&first_phases),
        raw_rms: Stats::of(&residuals.raw),
        residual_rms: Stats::of(&residuals.with_phases),
        residual_without_phases_rms: Stats::of(&residuals.without_phases),
        tx_off_rms: tx_off_rms(&frames),
    })
}

/// Measures the residual after a coherent background of each size in `counts`.
///
/// The backgrounds come from the first frames of `samples`. The test frames are those of
/// `restarted` if given, else the frames of `samples` after the largest background.
fn coherent_background(
    setup: &Setup,
    samples: &[Sample],
    restarted: Option<(&Setup, &[Sample])>,
    counts: &[u32],
) -> Result<Measurement, Error> {
    let frames = loopback_frames(setup, samples)?;
    let sizes: Vec<usize> = counts
        .iter()
        .map(|&c| usize::try_from(c).unwrap_or(usize::MAX))
        .collect();
    let largest = sizes.iter().copied().max().unwrap_or(0);

    if largest > frames.len() {
        let fix = if restarted.is_some() {
            "raise --frames or lower --background-frames"
        } else {
            "raise --frames"
        };
        return Err(Error::Format(format!(
            "a background of {largest} frames needs more frames: {fix}"
        )));
    }

    let (test, temperature_c) = match restarted {
        Some((setup, after)) => (
            loopback_frames(setup, after)?,
            temperatures(samples.iter().chain(after)),
        ),
        None => (frames[largest..].to_vec(), temperatures(samples)),
    };

    if test.is_empty() {
        return Err(Error::Format(format!(
            "no test frames after a background of {largest} frames: raise --frames"
        )));
    }

    let backgrounds = counts
        .iter()
        .zip(sizes)
        .map(|(&count, size)| {
            let (with_phases, without_phases) =
                compensation::background_residuals(&frames[..size], &test)
                    .map_err(|e| Error::Format(format!("background subtraction: {e}")))?;

            Ok(BackgroundRun {
                frames: count,
                residual_rms: Stats::of(&with_phases),
                residual_without_phases_rms: Stats::of(&without_phases),
            })
        })
        .collect::<Result<_, Error>>()?;

    Ok(Measurement::CoherentBackground {
        restart: restarted.is_some(),
        test_frames: test.len(),
        temperature_c,
        tx_off_rms: tx_off_rms(&test),
        backgrounds,
    })
}

/// Measures the mean amplitude of the reflector near `distance_m` per temperature.
///
/// Only points of subsweeps with the transmitter on and no loopback count.
fn temperature_amplitude(
    setup: &Setup,
    samples: &[Sample],
    distance_m: f64,
    reference_c: Option<i16>,
    window_m: f64,
) -> Result<Measurement, Error> {
    let profiles = Profiles::of(setup, samples)?;
    let measured = compensation::measured_points(setup.config(), &setup.metadata);
    let summed = mask_unmeasured(summed_amplitudes(&profiles.profiles)?, &measured)?;
    let index = analysis::peak_index(&summed, &profiles.distances_m, Some(distance_m), window_m)
        .filter(|&i| summed[i] >= 0.0)
        .ok_or_else(|| Error::Format("no measured point in the window".into()))?;
    let profile = compensation::profile_at(setup.config(), &setup.metadata, index)
        .ok_or_else(|| Error::Format("point outside the subsweeps".into()))?;
    let pairs: Vec<(i16, f64)> = samples
        .iter()
        .zip(&profiles.profiles)
        .filter_map(|(sample, p)| Some((sample.info()?.temperature, *p.amplitudes.get(index)?)))
        .collect();

    Ok(Measurement::TemperatureAmplitude {
        distance_m,
        window_m,
        point_m: profiles.distances_m.get(index).copied().unwrap_or_default(),
        profile,
        temperature_c: temperatures(samples),
        bins: compensation::temperature_bins(&pairs, reference_c, profile),
    })
}

/// Sets the amplitude of each point that does not measure the scene to -1, below any
/// amplitude, so a peak search skips it.
///
/// Returns [`Error::Format`] if `measured` (from the metadata) and `summed` (from the
/// config) have different lengths.
fn mask_unmeasured(summed: Vec<f64>, measured: &[bool]) -> Result<Vec<f64>, Error> {
    if summed.len() != measured.len() {
        return Err(Error::Format(format!(
            "the metadata gives {} points per sweep, the config {}",
            measured.len(),
            summed.len()
        )));
    }

    Ok(summed
        .into_iter()
        .zip(measured)
        .map(|(a, &m)| if m { a } else { -1.0 })
        .collect())
}

/// Calibrates `runs` times and measures the reflector after each calibration.
///
/// The first run uses the calibration of the open source. Each further run sets up the
/// preset again, which calibrates the sensor again.
fn calibration_repeatability(
    source: &mut dyn Source,
    args: &SourceArgs,
    runs: u32,
    distance_m: Option<f64>,
    options: &Options,
) -> Result<Measurement, Error> {
    let mut results = Vec::new();

    for run in 0..runs {
        if run > 0 {
            source.reconfigure(&args.preset.mode())?;
        }

        let samples = collect(source, options.frames, None)?;
        let peaks = Profiles::of(source.setup(), &samples)?.peaks(distance_m, options.window_m);

        results.push(CalibrationRun {
            calibration_temperature_c: source.setup().metadata.calibration_temperature,
            temperature_c: temperatures(&samples),
            peak_m: Stats::of(&firsts(&peaks)),
            peak_amplitude: Stats::of(&peaks.iter().map(|p| p.1).collect::<Vec<_>>()),
        });
    }

    let over_runs = |value: fn(&CalibrationRun) -> Option<Stats>| {
        Stats::of(
            &results
                .iter()
                .filter_map(value)
                .map(|s| s.mean)
                .collect::<Vec<_>>(),
        )
    };

    Ok(Measurement::CalibrationRepeatability {
        distance_m,
        peak_m_over_runs: over_runs(|r| r.peak_m),
        peak_amplitude_over_runs: over_runs(|r| r.peak_amplitude),
        runs: results,
    })
}

/// Returns the statistics of the sensor temperature of the first group, in °C.
fn temperatures<'a>(samples: impl IntoIterator<Item = &'a Sample>) -> Option<Stats> {
    let values: Vec<f64> = samples
        .into_iter()
        .filter_map(Sample::info)
        .map(|i| f64::from(i.temperature))
        .collect();

    Stats::of(&values)
}

/// Returns the first value of each pair.
fn firsts(pairs: &[(f64, f64)]) -> Vec<f64> {
    pairs.iter().map(|p| p.0).collect()
}

/// Converts seconds to milliseconds.
fn to_ms(seconds: &[f64]) -> Vec<f64> {
    seconds.iter().map(|s| s * 1e3).collect()
}

/// Parses a positive, finite distance in meters.
fn positive_m(text: &str) -> Result<f64, String> {
    let value: f64 = text.parse().map_err(|e| format!("{e}"))?;

    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err("expected a positive distance in m".into())
    }
}

/// Returns the seconds since the Unix epoch. A clock before 1970 gives 0.
fn unix_seconds() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Formats Unix seconds as `YYYY-MM-DDThh:mm:ssZ` in UTC.
fn utc_timestamp(unix_s: u64) -> String {
    let (days, seconds) = (unix_s / 86_400, unix_s % 86_400);
    let (year, month, day) = civil_from_days(days);

    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        seconds / 3600,
        seconds / 60 % 60,
        seconds % 60
    )
}

/// Converts days since 1970-01-01 to a proleptic Gregorian `(year, month, day)`.
///
/// This is `civil_from_days` of Howard Hinnant's date algorithms, for dates after 1970.
fn civil_from_days(days: u64) -> (u64, u64, u64) {
    let z = days + 719_468;
    let era = z / 146_097;
    let day_of_era = z % 146_097;
    let year_of_era =
        (day_of_era - day_of_era / 1460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
    let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
    let mp = (5 * day_of_year + 2) / 153;
    let day = day_of_year - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = year_of_era + era * 400 + u64::from(month <= 2);

    (year, month, day)
}

/// Returns `git describe --always --dirty` of the working directory, or `None`.
fn git_commit() -> Option<String> {
    let output = process::Command::new("git")
        .args(["describe", "--always", "--dirty"])
        .output()
        .ok()?;
    let text = String::from_utf8(output.stdout).ok()?;

    (output.status.success() && !text.trim().is_empty()).then(|| text.trim().to_owned())
}

#[cfg(test)]
mod tests {
    use a121::Iq;
    use clap::Parser;

    use super::*;
    use crate::presets::Preset;

    /// Command line of the tests.
    #[derive(Debug, clap::Parser)]
    struct Cli {
        /// Source options.
        #[command(flatten)]
        source: SourceArgs,
        /// Shared options.
        #[command(flatten)]
        options: Options,
        /// The measurement.
        #[command(subcommand)]
        measure: Measure,
    }

    #[test]
    fn formats_utc_timestamps() {
        assert_eq!(utc_timestamp(0), "1970-01-01T00:00:00Z");
        assert_eq!(utc_timestamp(1_709_251_199), "2024-02-29T23:59:59Z");
        assert_eq!(utc_timestamp(1_796_206_272), "2026-12-02T10:11:12Z");
    }

    #[test]
    fn rejects_bad_distances() {
        assert_eq!(positive_m("1.5"), Ok(1.5));
        assert!(positive_m("0").is_err());
        assert!(positive_m("NaN").is_err());
        assert!(positive_m("inf").is_err());
        assert!(Cli::try_parse_from(["x", "phase-noise", "--distance-m", "-1"]).is_err());
        assert!(Cli::try_parse_from(["x", "--frames", "1", "timing"]).is_err());

        let cli = Cli::try_parse_from(["x", "snr", "--distance-m", "1", "--frames", "7"]).unwrap();
        assert_eq!(cli.options.frames, 7);
    }

    /// Writes a recording of a reflector at point `at` with ticks 10 apart and a gap, and
    /// returns its setup and path.
    fn synthetic_recording(name: &str, at: usize) -> (Setup, PathBuf) {
        let dir = std::env::temp_dir().join(format!("radar-characterize-{}", process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join(name);
        let setup = Setup::offline(Preset::Distance.sensor_config().unwrap(), 1000);
        let points = usize::try_from(setup.metadata.sweep_data_length).unwrap();
        let sweeps = usize::from(setup.config().sweeps_per_frame);
        let mut recorder = Recorder::create(&path, &setup).unwrap();

        for (frame, tick) in [0_u32, 10, 20, 30, 50, 60].into_iter().enumerate() {
            let sweep: Vec<Iq> = (0..points)
                .map(|p| {
                    if p == at {
                        Iq::new(1000, 0)
                    } else {
                        Iq::new(i16::try_from(frame % 2).unwrap() + 1, 0)
                    }
                })
                .collect();
            let info = ResultInfo {
                tick,
                temperature: 30,
                frame_delayed: frame == 4,
                ..ResultInfo::default()
            };
            recorder
                .write(&[vec![(info, sweep.repeat(sweeps))]])
                .unwrap();
        }

        recorder.flush().unwrap();
        (setup, path)
    }

    /// Runs `command` on the recording at `path` and returns the report as JSON.
    fn run_on(path: &Path, command: &[&str]) -> serde_json::Value {
        let mut argv = vec!["x", "--replay", path.to_str().unwrap()];
        argv.extend(command);
        let cli = Cli::try_parse_from(argv).unwrap();
        let mut source = open(&cli.source).unwrap();
        let report = run(&mut *source, &cli.source, &cli.measure, &cli.options).unwrap();

        serde_json::to_value(&report).unwrap()
    }

    #[test]
    fn timing_and_distance_on_a_replay() {
        let (setup, path) = synthetic_recording("synthetic.a121rec", 100);
        let distances = distances_m(setup.config(), f64::from(setup.metadata.base_step_length_m));
        let reflector_m = distances[100];

        let timing = run_on(&path, &["timing"]);
        assert_eq!(timing["format"], FORMAT);
        assert_eq!(timing["setup"]["preset"], serde_json::Value::Null);
        let measurement = &timing["measurement"];
        assert_eq!(measurement["mode"], "timing");
        assert_eq!(measurement["delayed_frames"], 1);
        assert_eq!(measurement["long_gaps"], 1);
        assert!((measurement["interval_ms"]["mean"].as_f64().unwrap() - 12.0).abs() < 1e-9);
        assert_eq!(measurement["temperature_c"]["mean"], 30.0);

        let reference = format!("{:.4}", reflector_m - 0.01);
        let bias = run_on(&path, &["distance-bias", "--reference-m", &reference]);
        let bias_m = bias["measurement"]["profile_bias_m"].as_f64().unwrap();
        assert!((bias_m - 0.01).abs() < 1e-3, "bias {bias_m}");

        let snr = run_on(&path, &["snr", "--distance-m", &reference]);
        let snr_db = snr["measurement"]["snr_db"]["min"].as_f64().unwrap();
        assert!(snr_db > 50.0, "snr {snr_db}");

        let phase = run_on(&path, &["phase-noise", "--distance-m", &reference]);
        assert_eq!(phase["measurement"]["phase_std_rad"], 0.0);
    }

    #[test]
    fn save_never_overwrites() {
        let (_, path) = synthetic_recording("save.a121rec", 100);
        let cli = Cli::try_parse_from(["x", "--replay", path.to_str().unwrap(), "timing"]).unwrap();
        let mut source = open(&cli.source).unwrap();
        let report = run(&mut *source, &cli.source, &cli.measure, &cli.options).unwrap();
        assert_eq!(report.setup.firmware, None);

        let out = path.with_extension("json");
        fs::remove_file(&out).ok();
        assert_eq!(report.save(Some(&out)).unwrap(), out);
        let error = report.save(Some(&out)).unwrap_err();
        assert!(matches!(error, Error::Io(e) if e.kind() == io::ErrorKind::AlreadyExists));

        let first = report.default_path(1);
        assert!(first.to_str().unwrap().ends_with("Z-timing.json"));
        assert!(
            report
                .default_path(2)
                .to_str()
                .unwrap()
                .ends_with("Z-timing-2.json")
        );
    }

    #[test]
    fn mask_unmeasured_checks_lengths() {
        assert_eq!(
            mask_unmeasured(vec![1.0, 2.0, 3.0], &[false, true, false]).unwrap(),
            [-1.0, 2.0, -1.0]
        );
        assert!(matches!(
            mask_unmeasured(vec![1.0, 2.0], &[true, true, false]),
            Err(Error::Format(_))
        ));
        assert!(matches!(
            mask_unmeasured(vec![1.0, 2.0], &[true]),
            Err(Error::Format(_))
        ));
    }

    #[test]
    fn summed_amplitudes_reject_different_lengths() {
        let profile = |len| analysis::Profile {
            amplitudes: vec![1.0; len],
            phases: vec![0.0; len],
        };
        assert_eq!(
            summed_amplitudes(&[profile(2), profile(2)]).unwrap(),
            vec![2.0, 2.0]
        );
        assert!(summed_amplitudes(&[profile(2), profile(3)]).is_err());
    }

    /// Rounds a complex value to a sample.
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the test values stay far inside the i16 range"
    )]
    fn to_iq(v: num_complex::Complex64) -> Iq {
        Iq::new(v.re.round() as i16, v.im.round() as i16)
    }

    /// Writes a recording of the loopback preset: 60 frames whose leakage turns with the
    /// loopback phase, a peak at regular point 5, and 0.8 times the amplitude above 35 °C.
    /// Returns its setup and path.
    fn loopback_recording(name: &str) -> (Setup, PathBuf) {
        let dir = std::env::temp_dir().join(format!("radar-characterize-{}", process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join(name);
        let setup = Setup::offline(Preset::Loopback.sensor_config().unwrap(), 1000);
        let layout = compensation::Layout::of(setup.config(), &setup.metadata).unwrap();
        let points = usize::try_from(setup.metadata.sweep_data_length).unwrap();
        let sweeps = usize::from(setup.config().sweeps_per_frame);
        let mut recorder = Recorder::create(&path, &setup).unwrap();
        for frame in 0..60_u32 {
            let temperature = if frame < 30 { 30 } else { 40 };
            let scale = if frame < 30 { 1.0 } else { 0.8 };
            let rotation = num_complex::Complex64::from_polar(1.0, 0.37 * f64::from(frame));
            let sweep: Vec<Iq> = (0..points)
                .map(|p| {
                    if p == layout.loopback {
                        to_iq(rotation * 2000.0)
                    } else if layout.regular.contains(&p) {
                        let i = p - layout.regular.start;
                        let amplitude = if i == 5 { 3000.0 } else { 800.0 };
                        to_iq(
                            rotation
                                * num_complex::Complex64::from_polar(
                                    amplitude * scale,
                                    0.7 * f64::from(u8::try_from(i).unwrap()),
                                ),
                        )
                    } else {
                        Iq::new(3, -4)
                    }
                })
                .collect();
            let info = ResultInfo {
                tick: frame * 2,
                temperature,
                ..ResultInfo::default()
            };
            recorder
                .write(&[vec![(info, sweep.repeat(sweeps))]])
                .unwrap();
        }

        recorder.flush().unwrap();
        (setup, path)
    }

    #[test]
    fn compensation_checks_on_a_loopback_replay() {
        let (setup, path) = loopback_recording("loopback.a121rec");
        let replayed = crate::record::open(&path).unwrap();
        let replayed = &*replayed;
        assert_eq!(replayed.setup().metadata, setup.metadata);
        assert_eq!(replayed.setup().session, setup.session);

        let leakage = run_on(&path, &["--frames", "30", "leakage-residual"]);
        let m = &leakage["measurement"];
        assert_eq!(m["mode"], "leakage-residual");
        assert!(m["residual_rms"]["max"].as_f64().unwrap() < 2.0, "{m}");
        assert!(
            m["residual_without_phases_rms"]["mean"].as_f64().unwrap() > 100.0,
            "{m}"
        );
        assert!(m["raw_rms"]["mean"].as_f64().unwrap() > 500.0, "{m}");
        assert!(
            (m["tx_off_rms"]["mean"].as_f64().unwrap() - 5.0).abs() < 1e-9,
            "{m}"
        );
        assert!(m["loopback_phase_std_rad"].as_f64().unwrap() > 1.0, "{m}");

        let background = run_on(
            &path,
            &[
                "--frames",
                "30",
                "coherent-background",
                "--background-frames",
                "1,10",
            ],
        );
        let m = &background["measurement"];
        assert_eq!(m["test_frames"], 20);
        assert_eq!(m["restart"], false);
        let runs = m["backgrounds"].as_array().unwrap();
        assert_eq!(runs.len(), 2);
        for run in runs {
            assert!(run["residual_rms"]["max"].as_f64().unwrap() < 2.0, "{run}");
            assert!(run["residual_without_phases_rms"]["mean"].as_f64().unwrap() > 100.0);
        }

        let point_m = distances_m(setup.config(), f64::from(setup.metadata.base_step_length_m))
            [compensation::Layout::of(setup.config(), &setup.metadata)
                .unwrap()
                .regular
                .start
                + 5];
        let distance = format!("{point_m:.4}");
        let temperature = run_on(&path, &["temperature-amplitude", "--distance-m", &distance]);
        let m = &temperature["measurement"];
        assert_eq!(m["profile"], "Profile1");
        let bins = m["bins"].as_array().unwrap();
        assert_eq!(bins.len(), 2);
        assert_eq!(bins[0]["temperature_c"], 30);
        assert_eq!(bins[1]["frames"], 30);
        let ratio = bins[1]["measured_ratio"].as_f64().unwrap();
        assert!((ratio - 0.8).abs() < 1e-3, "{ratio}");
        assert!(bins[1]["model_ratio"].as_f64().unwrap() < 1.0);
    }

    #[test]
    fn temperature_amplitude_reports_the_distance_of_the_subsweep() {
        let (setup, path) = loopback_recording("point.a121rec");
        // The regular subsweep starts below 0 with a step above 1, so a whole-sweep axis
        // of base steps would give another distance.
        let subsweep = &setup.config().subsweeps[1];
        assert!(
            subsweep.start_point < 0 && subsweep.step_length > 1,
            "{subsweep:?}"
        );
        let expected =
            f64::from(a121_dsp::axes::subsweep_distances_m(subsweep, &setup.metadata)[5]);

        let distance = format!("{expected:.4}");
        let temperature = run_on(&path, &["temperature-amplitude", "--distance-m", &distance]);
        let tracked = temperature["measurement"]["point_m"].as_f64().unwrap();
        assert!((tracked - expected).abs() < 1e-6, "{tracked} {expected}");
    }

    #[test]
    fn compensation_checks_need_a_loopback_subsweep() {
        let (_, path) = synthetic_recording("no-loopback.a121rec", 100);
        let cli =
            Cli::try_parse_from(["x", "--replay", path.to_str().unwrap(), "leakage-residual"])
                .unwrap();
        let mut source = open(&cli.source).unwrap();
        let result = run(&mut *source, &cli.source, &cli.measure, &cli.options);
        assert!(matches!(result, Err(Error::Format(_))));

        let (_, path) = loopback_recording("short.a121rec");
        let cli = Cli::try_parse_from([
            "x",
            "--replay",
            path.to_str().unwrap(),
            "--frames",
            "10",
            "coherent-background",
        ])
        .unwrap();
        let mut source = open(&cli.source).unwrap();
        let result = run(&mut *source, &cli.source, &cli.measure, &cli.options);
        assert!(matches!(result, Err(Error::Format(_))));

        let cli = Cli::try_parse_from([
            "x",
            "--replay",
            path.to_str().unwrap(),
            "coherent-background",
            "--restart",
        ])
        .unwrap();
        let mut source = open(&cli.source).unwrap();
        let result = run(&mut *source, &cli.source, &cli.measure, &cli.options);
        assert!(matches!(result, Err(Error::Unsupported(_))));
    }

    #[test]
    fn replay_cannot_calibrate_again() {
        let (_, path) = synthetic_recording("calibrate.a121rec", 50);
        let cli = Cli::try_parse_from([
            "x",
            "--replay",
            path.to_str().unwrap(),
            "calibration-repeatability",
            "--runs",
            "2",
        ])
        .unwrap();
        let mut source = open(&cli.source).unwrap();
        let result = run(&mut *source, &cli.source, &cli.measure, &cli.options);
        assert!(matches!(result, Err(Error::Unsupported(_))));
    }
}
