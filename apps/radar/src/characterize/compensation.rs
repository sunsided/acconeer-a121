//! Pure analysis of the compensation bench checks (roadmap M10): leakage residual,
//! coherent background residual and amplitude against temperature.
//!
//! The frames come from a session with a loopback point in subsweep 0 (see the
//! `loopback` preset). [`Layout`] finds the loopback point, the first regular subsweep and
//! a subsweep with the transmitter off; [`split`] turns a frame into a [`LoopbackFrame`].
//! The functions do no I/O, so the unit tests feed them synthetic frames.

use core::ops::Range;

use a121::{Frame, Iq, Metadata, Profile, SensorConfig};
use a121_dsp::compensation::{
    CoherentBackground, CompensationError, loopback_phases, subtract_leakage,
    temperature_adjustment_factors,
};
use num_complex::Complex64;
use serde::Serialize;

use super::analysis::count_to_f64;

/// Where the parts of a loopback session lie within a sweep.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Layout {
    /// Point of the loopback subsweep (subsweep 0, one point used).
    pub loopback: usize,
    /// Points of the first subsweep after it with the transmitter on and no loopback.
    pub regular: Range<usize>,
    /// Points of the first subsweep with the transmitter off, if any.
    pub tx_off: Option<Range<usize>>,
}

impl Layout {
    /// Returns the layout of `config`, or `None` if subsweep 0 is not a loopback or no
    /// regular subsweep follows it.
    #[must_use]
    pub fn of(config: &SensorConfig, metadata: &Metadata) -> Option<Self> {
        if !config.subsweeps.first()?.enable_loopback {
            return None;
        }

        let range = |index| subsweep_points(metadata, index);
        let find = |tx: bool| {
            config
                .subsweeps
                .iter()
                .enumerate()
                .skip(1)
                .find(|(_, s)| !s.enable_loopback && s.enable_tx == tx)
                .and_then(|(index, _)| range(index))
        };

        Some(Self {
            loopback: range(0)?.start,
            regular: find(true)?,
            tx_off: find(false),
        })
    }
}

/// A frame split into its loopback phases and its subsweeps.
#[derive(Debug, Clone, PartialEq)]
pub struct LoopbackFrame {
    /// Loopback phase of each sweep, in radians.
    pub phases: Vec<f64>,
    /// Points of the regular subsweep, sweep-major.
    pub regular: Vec<Complex64>,
    /// Points of the subsweep with the transmitter off, sweep-major. Empty without one.
    pub tx_off: Vec<Complex64>,
}

/// Splits `frame` along `layout`. Returns `None` if the sweeps are too short.
#[must_use]
pub fn split(frame: &Frame<'_>, layout: &Layout) -> Option<LoopbackFrame> {
    let points = |range: &Range<usize>| -> Option<Vec<Complex64>> {
        frame
            .sweeps()
            .map(|sweep| sweep.get(range.clone()))
            .collect::<Option<Vec<_>>>()
            .map(|sweeps| sweeps.concat().into_iter().map(to_complex).collect())
    };

    Some(LoopbackFrame {
        phases: loopback_phases(frame, layout.loopback)?,
        regular: points(&layout.regular)?,
        tx_off: layout.tx_off.as_ref().map_or(Some(Vec::new()), points)?,
    })
}

/// Returns the root mean square magnitude of `values`, or `None` if it is empty.
#[must_use]
pub fn rms(values: &[Complex64]) -> Option<f64> {
    (!values.is_empty()).then(|| {
        (values.iter().map(Complex64::norm_sqr).sum::<f64>() / count_to_f64(values.len())).sqrt()
    })
}

/// Residuals of a leakage subtraction, one entry per frame.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Residuals {
    /// RMS of the regular subsweep before the subtraction.
    pub raw: Vec<f64>,
    /// RMS after subtracting the leakage rotated by the loopback phases.
    pub with_phases: Vec<f64>,
    /// RMS after subtracting the leakage without the rotation.
    pub without_phases: Vec<f64>,
}

/// Subtracts the regular subsweep of the first frame, as the leakage, from each later
/// frame, with [`subtract_leakage`] and without the loopback rotation.
///
/// # Errors
///
/// Returns the errors of [`subtract_leakage`] for frames of different layouts.
pub fn leakage_residuals(frames: &[LoopbackFrame]) -> Result<Residuals, CompensationError> {
    let mut residuals = Residuals::default();
    let Some((first, rest)) = frames.split_first() else {
        return Ok(residuals);
    };

    for frame in rest {
        let mut rotated = frame.regular.clone();
        subtract_leakage(&mut rotated, &first.regular, &first.phases, &frame.phases)?;
        let mut plain = frame.regular.clone();
        subtract_leakage(&mut plain, &first.regular, &first.phases, &first.phases)?;

        residuals.raw.extend(rms(&frame.regular));
        residuals.with_phases.extend(rms(&rotated));
        residuals.without_phases.extend(rms(&plain));
    }

    Ok(residuals)
}

/// Records a [`CoherentBackground`] from `background` and subtracts it from each frame of
/// `test`. Returns the RMS per test frame, with and without loopback phases.
///
/// # Errors
///
/// Returns the errors of [`CoherentBackground`] for an empty `background` or frames of
/// different layouts.
pub fn background_residuals(
    background: &[LoopbackFrame],
    test: &[LoopbackFrame],
) -> Result<(Vec<f64>, Vec<f64>), CompensationError> {
    let mut with_phases = CoherentBackground::new();
    let mut without_phases = CoherentBackground::new();

    for frame in background {
        with_phases.add(&frame.regular, Some(&frame.phases))?;
        without_phases.add(&frame.regular, None)?;
    }

    let mut residuals = (Vec::new(), Vec::new());

    for frame in test {
        let mut values = frame.regular.clone();
        with_phases.subtract(&mut values, Some(&frame.phases))?;
        residuals.0.extend(rms(&values));

        let mut values = frame.regular.clone();
        without_phases.subtract(&mut values, None)?;
        residuals.1.extend(rms(&values));
    }

    Ok(residuals)
}

/// Mean amplitude of a reflector at one sensor temperature, against the temperature model.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TemperatureBin {
    /// Sensor temperature, in °C.
    pub temperature_c: i16,
    /// Number of frames at this temperature.
    pub frames: usize,
    /// Mean amplitude at the reflector.
    pub amplitude: f64,
    /// `amplitude` over the amplitude at the reference temperature.
    pub measured_ratio: f64,
    /// Signal factor of `temperature_adjustment_factors` from the reference temperature.
    pub model_ratio: f64,
}

/// Groups `(temperature, amplitude)` per frame by temperature, in rising order, and
/// compares each mean amplitude with the one at `reference_c` (default: the temperature of
/// the first frame).
///
/// Returns no bins if there is no frame at the reference temperature.
#[must_use]
pub fn temperature_bins(
    samples: &[(i16, f64)],
    reference_c: Option<i16>,
    profile: Profile,
) -> Vec<TemperatureBin> {
    let mut temperatures: Vec<i16> = samples.iter().map(|s| s.0).collect();
    temperatures.sort_unstable();
    temperatures.dedup();

    let mean_at = |t: i16| -> (usize, f64) {
        let values: Vec<f64> = samples.iter().filter(|s| s.0 == t).map(|s| s.1).collect();
        (
            values.len(),
            values.iter().sum::<f64>() / count_to_f64(values.len().max(1)),
        )
    };
    let Some(reference) = reference_c.or_else(|| samples.first().map(|s| s.0)) else {
        return Vec::new();
    };
    let (count, reference_amplitude) = mean_at(reference);

    if count == 0 {
        return Vec::new();
    }

    temperatures
        .into_iter()
        .map(|t| {
            let (frames, amplitude) = mean_at(t);
            TemperatureBin {
                temperature_c: t,
                frames,
                amplitude,
                measured_ratio: amplitude / reference_amplitude,
                model_ratio: temperature_adjustment_factors(
                    f64::from(reference),
                    f64::from(t),
                    profile,
                )
                .0,
            }
        })
        .collect()
}

/// Returns for each point of a sweep whether it measures the scene: a subsweep with the
/// transmitter on and no loopback.
#[must_use]
pub fn measured_points(config: &SensorConfig, metadata: &Metadata) -> Vec<bool> {
    let mut measured = vec![false; usize::try_from(metadata.sweep_data_length).unwrap_or(0)];

    for (index, subsweep) in config.subsweeps.iter().enumerate() {
        if let Some(range) = subsweep_points(metadata, index)
            && subsweep.enable_tx
            && !subsweep.enable_loopback
        {
            for point in measured.get_mut(range).into_iter().flatten() {
                *point = true;
            }
        }
    }

    measured
}

/// Returns the profile of the subsweep that holds point `point` of a sweep.
#[must_use]
pub fn profile_at(config: &SensorConfig, metadata: &Metadata, point: usize) -> Option<Profile> {
    config
        .subsweeps
        .iter()
        .enumerate()
        .find(|(index, _)| subsweep_points(metadata, *index).is_some_and(|r| r.contains(&point)))
        .map(|(_, subsweep)| subsweep.profile)
}

/// Returns the points of subsweep `index` within a sweep.
fn subsweep_points(metadata: &Metadata, index: usize) -> Option<Range<usize>> {
    let offset = usize::try_from(*metadata.subsweep_data_offset.get(index)?).ok()?;
    let length = usize::try_from(*metadata.subsweep_data_length.get(index)?).ok()?;

    Some(offset..offset.checked_add(length)?)
}

/// Converts a sample to a complex number.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

#[cfg(test)]
mod tests {
    use a121::SubsweepConfig;

    use super::*;

    /// Direct leakage of 3 points.
    const LEAKAGE: [Complex64; 3] = [
        Complex64::new(800.0, 200.0),
        Complex64::new(-300.0, 500.0),
        Complex64::new(60.0, -250.0),
    ];

    /// Returns a frame of 2 sweeps whose leakage and loopback point turn by `jitter`.
    fn jittered(jitter: [f64; 2]) -> LoopbackFrame {
        LoopbackFrame {
            phases: jitter.to_vec(),
            regular: jitter
                .iter()
                .flat_map(|&j| LEAKAGE.map(|l| l * Complex64::from_polar(1.0, j)))
                .collect(),
            tx_off: Vec::new(),
        }
    }

    #[test]
    fn rms_of_values() {
        assert_eq!(rms(&[]), None);
        let value = rms(&[Complex64::new(3.0, 4.0), Complex64::new(0.0, 0.0)]).unwrap();
        assert!((value - 12.5_f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn leakage_residual_vanishes_with_phases() {
        let frames = [
            jittered([0.1, 0.2]),
            jittered([1.4, -2.0]),
            jittered([0.1, 0.2]),
        ];
        let residuals = leakage_residuals(&frames).unwrap();
        assert_eq!(residuals.raw.len(), 2);
        assert!(residuals.with_phases.iter().all(|r| *r < 1e-9));
        // Without the rotation the jittered frame keeps a residual, the unjittered one not.
        assert!(residuals.without_phases[0] > 100.0);
        assert!(residuals.without_phases[1] < 1e-9);
        assert!(residuals.raw.iter().all(|r| *r > 100.0));
    }

    #[test]
    fn background_residual_with_and_without_phases() {
        let background = [jittered([0.0, 0.5]), jittered([2.0, 1.0])];
        let test = [jittered([-1.0, 3.0])];
        let (with_phases, without_phases) = background_residuals(&background, &test).unwrap();
        assert!(with_phases[0] < 1e-9, "{with_phases:?}");
        assert!(without_phases[0] > 100.0, "{without_phases:?}");
        assert_eq!(
            background_residuals(&[], &test),
            Err(CompensationError::NoBackground)
        );
    }

    #[test]
    fn temperature_bins_follow_the_reference() {
        let samples = [(30, 100.0), (30, 102.0), (40, 80.0), (20, 120.0)];
        let bins = temperature_bins(&samples, None, Profile::Profile1);
        let temperatures: Vec<i16> = bins.iter().map(|b| b.temperature_c).collect();
        assert_eq!(temperatures, [20, 30, 40]);
        assert_eq!(bins[1].frames, 2);
        assert!((bins[1].measured_ratio - 1.0).abs() < 1e-12);
        assert!((bins[1].model_ratio - 1.0).abs() < 1e-12);
        assert!((bins[2].measured_ratio - 80.0 / 101.0).abs() < 1e-12);
        // A warmer sensor gives less signal.
        assert!(bins[2].model_ratio < 1.0 && bins[0].model_ratio > 1.0);
        assert_eq!(temperature_bins(&samples, Some(25), Profile::Profile1), []);
        assert_eq!(temperature_bins(&[], None, Profile::Profile1), []);
    }

    /// Returns a config with a loopback point, 3 regular points and 3 points with the
    /// transmitter off, and its metadata.
    fn loopback_setup() -> (SensorConfig, Metadata) {
        let mut config = SensorConfig {
            sweeps_per_frame: 2,
            ..SensorConfig::default()
        };
        config.subsweeps.clear();
        let regular = SubsweepConfig {
            num_points: 3,
            profile: Profile::Profile1,
            ..SubsweepConfig::default()
        };
        for subsweep in [
            SubsweepConfig {
                num_points: 1,
                enable_loopback: true,
                profile: Profile::Profile4,
                ..SubsweepConfig::default()
            },
            regular,
            SubsweepConfig {
                enable_tx: false,
                ..regular
            },
        ] {
            config.subsweeps.push(subsweep).unwrap();
        }

        let metadata = Metadata {
            frame_data_length: 14,
            sweep_data_length: 7,
            subsweep_data_offset: [0, 1, 4].as_slice().try_into().unwrap(),
            subsweep_data_length: [1, 3, 3].as_slice().try_into().unwrap(),
            calibration_temperature: 25,
            base_step_length_m: 0.0025,
            max_sweep_rate: 1000.0,
            high_speed_mode: None,
            tick_period_us: 0,
        };

        (config, metadata)
    }

    #[test]
    fn layout_and_split_of_a_loopback_frame() {
        let (config, metadata) = loopback_setup();
        let layout = Layout::of(&config, &metadata).unwrap();
        assert_eq!(layout.loopback, 0);
        assert_eq!(layout.regular, 1..4);
        assert_eq!(layout.tx_off, Some(4..7));

        let data: Vec<Iq> = (0..14_i16)
            .map(|i| {
                if i % 7 == 0 {
                    Iq::new(0, i + 1)
                } else {
                    Iq::new(i, 0)
                }
            })
            .collect();
        let frame = Frame::with_metadata(&data, &metadata).unwrap();
        let split = split(&frame, &layout).unwrap();
        assert_eq!(split.phases.len(), 2);
        assert!((split.phases[0] - core::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let regular: Vec<f64> = split.regular.iter().map(|v| v.re).collect();
        assert_eq!(regular, [1.0, 2.0, 3.0, 8.0, 9.0, 10.0]);
        assert_eq!(split.tx_off.len(), 6);

        assert_eq!(
            measured_points(&config, &metadata),
            [false, true, true, true, false, false, false]
        );
        assert_eq!(profile_at(&config, &metadata, 2), Some(Profile::Profile1));
        assert_eq!(profile_at(&config, &metadata, 0), Some(Profile::Profile4));
        assert_eq!(profile_at(&config, &metadata, 7), None);

        let mut plain = config.clone();
        plain.subsweeps[0].enable_loopback = false;
        assert_eq!(Layout::of(&plain, &metadata), None);
    }
}
