//! Compensation of sensor effects in sparse IQ data: temperature, distance offset, direct
//! leakage and phase jitter.
//!
//! The techniques come from the Acconeer Python Exploration Tool 7.18.2 (Clear BSD,
//! Copyright Acconeer AB) and are described in Acconeer's public handbook page on loopback:
//!
//! - Temperature: [`temperature_adjustment_factors`] scales an amplitude recorded at one
//!   temperature to another, and a noise deviation recorded with the transmitter off
//!   (`get_temperature_adjustment_factors` of `algo._utils`).
//! - Distance offset: [`loopback_peak_location_m`] finds the envelope peak of a loopback
//!   frame of [`offset_sensor_config`], and [`distance_offset_m`] turns it into the offset
//!   to subtract from distances (`calculate_loopback_peak_location`, `get_distance_offset`).
//! - Phase jitter: the loopback signal does not leave the chip, so the surroundings do not
//!   change it. A change of its phase between sweeps is jitter of the sensor.
//!   [`loopback_phases`] reads the phase reference of each sweep, and
//!   [`align_to_loopback`] removes it from a value of the same sweep (the low frequency
//!   enhancement of `vibration._processor`).
//! - Direct leakage: [`CoherentBackground`] records the complex frame without targets
//!   (the direct leakage) with the loopback phases of that frame. Later frames subtract it,
//!   rotated by the phase jitter since the recording ([`subtract_leakage`], the close range
//!   measurement of `distance._processors`).
//!
//! `CoherentBackground` averages several frames, each one rotated to the loopback phases of
//! the first. The Python tool records a single frame, which gives the same result.
//!
//! Not here: IQ imbalance compensation and phase enhancement. The sensor software does
//! both when the subsweep config enables them (`iq_imbalance_compensation`,
//! `phase_enhancement`). Acconeer describes them only in words, without the coefficients.
//!
//! ```mermaid
//! flowchart LR
//!     Loopback[loopback point] --> Phases[phase per sweep]
//!     Calib[frame without targets] --> Background[CoherentBackground]
//!     Phases --> Background
//!     Frame --> Subtract[subtract rotated background]
//!     Background --> Subtract
//!     Phases --> Subtract
//!     Subtract --> Out[frame without direct leakage]
//! ```

use core::fmt;

use a121::{Frame, Iq};
use num_complex::Complex64;

use crate::algo::count_to_f64;
use crate::prelude::*;

pub use crate::algo::{
    distance_offset_m, signal_temperature_model_parameter, temperature_adjustment_factors,
};
pub use crate::distance::calibration::{loopback_peak_location_m, offset_sensor_config};

/// Error of a compensation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompensationError {
    /// The frame, the background and the phases do not have matching lengths.
    Length,
    /// The background has no frame yet.
    NoBackground,
    /// The background was recorded with loopback phases and the frame has none, or the
    /// other way around.
    Phases,
}

impl fmt::Display for CompensationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Length => "frame, background and phases have different lengths",
            Self::NoBackground => "the background has no frame",
            Self::Phases => "background and frame differ in having loopback phases",
        })
    }
}

impl core::error::Error for CompensationError {}

/// Returns the phase of point `point` in each sweep of `frame`, in radians.
///
/// With a loopback point, this is the phase reference of each sweep. Returns `None` if the
/// sweeps have no point `point`.
#[must_use]
pub fn loopback_phases(frame: &Frame<'_>, point: usize) -> Option<Vec<f64>> {
    frame
        .sweeps()
        .map(|sweep| sweep.get(point).map(|&iq| to_complex(iq).arg()))
        .collect()
}

/// Returns `value` with the phase of `loopback` removed.
///
/// `loopback` is the loopback point of the same sweep. The magnitude of `value` stays.
#[must_use]
pub fn align_to_loopback(value: Complex64, loopback: Complex64) -> Complex64 {
    value * Complex64::from_polar(1.0, -loopback.arg())
}

/// Subtracts the direct leakage from a frame, rotated by the phase jitter of each sweep.
///
/// `frame` and `leakage` are sweep-major with the same length. `reference_phases` are the
/// loopback phases at the recording of `leakage` and `phases` those of `frame`, one per
/// sweep. Sweep `i` subtracts `leakage_i · exp(-j (reference_i - phase_i))`.
///
/// # Errors
///
/// Returns [`CompensationError::Length`] if the lengths do not match or the frame does not
/// split into one sweep per phase.
pub fn subtract_leakage(
    frame: &mut [Complex64],
    leakage: &[Complex64],
    reference_phases: &[f64],
    phases: &[f64],
) -> Result<(), CompensationError> {
    let points = sweep_points(frame.len(), phases.len())?;

    if leakage.len() != frame.len() || reference_phases.len() != phases.len() {
        return Err(CompensationError::Length);
    }

    for ((values, leak), (&reference, &phase)) in frame
        .chunks_mut(points)
        .zip(leakage.chunks(points))
        .zip(reference_phases.iter().zip(phases))
    {
        let rotation = Complex64::from_polar(1.0, -(reference - phase));

        for (value, &l) in values.iter_mut().zip(leak) {
            *value -= l * rotation;
        }
    }

    Ok(())
}

/// Returns the points per sweep of a sweep-major frame of `len` values and `sweeps` sweeps.
fn sweep_points(len: usize, sweeps: usize) -> Result<usize, CompensationError> {
    if sweeps == 0 || len == 0 || !len.is_multiple_of(sweeps) {
        return Err(CompensationError::Length);
    }

    Ok(len / sweeps)
}

/// Coherent estimate of the static background of a frame, for example the direct leakage,
/// and its subtraction.
///
/// Record frames without targets with [`add`](Self::add), then remove the background from
/// later frames with [`subtract`](Self::subtract). Pass loopback phases (see
/// [`loopback_phases`]) to both, or to neither: with phases, the background follows the
/// phase jitter of the sensor.
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CoherentBackground {
    /// Sum of the recorded frames, rotated to the reference phases. Sweep-major.
    sum: Vec<Complex64>,
    /// Mean of the recorded frames (`sum` divided by `frames`), kept so that
    /// [`Self::subtract`] does not allocate per frame.
    mean: Vec<Complex64>,
    /// Loopback phases of the first recorded frame, one per sweep.
    reference_phases: Option<Vec<f64>>,
    /// Number of recorded frames.
    frames: usize,
}

impl CoherentBackground {
    /// Creates an empty background.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates a background from a stored estimate and its loopback phases, as the
    /// calibration context of the distance detector holds them.
    #[must_use]
    pub fn from_estimate(estimate: Vec<Complex64>, reference_phases: Option<Vec<f64>>) -> Self {
        let frames = usize::from(!estimate.is_empty());

        Self {
            mean: estimate.clone(),
            sum: estimate,
            reference_phases,
            frames,
        }
    }

    /// Adds a frame without targets, sweep-major, with its loopback phases.
    ///
    /// # Errors
    ///
    /// Returns [`CompensationError::Length`] if the frame does not match the earlier frames
    /// or its phases, and [`CompensationError::Phases`] if only some frames have phases.
    pub fn add(
        &mut self,
        frame: &[Complex64],
        phases: Option<&[f64]>,
    ) -> Result<(), CompensationError> {
        if self.frames == 0 {
            if let Some(phases) = phases {
                sweep_points(frame.len(), phases.len())?;
            }
            self.sum = frame.to_vec();
            self.reference_phases = phases.map(<[f64]>::to_vec);
            self.frames = 1;
            self.update_mean();
            return Ok(());
        }

        if frame.len() != self.sum.len() {
            return Err(CompensationError::Length);
        }

        match (self.reference_phases.as_deref(), phases) {
            (None, None) => {
                for (s, &v) in self.sum.iter_mut().zip(frame) {
                    *s += v;
                }
            }
            (Some(reference), Some(phases)) => {
                // Rotating by -(phase - reference) is subtracting the rotated negative frame.
                let negated: Vec<Complex64> = frame.iter().map(|v| -v).collect();
                subtract_leakage(&mut self.sum, &negated, phases, reference)?;
            }
            _ => return Err(CompensationError::Phases),
        }

        self.frames += 1;
        self.update_mean();
        Ok(())
    }

    /// Recomputes the mean after a frame was added.
    fn update_mean(&mut self) {
        let count = count_to_f64(self.frames.max(1));

        self.mean.clear();
        self.mean.extend(self.sum.iter().map(|v| v / count));
    }

    /// Returns the number of recorded frames.
    #[must_use]
    pub fn num_frames(&self) -> usize {
        self.frames
    }

    /// Returns the background estimate at the reference phases: the mean of the recorded
    /// frames, sweep-major. Empty before the first frame.
    #[must_use]
    pub fn estimate(&self) -> Vec<Complex64> {
        self.mean.clone()
    }

    /// Returns the loopback phases that the estimate refers to.
    #[must_use]
    pub fn reference_phases(&self) -> Option<&[f64]> {
        self.reference_phases.as_deref()
    }

    /// Subtracts the background from a frame, sweep-major, with the loopback phases of the
    /// frame.
    ///
    /// # Errors
    ///
    /// Returns [`CompensationError::NoBackground`] before the first recorded frame,
    /// [`CompensationError::Length`] if the frame does not match the background, and
    /// [`CompensationError::Phases`] if only one of background and frame has phases.
    pub fn subtract(
        &self,
        frame: &mut [Complex64],
        phases: Option<&[f64]>,
    ) -> Result<(), CompensationError> {
        if self.frames == 0 {
            return Err(CompensationError::NoBackground);
        }

        if frame.len() != self.sum.len() {
            return Err(CompensationError::Length);
        }

        let estimate = &self.mean;

        match (self.reference_phases.as_deref(), phases) {
            (None, None) => {
                for (v, &b) in frame.iter_mut().zip(estimate) {
                    *v -= b;
                }
                Ok(())
            }
            (Some(reference), Some(phases)) => subtract_leakage(frame, estimate, reference, phases),
            _ => Err(CompensationError::Phases),
        }
    }
}

/// Converts a sample to a complex number.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Leakage of 2 sweeps with 3 points.
    const LEAKAGE: [Complex64; 6] = [
        Complex64::new(100.0, 20.0),
        Complex64::new(-40.0, 60.0),
        Complex64::new(5.0, -30.0),
        Complex64::new(90.0, 25.0),
        Complex64::new(-35.0, 55.0),
        Complex64::new(8.0, -28.0),
    ];

    /// Returns the leakage rotated by `phases - reference` per sweep.
    fn rotated(reference: &[f64], phases: &[f64]) -> Vec<Complex64> {
        LEAKAGE
            .chunks(3)
            .zip(reference.iter().zip(phases))
            .flat_map(|(sweep, (r, p))| {
                sweep
                    .iter()
                    .map(move |l| l * Complex64::from_polar(1.0, p - r))
            })
            .collect()
    }

    #[test]
    fn subtraction_follows_phase_jitter() {
        let reference = [0.3, -1.2];
        let phases = [0.9, 2.5];
        let mut frame = rotated(&reference, &phases);
        subtract_leakage(&mut frame, &LEAKAGE, &reference, &phases).unwrap();
        assert!(frame.iter().all(|v| v.norm() < 1e-9), "{frame:?}");
    }

    #[test]
    fn averaged_background_cancels_jittered_leakage() {
        let reference = [0.3, -1.2];
        let mut background = CoherentBackground::new();
        for phases in [[0.3, -1.2], [1.0, 0.4], [-2.0, 3.0]] {
            background
                .add(&rotated(&reference, &phases), Some(&phases))
                .unwrap();
        }
        assert_eq!(background.num_frames(), 3);

        let phases = [2.2, -0.7];
        let mut frame = rotated(&reference, &phases);
        background.subtract(&mut frame, Some(&phases)).unwrap();
        assert!(frame.iter().all(|v| v.norm() < 1e-9), "{frame:?}");
    }

    #[test]
    fn background_without_phases_is_the_mean() {
        let mut background = CoherentBackground::new();
        background.add(&LEAKAGE, None).unwrap();
        let doubled: Vec<Complex64> = LEAKAGE.iter().map(|v| v * 3.0).collect();
        background.add(&doubled, None).unwrap();
        let mut frame = LEAKAGE.map(|v| v * 2.0);
        background.subtract(&mut frame, None).unwrap();
        assert!(frame.iter().all(|v| v.norm() < 1e-9));
    }

    #[test]
    fn mismatches_are_errors() {
        let mut empty = [Complex64::default(); 6];
        assert_eq!(
            CoherentBackground::new().subtract(&mut empty, None),
            Err(CompensationError::NoBackground)
        );

        let mut background = CoherentBackground::new();
        background.add(&LEAKAGE, Some(&[0.0, 0.0])).unwrap();
        assert_eq!(
            background.add(&LEAKAGE, None),
            Err(CompensationError::Phases)
        );
        assert_eq!(
            background.add(&LEAKAGE[..3], Some(&[0.0, 0.0])),
            Err(CompensationError::Length)
        );
        assert_eq!(
            background.subtract(&mut empty, Some(&[0.0, 0.0, 0.0])),
            Err(CompensationError::Length)
        );
    }

    #[test]
    fn loopback_alignment_removes_phase() {
        let loopback = Complex64::from_polar(7.0, 1.1);
        let value = Complex64::from_polar(3.0, 0.4);
        let aligned = align_to_loopback(value, loopback);
        assert!((aligned - Complex64::from_polar(3.0, -0.7)).norm() < 1e-12);
    }

    #[test]
    fn loopback_phases_per_sweep() {
        let data = [
            Iq { re: 1, im: 0 },
            Iq { re: 5, im: 5 },
            Iq { re: 0, im: 2 },
            Iq { re: 1, im: 1 },
        ];
        let frame = Frame::new(&data, 2).unwrap();
        let phases = loopback_phases(&frame, 0).unwrap();
        assert!((phases[0]).abs() < 1e-12);
        assert!((phases[1] - core::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!(loopback_phases(&frame, 2).is_none());
    }
}
