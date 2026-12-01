//! Thresholds of the distance processor: CFAR, fixed amplitude, fixed strength, recorded.
//!
//! Port of the threshold methods of `acconeer.exptool.a121.algo.distance._processors`
//! (Clear BSD, Copyright Acconeer AB).

use a121::Profile;

use super::{
    Geometry, ProcessorConfig, ProcessorContext, ThresholdMethod, bg_noise_std,
    cfar_guard_half_length, cfar_window_length, subsweep_of_distance,
};
use crate::algo::strength::{StrengthParams, strength_to_amplitude};
use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, count_to_f64, envelope_fwhm_m, temperature_adjustment_factors,
    trunc_to_i64,
};
use crate::distance::DistanceError;
use crate::prelude::*;

/// Number of profile 1 envelope widths in which CFAR looks only away from the sensor.
const ONE_SIDED_ENVELOPE_WIDTHS: f64 = 3.0;

/// Threshold state of a processor in distance estimation mode.
#[derive(Debug, Clone)]
pub(super) enum Threshold {
    /// A fixed threshold per point: fixed amplitude or fixed strength.
    Fixed(Vec<f64>),
    /// CFAR from the envelope of each frame.
    Cfar(Cfar),
    /// The recorded threshold, compensated for temperature.
    Recorded(Recorded),
}

/// State of the CFAR threshold.
#[derive(Debug, Clone)]
pub(super) struct Cfar {
    /// Noise deviation per cropped point, from the noise calibration (0 without it).
    abs_noise: Vec<f64>,
    /// Number of points of each window.
    window: usize,
    /// `window + guard_half`: points without a threshold at each end.
    pub(super) margin: usize,
    /// Points from the start that use only the window away from the sensor.
    one_sided: Option<usize>,
    /// Standard deviations of noise above the mean.
    num_stds: f64,
}

/// State of the recorded threshold.
#[derive(Debug, Clone)]
pub(super) struct Recorded {
    /// Recorded mean envelope.
    mean_sweep: Vec<f64>,
    /// Recorded relative deviation per range subsweep.
    noise_std: Vec<f64>,
    /// Noise deviation with the transmitter off, per range subsweep.
    bg_noise_std: Vec<f64>,
    /// Sensor temperature at the recording, in degrees Celsius.
    reference_temperature: f64,
    /// Profile of the range subsweeps.
    profile: Profile,
    /// Standard deviations above the mean.
    num_stds: f64,
}

/// Returns the CFAR margin in points of `step_length`: window plus guard half length.
pub(crate) fn cfar_margin(profile: Profile, step_length: u16) -> usize {
    cfar_window_length(profile, step_length) + cfar_guard_half_length(profile, step_length)
}

impl Threshold {
    /// Creates the threshold of the configured method.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::MissingContext`] if the fixed strength or recorded method
    /// lacks its calibration values.
    pub(super) fn new(
        config: &ProcessorConfig,
        context: &ProcessorContext,
        geometry: &Geometry,
        num_stds: f64,
    ) -> Result<Self, DistanceError> {
        Ok(match config.threshold_method {
            ThresholdMethod::FixedAmplitude => Self::Fixed(vec![
                config.fixed_threshold_value;
                geometry.num_points_cropped
            ]),
            ThresholdMethod::FixedStrength => Self::Fixed(fixed_strength_threshold(
                config,
                geometry,
                bg_noise_std(context, geometry)?,
            )),
            ThresholdMethod::Cfar => Self::Cfar(Cfar::new(context, geometry, num_stds)),
            ThresholdMethod::Recorded => {
                Self::Recorded(Recorded::new(context, geometry, num_stds)?)
            }
        })
    }

    /// Returns the threshold for one envelope.
    pub(super) fn update(
        &self,
        abs_sweep: &[f64],
        temperature: i16,
        geometry: &Geometry,
    ) -> Vec<f64> {
        match self {
            Self::Fixed(threshold) => threshold.clone(),
            Self::Cfar(cfar) => cfar.threshold(abs_sweep),
            Self::Recorded(recorded) => recorded.threshold(f64::from(temperature), geometry),
        }
    }
}

/// Returns the amplitude that a reflector of the configured strength has at each point.
fn fixed_strength_threshold(
    config: &ProcessorConfig,
    geometry: &Geometry,
    bg_noise_std: &[f64],
) -> Vec<f64> {
    (0..geometry.num_points_cropped)
        .map(|i| {
            let point = f64::from(geometry.start_point_cropped)
                + count_to_f64(i) * f64::from(geometry.step_length);
            let distance_m = point * APPROX_BASE_STEP_LENGTH_M;

            if distance_m <= 0.0 {
                return 0.0;
            }

            let index = subsweep_of_distance(&geometry.subsweeps, distance_m);
            let params = StrengthParams {
                profile: geometry.profile,
                step_length: geometry.step_length,
                hwaas: geometry.subsweeps[index].hwaas,
                bg_noise_std: bg_noise_std[index],
            };

            strength_to_amplitude(
                &params,
                config.fixed_strength_threshold_value,
                distance_m,
                config.reflector_shape,
            )
        })
        .collect()
}

/// Returns `values[start..end]` with both bounds clamped to the slice, like a numpy slice.
fn clamped<T>(values: &mut [T], start: usize, end: usize) -> &mut [T] {
    let end = end.min(values.len());
    let start = start.min(end);

    &mut values[start..end]
}

impl Cfar {
    /// Creates the CFAR state.
    fn new(context: &ProcessorContext, geometry: &Geometry, num_stds: f64) -> Self {
        let mut abs_noise = vec![0.0; geometry.num_points_cropped];
        let breakpoints = &geometry.subsweep_breakpoints;

        // The Python tool indexes the cropped noise with the uncropped breakpoints. Kept.
        for (i, &std) in context.bg_noise_std.iter().flatten().enumerate() {
            if let (Some(&start), Some(&end)) = (breakpoints.get(i), breakpoints.get(i + 1)) {
                clamped(&mut abs_noise, start, end).fill(std);
            }
        }

        let (profile, step) = (geometry.profile, geometry.step_length);
        let margin = cfar_margin(profile, step);

        Self {
            abs_noise,
            window: cfar_window_length(profile, step),
            margin,
            one_sided: one_sided_breakpoint(geometry, margin),
            num_stds,
        }
    }

    /// Returns the CFAR threshold of one envelope. Points in the margins are NaN.
    ///
    /// The threshold of a point is the mean of the two windows at `guard_half` points to
    /// its left and right, plus the noise. Close to the sensor, only the right window
    /// counts, so the direct leakage does not raise the threshold.
    fn threshold(&self, abs_sweep: &[f64]) -> Vec<f64> {
        let n = abs_sweep.len();
        let mut threshold = vec![f64::NAN; n];
        let inner = n.saturating_sub(2 * self.margin);

        if inner > 0 {
            let window = count_to_f64(self.window);
            let means: Vec<f64> = abs_sweep
                .windows(self.window)
                .map(|w| w.iter().sum::<f64>() / window)
                .collect();
            let right_start = means.len() - inner;

            for i in 0..inner {
                let left = if self.one_sided.is_some_and(|b| i < b) {
                    0.0
                } else {
                    means[i] / 2.0
                };
                threshold[self.margin + i] = left + means[right_start + i] / 2.0;
            }
        }

        for (t, noise) in threshold.iter_mut().zip(&self.abs_noise) {
            *t += noise * self.num_stds;
        }

        threshold
    }
}

/// Returns the number of points from the start that use one-sided CFAR, or `None`.
///
/// One-sided CFAR covers 3 envelope widths of profile 1 plus the CFAR margin, counted from
/// the sensor.
fn one_sided_breakpoint(geometry: &Geometry, margin: usize) -> Option<usize> {
    let leakage_points = (envelope_fwhm_m(Profile::Profile1) * ONE_SIDED_ENVELOPE_WIDTHS
        / APPROX_BASE_STEP_LENGTH_M)
        .round_ties_even();
    let limit = trunc_to_i64(leakage_points) + i64::try_from(margin).unwrap_or(i64::MAX);
    let start = i64::from(geometry.start_point);

    if limit < start {
        return None;
    }

    let points = (limit - start).div_euclid(i64::from(geometry.step_length)) + 1;

    usize::try_from(points).ok()
}

impl Recorded {
    /// Creates the recorded threshold from the context.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::MissingContext`] if a recorded value is missing or its
    /// length does not match the geometry.
    fn new(
        context: &ProcessorContext,
        geometry: &Geometry,
        num_stds: f64,
    ) -> Result<Self, DistanceError> {
        let (Some(mean_sweep), Some(noise_std), Some(reference_temperature)) = (
            context.recorded_threshold_mean_sweep.clone(),
            context.recorded_threshold_noise_std.clone(),
            context.reference_temperature,
        ) else {
            return Err(DistanceError::MissingContext);
        };

        if mean_sweep.len() != geometry.num_points_cropped
            || noise_std.len() != geometry.subsweeps.len()
        {
            return Err(DistanceError::MissingContext);
        }

        Ok(Self {
            mean_sweep,
            noise_std,
            bg_noise_std: bg_noise_std(context, geometry)?.to_vec(),
            reference_temperature: f64::from(reference_temperature),
            profile: geometry.profile,
            num_stds,
        })
    }

    /// Returns the recorded threshold at the sensor temperature `temperature`.
    ///
    /// The mean envelope scales with the signal temperature model. Each subsweep adds its
    /// deviation: the transmitter-off noise and the recorded relative deviation together.
    fn threshold(&self, temperature: f64, geometry: &Geometry) -> Vec<f64> {
        let (signal_factor, noise_factor) =
            temperature_adjustment_factors(self.reference_temperature, temperature, self.profile);
        let mut threshold: Vec<f64> = self.mean_sweep.iter().map(|m| m * signal_factor).collect();
        let breakpoints = &geometry.subsweep_breakpoints;
        let margin = geometry.filter_margin;

        for (i, (&tx_off, &recorded)) in self.bg_noise_std.iter().zip(&self.noise_std).enumerate() {
            let (Some(&start), Some(&end)) = (breakpoints.get(i), breakpoints.get(i + 1)) else {
                continue;
            };

            for t in clamped(
                &mut threshold,
                start.saturating_sub(margin),
                end.saturating_sub(margin),
            ) {
                let deviation =
                    (noise_factor * tx_off * tx_off + *t * *t * recorded * recorded).sqrt();
                *t += deviation * self.num_stds;
            }
        }

        threshold
    }
}
