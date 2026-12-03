//! Pure analysis functions of the characterization: statistics, range profile, peak,
//! noise floor, phase noise and frame timing.
//!
//! The functions do no I/O, so the unit tests feed them synthetic frames.

use core::f64::consts::TAU;

use a121::{Frame, TickUnwrapper};
use a121_dsp::algo::{self, PERCEIVED_WAVELENGTH_M};
use serde::Serialize;

/// Summary statistics of a series of values.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Stats {
    /// Number of values. Always 1 or more.
    pub count: usize,
    /// Arithmetic mean.
    pub mean: f64,
    /// Sample standard deviation (divisor `count - 1`). 0 for one value.
    pub std: f64,
    /// Smallest value.
    pub min: f64,
    /// Largest value.
    pub max: f64,
}

impl Stats {
    /// Returns the statistics of `values`.
    ///
    /// Returns `None` if `values` is empty or holds a value that is not finite, so a NaN
    /// never reaches the report.
    #[must_use]
    pub fn of(values: &[f64]) -> Option<Self> {
        if values.is_empty() || !values.iter().all(|v| v.is_finite()) {
            return None;
        }

        let n = count_to_f64(values.len());
        let mean = values.iter().sum::<f64>() / n;
        let variance = if values.len() > 1 {
            values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (n - 1.0)
        } else {
            0.0
        };

        Some(Self {
            count: values.len(),
            mean,
            std: variance.sqrt(),
            min: values.iter().copied().fold(f64::INFINITY, f64::min),
            max: values.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        })
    }

    /// Returns the peak-to-peak range `max - min`.
    #[must_use]
    pub fn range(&self) -> f64 {
        self.max - self.min
    }
}

/// The coherent range profile of one frame: the mean sweep, as amplitude and phase.
#[derive(Debug, Clone, PartialEq)]
pub struct Profile {
    /// Magnitude of the mean sweep per point, in sensor units.
    pub amplitudes: Vec<f64>,
    /// Phase of the mean sweep per point, in radians (`-π..=π`).
    pub phases: Vec<f64>,
}

/// Returns the coherent range profile of `frame`: the mean of all sweeps per point.
#[must_use]
pub fn profile(frame: &Frame<'_>) -> Profile {
    let mut sums = vec![(0.0_f64, 0.0_f64); frame.sweep_len()];

    for sweep in frame.sweeps() {
        for (sum, iq) in sums.iter_mut().zip(sweep) {
            sum.0 += f64::from(iq.re);
            sum.1 += f64::from(iq.im);
        }
    }

    let sweeps = count_to_f64(frame.num_sweeps().max(1));
    let (amplitudes, phases) = sums
        .iter()
        .map(|&(re, im)| (re.hypot(im) / sweeps, im.atan2(re)))
        .unzip();

    Profile { amplitudes, phases }
}

/// Returns the index of the largest amplitude within `half_width_m` of `center_m`.
///
/// `distances_m` holds the distance of each point. `None` for `center_m` searches all
/// points. Returns `None` if no point is in the window.
#[must_use]
pub fn peak_index(
    amplitudes: &[f64],
    distances_m: &[f64],
    center_m: Option<f64>,
    half_width_m: f64,
) -> Option<usize> {
    amplitudes
        .iter()
        .zip(distances_m)
        .enumerate()
        .filter(|(_, (_, d))| center_m.is_none_or(|c| (*d - c).abs() <= half_width_m))
        .max_by(|(_, (a, _)), (_, (b, _))| a.total_cmp(b))
        .map(|(index, _)| index)
}

/// Interpolates the peak at `index` with a parabola through it and its two neighbors.
///
/// Returns the distance in meters and the amplitude of the vertex. The vertex offset is
/// limited to half a point, so a point that is not a local maximum does not extrapolate.
/// A point at the edge of the sweep, or without a maximum (flat or convex), gives its own
/// distance and amplitude. Returns `None` if `index` is outside the sweep.
#[must_use]
pub fn interpolate_peak(
    amplitudes: &[f64],
    distances_m: &[f64],
    index: usize,
) -> Option<(f64, f64)> {
    let (&y1, &d1) = (amplitudes.get(index)?, distances_m.get(index)?);
    let neighbors = index.checked_sub(1).and_then(|before| {
        let after = index + 1;
        Some((
            *amplitudes.get(before)?,
            *amplitudes.get(after)?,
            *distances_m.get(before)?,
            *distances_m.get(after)?,
        ))
    });

    let Some((y0, y2, d0, d2)) = neighbors else {
        return Some((d1, y1));
    };

    let curvature = y0 - 2.0 * y1 + y2;
    if curvature >= 0.0 {
        return Some((d1, y1));
    }

    let offset = (0.5 * (y0 - y2) / curvature).clamp(-0.5, 0.5);
    // The step to the neighbor can change at a subsweep border, so each side uses its own.
    let step = if offset < 0.0 { d1 - d0 } else { d2 - d1 };

    Some((d1 + offset * step, y1 - 0.25 * (y0 - y2) * offset))
}

/// Returns the noise floor: the median amplitude of the points farther than `guard_m`
/// from `peak_m`.
///
/// Returns `None` if no point is outside the guard.
#[must_use]
pub fn noise_floor(
    amplitudes: &[f64],
    distances_m: &[f64],
    peak_m: f64,
    guard_m: f64,
) -> Option<f64> {
    let mut away: Vec<f64> = amplitudes
        .iter()
        .zip(distances_m)
        .filter(|(_, d)| (*d - peak_m).abs() > guard_m)
        .map(|(a, _)| *a)
        .collect();

    median(&mut away)
}

/// Returns the median of `values`, the mean of the two middle values for an even count.
///
/// Sorts `values` in place. Returns `None` if it is empty.
fn median(values: &mut [f64]) -> Option<f64> {
    values.sort_by(f64::total_cmp);
    let middle = values.len() / 2;

    if values.len().is_multiple_of(2) {
        Some((values.get(middle.checked_sub(1)?)? + values.get(middle)?) / 2.0)
    } else {
        values.get(middle).copied()
    }
}

/// Returns the signal-to-noise ratio of two amplitudes, in dB (`20 log10(peak / noise)`).
///
/// Returns `None` if `noise` is not positive or the result is not finite.
#[must_use]
pub fn snr_db(peak: f64, noise: f64) -> Option<f64> {
    let snr = 20.0 * (peak / noise).log10();

    (noise > 0.0 && snr.is_finite()).then_some(snr)
}

/// Returns the sample standard deviation of a phase series after unwrapping, in radians.
///
/// The series is unwrapped like `numpy.unwrap`, so a step of more than π between two
/// frames counts as the shorter way around. Slow drift (for example from temperature) is
/// part of the result. Returns `None` for an empty series.
#[must_use]
pub fn phase_std_rad(phases: &[f64]) -> Option<f64> {
    let mut unwrapped = phases.to_vec();
    algo::unwrap(&mut unwrapped);

    Stats::of(&unwrapped).map(|stats| stats.std)
}

/// Converts a phase change to the radial displacement of the reflector, in meters.
///
/// One phase turn is [`PERCEIVED_WAVELENGTH_M`] of radial motion.
#[must_use]
pub fn displacement_m(phase_rad: f64) -> f64 {
    phase_rad / TAU * PERCEIVED_WAVELENGTH_M
}

/// Returns the time of each tick relative to the first tick, in seconds.
///
/// The ticks wrap at 2³², and [`TickUnwrapper`] removes the wraps. `ticks_per_second`
/// of 0 counts as 1.
#[must_use]
pub fn tick_times_s(ticks: &[u32], ticks_per_second: u32) -> Vec<f64> {
    let mut unwrapper = TickUnwrapper::new();
    let ticks: Vec<u64> = ticks.iter().map(|&tick| unwrapper.unwrap(tick)).collect();
    let first = ticks.first().copied().unwrap_or_default();
    let rate = f64::from(ticks_per_second.max(1));

    ticks
        .iter()
        .map(|&tick| ticks_to_f64(tick.saturating_sub(first)) / rate)
        .collect()
}

/// Returns the differences between consecutive times.
#[must_use]
pub fn intervals(times: &[f64]) -> Vec<f64> {
    times.windows(2).map(|pair| pair[1] - pair[0]).collect()
}

/// Returns the number of intervals longer than 1.5 times the median interval.
///
/// Each long interval is a gap of one lost frame or more.
#[must_use]
pub fn long_gaps(intervals: &[f64]) -> usize {
    let Some(median) = median(&mut intervals.to_vec()) else {
        return 0;
    };

    intervals.iter().filter(|&&i| i > 1.5 * median).count()
}

/// Returns, per frame, the host receive time minus the sensor tick time, both relative to
/// the first frame.
///
/// The spread of the result is the jitter of the host-side delivery latency. A slope is a
/// drift between the host clock and the sensor clock. The two slices pair by index; the
/// result has the length of the shorter one.
#[must_use]
pub fn clock_offsets(host_times: &[f64], sensor_times: &[f64]) -> Vec<f64> {
    let host_first = host_times.first().copied().unwrap_or_default();
    let sensor_first = sensor_times.first().copied().unwrap_or_default();

    host_times
        .iter()
        .zip(sensor_times)
        .map(|(host, sensor)| (host - host_first) - (sensor - sensor_first))
        .collect()
}

/// Converts a count to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "counts of frames and points stay far below 2^53, which is exact in f64"
)]
pub(super) fn count_to_f64(n: usize) -> f64 {
    n as f64
}

/// Converts a tick span to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "tick spans of one run stay far below 2^53, which is exact in f64"
)]
fn ticks_to_f64(ticks: u64) -> f64 {
    ticks as f64
}

#[cfg(test)]
mod tests {
    use core::f64::consts::PI;

    use a121::Iq;

    use super::*;

    /// Builds a frame of `sweeps` equal sweeps with a reflector of `amplitude` at point
    /// `at` and phase `phase`, over a constant background of 1.
    fn reflector_frame(
        points: usize,
        sweeps: usize,
        at: usize,
        amplitude: f64,
        phase: f64,
    ) -> Vec<Iq> {
        let sweep: Vec<Iq> = (0..points)
            .map(|point| {
                let (a, p) = if point == at {
                    (amplitude, phase)
                } else {
                    (1.0, 0.0)
                };
                iq(a * p.cos(), a * p.sin())
            })
            .collect();

        sweep.repeat(sweeps)
    }

    /// Rounds a complex value to an IQ sample.
    #[expect(
        clippy::cast_possible_truncation,
        reason = "test values stay far inside i16"
    )]
    fn iq(re: f64, im: f64) -> Iq {
        Iq::new(re.round() as i16, im.round() as i16)
    }

    #[test]
    fn stats_of_a_series() {
        let stats = Stats::of(&[1.0, 2.0, 3.0, 4.0]).unwrap();
        assert_eq!(stats.count, 4);
        assert!((stats.mean - 2.5).abs() < 1e-12);
        assert!((stats.std - (5.0_f64 / 3.0).sqrt()).abs() < 1e-12);
        assert!((stats.range() - 3.0).abs() < 1e-12);
        assert_eq!(Stats::of(&[7.0]).unwrap().std, 0.0);
        assert_eq!(Stats::of(&[]), None);
        assert_eq!(Stats::of(&[1.0, f64::NAN]), None);
    }

    #[test]
    fn profile_finds_amplitude_and_phase() {
        let data = reflector_frame(10, 4, 6, 1000.0, 0.5);
        let frame = Frame::new(&data, 10).unwrap();
        let profile = profile(&frame);

        assert!((profile.amplitudes[6] - 1000.0).abs() < 1.0);
        assert!((profile.phases[6] - 0.5).abs() < 1e-2);
        assert!((profile.amplitudes[0] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn peak_respects_the_window() {
        let amplitudes = [9.0, 1.0, 2.0, 5.0, 2.0, 1.0];
        let distances = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
        assert_eq!(peak_index(&amplitudes, &distances, None, 0.0), Some(0));
        assert_eq!(
            peak_index(&amplitudes, &distances, Some(0.45), 0.1),
            Some(3)
        );
        assert_eq!(peak_index(&amplitudes, &distances, Some(2.0), 0.1), None);
    }

    #[test]
    fn interpolation_finds_the_parabola_vertex() {
        // y = 10 - (x - 3.25)², sampled at x = 2, 3, 4; distance = x / 10.
        let f = |x: f64| 10.0 - (x - 3.25).powi(2);
        let amplitudes = [f(2.0), f(3.0), f(4.0)];
        let distances = [0.2, 0.3, 0.4];
        let (distance, amplitude) = interpolate_peak(&amplitudes, &distances, 1).unwrap();
        assert!((distance - 0.325).abs() < 1e-12);
        assert!((amplitude - 10.0).abs() < 1e-12);
    }

    #[test]
    fn interpolation_keeps_edges_and_flat_tops() {
        let distances = [0.2, 0.3, 0.4];
        assert_eq!(
            interpolate_peak(&[5.0, 1.0, 0.0], &distances, 0),
            Some((0.2, 5.0))
        );
        assert_eq!(
            interpolate_peak(&[1.0, 1.0, 1.0], &distances, 1),
            Some((0.3, 1.0))
        );
        assert_eq!(interpolate_peak(&[1.0, 1.0, 1.0], &distances, 3), None);
    }

    #[test]
    fn bias_of_a_synthetic_reflector() {
        // A reflector exactly on point 6 at 0.06 m per point reads 0.36 m.
        let distances: Vec<f64> = (0..10).map(|i| f64::from(i) * 0.06).collect();
        let data = reflector_frame(10, 2, 6, 500.0, 0.0);
        let profile = profile(&Frame::new(&data, 10).unwrap());
        let index = peak_index(&profile.amplitudes, &distances, Some(0.4), 0.1).unwrap();
        let (distance, _) = interpolate_peak(&profile.amplitudes, &distances, index).unwrap();
        assert!((distance - 0.36).abs() < 1e-9);
    }

    #[test]
    fn snr_from_peak_and_floor() {
        let data = reflector_frame(21, 2, 10, 1000.0, 0.0);
        let profile = profile(&Frame::new(&data, 21).unwrap());
        let distances: Vec<f64> = (0..21).map(|i| f64::from(i) * 0.1).collect();
        let noise = noise_floor(&profile.amplitudes, &distances, 1.0, 0.15).unwrap();
        assert!((noise - 1.0).abs() < 1e-12);
        assert!((snr_db(profile.amplitudes[10], noise).unwrap() - 60.0).abs() < 1e-9);
        assert_eq!(snr_db(1.0, 0.0), None);
        assert_eq!(noise_floor(&[1.0], &[0.0], 0.0, 1.0), None);
    }

    #[test]
    fn median_of_even_and_odd_counts() {
        assert_eq!(median(&mut [3.0, 1.0, 2.0]), Some(2.0));
        assert_eq!(median(&mut [4.0, 1.0, 2.0, 3.0]), Some(2.5));
        assert_eq!(median(&mut []), None);
    }

    #[test]
    fn phase_noise_survives_wraps() {
        // Phases alternate around ±π: wrapped, the std would be about π.
        let phases: Vec<f64> = (0..100)
            .map(|i| {
                let p = PI + if i % 2 == 0 { 0.01 } else { -0.01 };
                (p + PI).rem_euclid(TAU) - PI
            })
            .collect();
        let std = phase_std_rad(&phases).unwrap();
        assert!((std - 0.01).abs() < 1e-3, "std {std}");
        assert!((displacement_m(TAU) - PERCEIVED_WAVELENGTH_M).abs() < 1e-15);
    }

    #[test]
    fn timing_of_ticks_with_a_wrap_and_a_gap() {
        let ticks = [u32::MAX - 99, 0, 100, 200, 400, 500];
        let times = tick_times_s(&ticks, 1000);
        let intervals = intervals(&times);
        let expected = [0.1, 0.1, 0.1, 0.2, 0.1];
        for (got, want) in intervals.iter().zip(expected) {
            assert!((got - want).abs() < 1e-9, "{got} != {want}");
        }

        assert_eq!(long_gaps(&intervals), 1);
        assert_eq!(long_gaps(&[]), 0);
    }

    #[test]
    fn clock_offsets_show_delivery_jitter() {
        let offsets = clock_offsets(&[10.0, 10.12, 10.19], &[0.0, 0.1, 0.2]);
        let expected = [0.0, 0.02, -0.01];
        for (got, want) in offsets.iter().zip(expected) {
            assert!((got - want).abs() < 1e-9);
        }
    }
}
