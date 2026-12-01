//! Reflector strength, processing gain, temperature compensation and the distance offset.
//!
//! Port of `calc_processing_gain`, `_convert_amplitude_to_strength`,
//! `get_temperature_adjustment_factors` and `get_distance_offset` of
//! `acconeer.exptool.a121.algo._utils` (Clear BSD, Copyright Acconeer AB).

use a121::Profile;

use super::{
    APPROX_BASE_STEP_LENGTH_M, ReflectorShape, count_to_f64, envelope_fwhm_m, rlg_per_hwaas_db,
    signal_temperature_model_parameter, trunc_to_i64,
};

/// Slope and intercept of the linear model of the noise deviation over temperature.
const DEVIATION_TEMPERATURE_MODEL: [f64; 2] = [-0.00275, 0.985_36];

/// Returns the approximate processing gain of the matched distance filter (linear, not dB).
///
/// The gain is the energy of a triangular pulse that spans twice the envelope width.
#[must_use]
pub fn processing_gain(profile: Profile, step_length: u16) -> f64 {
    let base_length_m = envelope_fwhm_m(profile) * 2.0;
    let quotient = base_length_m / (f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M);
    let points = usize::try_from(trunc_to_i64(quotient)).unwrap_or(0) + 2;
    let middle = points / 2;

    linspace(0.0, 1.0, middle)
        .chain(linspace(1.0, 0.0, points - middle))
        .map(|v| v * v)
        .sum()
}

/// Returns `count` evenly spaced values from `start` to `stop`, as `numpy.linspace`.
fn linspace(start: f64, stop: f64, count: usize) -> impl Iterator<Item = f64> {
    let increment = (stop - start) / count_to_f64(count.saturating_sub(1).max(1));

    (0..count).map(move |i| {
        if count > 1 && i == count - 1 {
            stop
        } else {
            count_to_f64(i) * increment + start
        }
    })
}

/// Parameters of one subsweep that the strength depends on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrengthParams {
    /// Profile of the subsweep.
    pub profile: Profile,
    /// Step length of the subsweep, in base points.
    pub step_length: u16,
    /// HWAAS of the subsweep.
    pub hwaas: u16,
    /// Standard deviation of the noise with the transmitter off.
    pub bg_noise_std: f64,
}

/// Converts a peak amplitude to a reflector strength in dB.
///
/// The strength compensates for the noise level, the radar loop gain, the distance and the
/// processing gain, so it is a property of the reflector.
#[must_use]
pub fn amplitude_to_strength(
    params: &StrengthParams,
    amplitude: f64,
    distance_m: f64,
    shape: ReflectorShape,
) -> f64 {
    let processing_gain_db = 10.0 * processing_gain(params.profile, params.step_length).log10();
    let s_db = 20.0 * amplitude.log10();
    let n_db = 20.0 * params.bg_noise_std.log10();
    let r_db = shape.exponent() * 10.0 * distance_m.log10();
    let rlg_db = rlg_per_hwaas_db(params.profile) + 10.0 * f64::from(params.hwaas).log10();

    s_db - n_db - rlg_db + r_db - processing_gain_db
}

/// Returns the amplitude that a reflector of `strength_db` gives at `distance_m`.
///
/// This is the inverse of [`amplitude_to_strength`]. The fixed strength threshold uses it.
#[must_use]
pub fn strength_to_amplitude(
    params: &StrengthParams,
    strength_db: f64,
    distance_m: f64,
    shape: ReflectorShape,
) -> f64 {
    let processing_gain_db = 10.0 * processing_gain(params.profile, params.step_length).log10();
    let n_db = 20.0 * params.bg_noise_std.log10();
    let r_db = shape.exponent() * 10.0 * distance_m.log10();
    let rlg_db = rlg_per_hwaas_db(params.profile) + 10.0 * f64::from(params.hwaas).log10();

    10.0_f64.powf((processing_gain_db + n_db + rlg_db - r_db + strength_db) / 20.0)
}

/// Returns the temperature compensation factors for the signal and the noise deviation.
///
/// Multiply an amplitude recorded at `reference_temperature` with the first factor to get
/// the amplitude at `current_temperature`. Multiply a noise variance recorded with the
/// transmitter off with the second factor. Temperatures are in degrees Celsius.
#[must_use]
pub fn temperature_adjustment_factors(
    reference_temperature: f64,
    current_temperature: f64,
    profile: Profile,
) -> (f64, f64) {
    let difference = current_temperature - reference_temperature;
    let signal = 2.0_f64.powf(-(difference / signal_temperature_model_parameter(profile)));
    let [slope, intercept] = DEVIATION_TEMPERATURE_MODEL;

    (signal, slope * difference + intercept)
}

/// Returns the distance offset, in meters, from the loopback peak location.
///
/// The model depends on the profile and on the sensor temperature in degrees Celsius.
/// Without a peak location, the offset is 0.
#[must_use]
pub fn distance_offset_m(
    peak_location_m: Option<f64>,
    profile: Profile,
    temperature: Option<f64>,
) -> f64 {
    let Some(location) = peak_location_m else {
        return 0.0;
    };

    let [gain, offset] = offset_coefficients(profile, temperature);

    gain * location + offset
}

/// Returns the gain and offset of the linear offset model for a temperature band.
fn offset_coefficients(profile: Profile, temperature: Option<f64>) -> [f64; 2] {
    let index = usize::from(profile.number() - 1);

    match temperature {
        Some(t) if t < -25.0 => COLD[index],
        Some(t) if t >= 45.0 => HOT[index],
        _ => ROOM[index],
    }
}

/// Offset model below -25 °C, per profile.
const COLD: [[f64; 2]; 5] = [
    [0.817_963_72, 0.015_610_84],
    [0.603_639_02, 0.016_399_24],
    [0.767_553_97, 0.011_984_1],
    [0.913_102_06, 0.018_227_77],
    [1.054_536_51, 0.004_525_5],
];

/// Offset model from -25 °C to 45 °C and without a temperature, per profile.
const ROOM: [[f64; 2]; 5] = [
    [0.918_802_72, 0.017_821_58],
    [0.594_578_93, 0.019_298_5],
    [0.850_391_66, 0.014_780_81],
    [1.003_480_84, 0.023_066_31],
    [0.981_837_29, 0.007_948_88],
];

/// Offset model from 45 °C, per profile.
const HOT: [[f64; 2]; 5] = [
    [0.549_803_11, 0.008_361_43],
    [0.497_262_31, 0.019_615_23],
    [0.531_389_48, 0.007_842_31],
    [0.446_057_65, 0.010_978_63],
    [0.517_165_72, 0.000_604_55],
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn processing_gain_matches_python() {
        // calc_processing_gain(PROFILE_1, 4) = 3.75 (8 + 2 points).
        let gain = processing_gain(Profile::Profile1, 4);
        assert!((gain - 3.75).abs() < 1e-12, "gain was {gain}");
    }

    #[test]
    fn strength_round_trip() {
        let params = StrengthParams {
            profile: Profile::Profile3,
            step_length: 12,
            hwaas: 20,
            bg_noise_std: 3.0,
        };
        let shape = ReflectorShape::Generic;
        let amplitude = strength_to_amplitude(&params, 7.0, 1.5, shape);
        let strength = amplitude_to_strength(&params, amplitude, 1.5, shape);
        assert!((strength - 7.0).abs() < 1e-9);
    }

    #[test]
    fn temperature_factors() {
        let (signal, noise) = temperature_adjustment_factors(25.0, 25.0 - 67.0, Profile::Profile1);
        assert!((signal - 2.0).abs() < 1e-12);
        assert!((noise - (0.985_36 + 0.00275 * 67.0)).abs() < 1e-12);
    }

    #[test]
    fn offset_bands() {
        assert_eq!(distance_offset_m(None, Profile::Profile1, None), 0.0);
        let room = distance_offset_m(Some(0.1), Profile::Profile1, Some(20.0));
        assert!((room - (0.091_880_272 + 0.017_821_58)).abs() < 1e-12);
        let hot = distance_offset_m(Some(0.1), Profile::Profile1, Some(90.0));
        assert!((hot - (0.054_980_311 + 0.008_361_43)).abs() < 1e-12);
    }
}
