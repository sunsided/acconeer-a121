//! Small decimal conversion of `f32` values for the JSON lines.
//!
//! The `core` float parser and formatter need about 27 KiB of flash together, which does
//! not fit next to the RSS library in the 128 KiB of the STM32L431CB. The protocol has
//! only a few float values (rates, step length), so these short routines replace them.
//! They compute in `f64`, which keeps the error far below one `f32` step.

use core::fmt::{self, Write};

/// Lower bound of the scaled mantissa of [`write()`]: `10^8`.
///
/// [`write()`] prints nine significant digits, which identify every `f32`.
const MANTISSA_MIN: f64 = 100_000_000.0;

/// Upper bound (exclusive) of the scaled mantissa of [`write()`]: `10^9`.
const MANTISSA_MAX: f64 = 1_000_000_000.0;

/// Largest number of significant digits that [`parse()`] keeps. More digits only move the
/// decimal exponent.
const MAX_PARSED_DIGITS: u32 = 19;

/// Largest decimal exponent magnitude that [`parse()`] accepts. `f32` ends near `10^39`
/// and `10^-46`; the margin allows many leading or trailing zeros.
const MAX_EXPONENT: i32 = 400;

/// Writes `value` as a JSON number with nine significant digits, for example
/// `250000000e-11`.
///
/// NaN and the infinities have no JSON form and are written as `0`.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn write(w: &mut impl Write, value: f32) -> fmt::Result {
    if !value.is_finite() || value == 0.0 {
        return w.write_char('0');
    }

    if value < 0.0 {
        w.write_char('-')?;
    }

    let (mantissa, exponent) = scale(f64::from(value).abs());
    write!(w, "{mantissa}e{exponent}")
}

/// Splits a finite, positive `value` into a nine-digit integer and a power of ten.
fn scale(mut value: f64) -> (u32, i32) {
    let mut exponent = 0_i32;
    while value >= MANTISSA_MAX {
        value /= 10.0;
        exponent += 1;
    }

    while value < MANTISSA_MIN {
        value *= 10.0;
        exponent -= 1;
    }

    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "MANTISSA_MIN <= value < MANTISSA_MAX, so value + 0.5 fits into u32"
    )]
    let mantissa = (value + 0.5) as u32;

    // Rounding up from 999999999.5 gives ten digits.
    if f64::from(mantissa) >= MANTISSA_MAX {
        return (mantissa / 10, exponent + 1);
    }

    (mantissa, exponent)
}

/// Parses a JSON number, for example `-1.5e-3`, into the nearest `f32`.
///
/// Returns `None` if `text` is not a JSON number or its exponent is out of range.
#[must_use]
pub fn parse(text: &str) -> Option<f32> {
    let (negative, rest) = match text.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, text),
    };
    let (number, exponent_text) = match rest.split_once(['e', 'E']) {
        Some((number, exponent_text)) => (number, Some(exponent_text)),
        None => (rest, None),
    };
    let (integer, fraction) = number.split_once('.').unwrap_or((number, ""));
    if integer.is_empty() || (number.contains('.') && fraction.is_empty()) {
        return None;
    }

    let (mantissa, mut exponent) = digits(integer, fraction)?;
    if let Some(exponent_text) = exponent_text {
        let written: i32 = exponent_text
            .strip_prefix('+')
            .unwrap_or(exponent_text)
            .parse()
            .ok()?;
        exponent = exponent.checked_add(written)?;
    }

    if !(-MAX_EXPONENT..=MAX_EXPONENT).contains(&exponent) {
        return None;
    }

    let value = apply_exponent(mantissa, exponent);

    #[expect(
        clippy::cast_possible_truncation,
        reason = "f64 to f32 rounds to the nearest f32, which is the parse result"
    )]
    let value = value as f32;

    Some(if negative { -value } else { value })
}

/// Reads the digits of the integer and fraction parts into a mantissa and a decimal
/// exponent. Returns `None` for a character that is not a digit.
fn digits(integer: &str, fraction: &str) -> Option<(u64, i32)> {
    let mut mantissa = 0_u64;
    let mut kept = 0_u32;
    let mut exponent = 0_i32;

    for (index, c) in integer.chars().chain(fraction.chars()).enumerate() {
        let digit = u64::from(c.to_digit(10)?);
        let in_fraction = index >= integer.len();

        if kept < MAX_PARSED_DIGITS {
            mantissa = mantissa * 10 + digit;
            if mantissa > 0 {
                kept += 1;
            }

            if in_fraction {
                exponent -= 1;
            }
        } else if !in_fraction {
            exponent += 1;
        }
    }

    Some((mantissa, exponent))
}

/// Returns `mantissa * 10^exponent`. `|exponent|` is at most [`MAX_EXPONENT`].
fn apply_exponent(mantissa: u64, exponent: i32) -> f64 {
    #[expect(
        clippy::cast_precision_loss,
        reason = "the mantissa has at most 19 digits; f64 rounds it to 53 bits, far below f32 precision"
    )]
    let mut value = mantissa as f64;

    for _ in 0..exponent.unsigned_abs() {
        if exponent > 0 {
            value *= 10.0;
        } else {
            value /= 10.0;
        }
    }

    value
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Values of the kind the protocol carries, and edge cases of `f32`.
    const VALUES: [f32; 12] = [
        0.0025,
        0.002_502_37,
        500.0,
        3000.5,
        0.1,
        1.0,
        -7.25,
        123_456_790.0,
        f32::MAX,
        f32::MIN_POSITIVE,
        1e-45,
        0.999_999_94,
    ];

    #[test]
    fn written_values_parse_back_exactly() {
        for value in VALUES {
            let mut text = String::new();
            write(&mut text, value).unwrap();

            assert_eq!(text.parse::<f32>().unwrap(), value, "core parse of {text}");
            assert_eq!(parse(&text), Some(value), "own parse of {text}");
        }
    }

    #[test]
    fn parses_serde_json_output() {
        for value in VALUES {
            let text = serde_json::to_string(&value).unwrap();
            assert_eq!(parse(&text), Some(value), "{text}");
        }

        assert_eq!(parse("5"), Some(5.0));
        assert_eq!(parse("1E+2"), Some(100.0));
    }

    #[test]
    fn rejects_bad_numbers() {
        for text in ["", "-", ".5", "1.", "1e", "1x", "1e999", "--1"] {
            assert_eq!(parse(text), None, "{text}");
        }
    }

    #[test]
    fn writes_special_values_as_zero() {
        let mut text = String::new();
        write(&mut text, f32::NAN).unwrap();
        write(&mut text, -0.0).unwrap();
        assert_eq!(text, "00");
    }
}
