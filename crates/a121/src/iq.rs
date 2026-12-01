//! Raw IQ samples as the sensor delivers them.

use num_complex::Complex;

/// One IQ sample: real part I and imaginary part Q, as signed 16-bit integers.
pub type Iq = Complex<i16>;

/// Size of one encoded [`Iq`] sample in bytes.
pub const IQ_BYTES: usize = 4;

/// Decodes little-endian `(i16 real, i16 imag)` pairs from `bytes` into `out`.
///
/// This is the layout of `acc_int16_complex_t` on the sensor MCU (Cortex-M, little
/// endian) and of the Exploration Server payload.
///
/// Returns the number of decoded samples: the smaller of `bytes.len() / 4` and
/// `out.len()`. Trailing bytes that do not form a full sample are ignored.
pub fn decode_le(bytes: &[u8], out: &mut [Iq]) -> usize {
    let mut count = 0;

    for (chunk, slot) in bytes.as_chunks::<IQ_BYTES>().0.iter().zip(out.iter_mut()) {
        *slot = Complex::new(
            i16::from_le_bytes([chunk[0], chunk[1]]),
            i16::from_le_bytes([chunk[2], chunk[3]]),
        );
        count += 1;
    }

    count
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_pairs() {
        let bytes = [0x01, 0x00, 0xFF, 0xFF, 0x00, 0x80, 0xFF, 0x7F, 0xAA];
        let mut out = [Iq::default(); 4];
        assert_eq!(decode_le(&bytes, &mut out), 2);
        assert_eq!(out[0], Complex::new(1, -1));
        assert_eq!(out[1], Complex::new(i16::MIN, i16::MAX));
    }
}
