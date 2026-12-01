//! Storage of a sensor calibration result, so firmware can keep it over a power cycle.

/// Size of a stored calibration result in bytes.
pub const CALIBRATION_SIZE: usize = 240;

/// Number of 32-bit words in a calibration result.
const WORDS: usize = CALIBRATION_SIZE / 4;

/// The result of a sensor calibration, equal to `acc_cal_result_t` in the C SDK.
///
/// The content is opaque. Store it with [`Calibration::to_bytes`] and load it with
/// [`Calibration::from_bytes`] to skip the calibration after a restart. Check a loaded
/// result with `Calibration::validate` before use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct Calibration {
    /// The opaque data words, in the layout of `acc_cal_result_t`.
    pub(crate) data: [u32; WORDS],
}

impl Calibration {
    /// Returns an empty result. Only a calibration fills it with valid data.
    #[cfg_attr(
        not(a121_rss_sdk),
        expect(dead_code, reason = "only the SDK build calibrates")
    )]
    pub(crate) const fn empty() -> Self {
        Self { data: [0; WORDS] }
    }

    /// Returns the result as bytes, in little-endian word order.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; CALIBRATION_SIZE] {
        let mut bytes = [0; CALIBRATION_SIZE];
        for (chunk, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(self.data) {
            *chunk = word.to_le_bytes();
        }

        bytes
    }

    /// Loads a result from bytes that [`Calibration::to_bytes`] returned.
    ///
    /// The bytes are not checked here. Call `Calibration::validate` before use.
    #[must_use]
    pub fn from_bytes(bytes: &[u8; CALIBRATION_SIZE]) -> Self {
        let mut data = [0; WORDS];
        for (word, chunk) in data.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*chunk);
        }

        Self { data }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bytes_round_trip() {
        let mut bytes = [0; CALIBRATION_SIZE];
        for (index, byte) in bytes.iter_mut().enumerate() {
            *byte = u8::try_from(index % 251).expect("index % 251 is below 256");
        }

        let calibration = Calibration::from_bytes(&bytes);
        assert_eq!(calibration.data[1], u32::from_le_bytes([4, 5, 6, 7]));
        assert_eq!(calibration.to_bytes(), bytes);
    }
}
