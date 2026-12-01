//! The radar data buffer that the caller gives to the RSS library.

#[cfg(any(a121_rss_sdk, test))]
use crate::Error;

/// Alignment of a radar data buffer in bytes.
///
/// The library needs a buffer "suitably aligned for any built-in type". On Cortex-M the
/// largest built-in alignment is 8 bytes (`double`, `uint64_t`).
pub const BUFFER_ALIGN: usize = 8;

/// A byte buffer of `N` bytes, aligned to [`BUFFER_ALIGN`].
///
/// Put it in a `static` (for example with `static_cell`) or on the stack, and pass
/// [`AlignedBuffer::as_mut_slice`] to the sensor calls.
#[derive(Debug, Clone)]
#[repr(C, align(8))]
pub struct AlignedBuffer<const N: usize>(pub [u8; N]);

impl<const N: usize> AlignedBuffer<N> {
    /// Returns a zeroed buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self([0; N])
    }

    /// Returns the buffer as an aligned byte slice.
    #[must_use]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.0
    }
}

impl<const N: usize> Default for AlignedBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Checks the alignment of `buffer` and returns its length for the C API.
///
/// A buffer longer than `u32::MAX` bytes reports `u32::MAX`: the library cannot use more.
///
/// # Errors
///
/// Returns [`Error::BufferMisaligned`] if `buffer` does not start on a [`BUFFER_ALIGN`]
/// boundary.
#[cfg(any(a121_rss_sdk, test))]
pub(crate) fn checked_len(buffer: &[u8]) -> Result<u32, Error> {
    if !buffer.as_ptr().addr().is_multiple_of(BUFFER_ALIGN) {
        return Err(Error::BufferMisaligned);
    }

    Ok(u32::try_from(buffer.len()).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aligned_buffer_passes() {
        let mut buffer = AlignedBuffer::<16>::new();
        assert_eq!(checked_len(buffer.as_mut_slice()), Ok(16));
    }

    #[test]
    fn misaligned_buffer_fails() {
        let mut buffer = AlignedBuffer::<16>::new();
        let slice = &buffer.as_mut_slice()[1..];
        assert_eq!(checked_len(slice), Err(Error::BufferMisaligned));
    }
}
