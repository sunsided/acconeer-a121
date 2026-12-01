//! Measurement results: status information and a view of the IQ frame.

use core::ops::Range;

use crate::{Iq, Metadata};

/// Status of one measured frame, equal to the non-frame fields of `acc_processing_result_t`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ResultInfo {
    /// Sensor time stamp in ticks. Wraps around. The XM125 server counts 1000 ticks per second.
    pub tick: u32,
    /// The receiver saturated. Lower the receiver gain.
    pub data_saturated: bool,
    /// The host read the frame too late and the sensor delayed the next frame.
    pub frame_delayed: bool,
    /// The temperature changed too much since calibration. Calibrate again.
    pub calibration_needed: bool,
    /// Sensor temperature, in degrees Celsius. Relative accuracy only.
    pub temperature: i16,
}

/// Borrowed view of one frame as a matrix of `sweeps × points`.
///
/// The data is in sweep-major order: all points of sweep 0, then sweep 1, and so on.
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    /// The IQ points. The length is a multiple of `sweep_len`.
    data: &'a [Iq],
    /// Number of points in one sweep. Never zero.
    sweep_len: usize,
}

impl<'a> Frame<'a> {
    /// Creates a view of `data` with sweeps of `sweep_len` points.
    ///
    /// Returns `None` if `sweep_len` is zero or `data.len()` is not a multiple of it.
    #[must_use]
    pub fn new(data: &'a [Iq], sweep_len: usize) -> Option<Self> {
        if sweep_len == 0 || !data.len().is_multiple_of(sweep_len) {
            return None;
        }

        Some(Self { data, sweep_len })
    }

    /// Creates a view of `data` with the sweep length of `metadata`.
    ///
    /// Returns `None` under the same conditions as [`Frame::new`].
    #[must_use]
    pub fn with_metadata(data: &'a [Iq], metadata: &Metadata) -> Option<Self> {
        Self::new(data, usize::try_from(metadata.sweep_data_length).ok()?)
    }

    /// Returns all points of the frame.
    #[must_use]
    pub fn data(&self) -> &'a [Iq] {
        self.data
    }

    /// Returns the number of sweeps.
    #[must_use]
    pub fn num_sweeps(&self) -> usize {
        self.data.len() / self.sweep_len
    }

    /// Returns the number of points in one sweep.
    #[must_use]
    pub fn sweep_len(&self) -> usize {
        self.sweep_len
    }

    /// Returns sweep `index`, or `None` if it does not exist.
    #[must_use]
    pub fn sweep(&self, index: usize) -> Option<&'a [Iq]> {
        let start = index.checked_mul(self.sweep_len)?;
        self.data.get(start..start.checked_add(self.sweep_len)?)
    }

    /// Returns an iterator over all sweeps.
    pub fn sweeps(&self) -> impl ExactSizeIterator<Item = &'a [Iq]> + use<'a> {
        self.data.chunks_exact(self.sweep_len)
    }

    /// Returns the point range of subsweep `subsweep` within a sweep.
    ///
    /// Returns `None` if the subsweep does not exist or does not fit into a sweep.
    #[must_use]
    pub fn subsweep_range(&self, metadata: &Metadata, subsweep: usize) -> Option<Range<usize>> {
        let offset = usize::try_from(*metadata.subsweep_data_offset.get(subsweep)?).ok()?;
        let length = usize::try_from(*metadata.subsweep_data_length.get(subsweep)?).ok()?;
        let end = offset.checked_add(length)?;

        (end <= self.sweep_len).then_some(offset..end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sweeps_are_rows() {
        let data: [Iq; 6] = core::array::from_fn(|i| Iq::new(i16::try_from(i).unwrap(), 0));
        let frame = Frame::new(&data, 3).unwrap();
        assert_eq!(frame.num_sweeps(), 2);
        assert_eq!(frame.sweep(1).unwrap()[0].re, 3);
        assert!(frame.sweep(2).is_none());
        assert_eq!(frame.sweeps().count(), 2);
    }

    #[test]
    fn rejects_ragged_data() {
        let data = [Iq::default(); 5];
        assert!(Frame::new(&data, 3).is_none());
        assert!(Frame::new(&data, 0).is_none());
    }
}
