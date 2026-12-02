//! Pairs the results of two independent sources by their time.
//!
//! This is not in the Python tool. The Python tool runs both sensors in one session, so it
//! gets one result per sensor in each frame. Two independent sources (two Exploration
//! Servers, or two XM125 modules with the I²C distance app) measure on their own clocks.
//! Their results arrive at different times, and a source can drop a result.
//!
//! [`TimeMatcher`] queues the results of each side with a time stamp of one clock (for
//! example, the host time at reception). It gives a pair when the oldest result of each
//! side are within the tolerance. A result that can no longer get a partner is dropped.

use alloc::collections::VecDeque;

use super::{BilaterationError, Side};

/// Pairs results of a left and a right source whose time stamps are within a tolerance.
///
/// The time stamps of each side must not decrease. Use a tolerance below half the frame
/// period, so that a result cannot match two results of the other side.
///
/// The queue of each side holds at most `max_pending` results, to bound the memory if
/// one source stops. When a side is full, its oldest result is dropped, even if a late
/// result of the other side could still pair with it. So choose `max_pending` to cover
/// the longest stall of a source that the caller accepts, in frames.
///
/// # Examples
///
/// ```
/// use a121_dsp::bilateration::{Side, TimeMatcher};
///
/// let mut matcher = TimeMatcher::new(0.02, 8).unwrap();
/// assert_eq!(matcher.push(Side::Left, 0.000, "l0"), None);
/// // Too late for l0: l0 is dropped and r0 waits.
/// assert_eq!(matcher.push(Side::Right, 0.030, "r0"), None);
/// assert_eq!(matcher.push(Side::Left, 0.045, "l1"), Some(("l1", "r0")));
/// ```
#[derive(Debug, Clone)]
pub struct TimeMatcher<T> {
    /// Results of the left source without a partner: time in seconds, result. Oldest first.
    left: VecDeque<(f64, T)>,
    /// Results of the right source without a partner: time in seconds, result. Oldest
    /// first.
    right: VecDeque<(f64, T)>,
    /// Largest time difference of a pair, in seconds.
    tolerance_s: f64,
    /// Largest number of results that each side queues. The oldest result goes first.
    max_pending: usize,
    /// Number of results dropped without a partner.
    dropped: u64,
}

impl<T> TimeMatcher<T> {
    /// Creates a matcher. `tolerance_s` is the largest time difference of a pair in seconds.
    /// `max_pending` limits the queue of each side, for a source that stops.
    ///
    /// # Errors
    ///
    /// Returns [`BilaterationError::Tolerance`] if `tolerance_s` is negative or not finite,
    /// or `max_pending` is 0.
    pub fn new(tolerance_s: f64, max_pending: usize) -> Result<Self, BilaterationError> {
        if !(tolerance_s.is_finite() && tolerance_s >= 0.0) || max_pending == 0 {
            return Err(BilaterationError::Tolerance);
        }

        Ok(Self {
            left: VecDeque::new(),
            right: VecDeque::new(),
            tolerance_s,
            max_pending,
            dropped: 0,
        })
    }

    /// Adds the result `item` of source `side` at `time_s` seconds. Returns the pair
    /// `(left, right)` that the result completes, if any.
    ///
    /// A result with a time that is not finite has no partner and is dropped.
    pub fn push(&mut self, side: Side, time_s: f64, item: T) -> Option<(T, T)> {
        if !time_s.is_finite() {
            self.dropped += 1;
            return None;
        }

        let queue = match side {
            Side::Left => &mut self.left,
            Side::Right => &mut self.right,
        };

        if queue.len() == self.max_pending {
            queue.pop_front();
            self.dropped += 1;
        }

        queue.push_back((time_s, item));

        self.next_pair()
    }

    /// Returns the number of results that were dropped without a partner.
    #[must_use]
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Drops the oldest results that can no longer get a partner, and returns the next
    /// pair.
    ///
    /// If the oldest left result is more than the tolerance before the oldest right
    /// result, all later right results are later still. So the left result is dropped,
    /// and the other way around.
    fn next_pair(&mut self) -> Option<(T, T)> {
        while let (Some((tl, _)), Some((tr, _))) = (self.left.front(), self.right.front()) {
            let (tl, tr) = (*tl, *tr);

            if (tl - tr).abs() <= self.tolerance_s {
                let (_, left) = self.left.pop_front()?;
                let (_, right) = self.right.pop_front()?;

                return Some((left, right));
            }

            if tl < tr {
                self.left.pop_front();
            } else {
                self.right.pop_front();
            }

            self.dropped += 1;
        }

        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;

    #[test]
    fn pairs_two_streams_with_an_offset() {
        let mut matcher = TimeMatcher::new(0.02, 4).unwrap();
        let mut pairs = Vec::new();

        for frame in 0..10_u8 {
            let t = f64::from(frame) * 0.05;
            pairs.extend(matcher.push(Side::Left, t, frame));
            pairs.extend(matcher.push(Side::Right, t + 0.013, frame));
        }

        assert_eq!(pairs.len(), 10);
        assert!(pairs.iter().all(|(l, r)| l == r));
        assert_eq!(matcher.dropped(), 0);
    }

    #[test]
    fn drops_a_result_without_partner() {
        let mut matcher = TimeMatcher::new(0.02, 4).unwrap();
        assert_eq!(matcher.push(Side::Left, 0.00, 0), None);
        assert_eq!(matcher.push(Side::Left, 0.05, 1), None);
        // The right source missed frame 0.
        assert_eq!(matcher.push(Side::Right, 0.051, 1), Some((1, 1)));
        assert_eq!(matcher.dropped(), 1);
    }

    #[test]
    fn bounds_the_queue_of_a_side() {
        let mut matcher = TimeMatcher::new(0.02, 2).unwrap();

        for frame in 0..5_u8 {
            assert_eq!(matcher.push(Side::Right, f64::from(frame), frame), None);
        }

        assert_eq!(matcher.right.len(), 2);
        assert_eq!(matcher.dropped(), 3);
        assert_eq!(matcher.push(Side::Left, 4.01, 9), Some((9, 4)));
    }

    #[test]
    fn rejects_bad_parameters() {
        assert!(TimeMatcher::<u8>::new(-0.1, 4).is_err());
        assert!(TimeMatcher::<u8>::new(f64::NAN, 4).is_err());
        assert!(TimeMatcher::<u8>::new(0.1, 0).is_err());
        let mut matcher = TimeMatcher::new(0.1, 4).unwrap();
        assert_eq!(matcher.push(Side::Left, f64::NAN, 0), None);
        assert_eq!(matcher.dropped(), 1);
    }
}
