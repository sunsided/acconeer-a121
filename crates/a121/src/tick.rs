//! Unwrapping of the 32-bit sensor tick into a monotonic 64-bit count.
//!
//! The server tick ([`ResultInfo::tick`](crate::ResultInfo::tick)) is a `u32` and wraps
//! after 2^32 ticks. At 1000 ticks per second, this occurs after about 49.7 days. A tick
//! difference over a wrap is wrong unless the ticks are unwrapped first.
//!
//! The rules follow `unwrap_ticks` of the Acconeer Python Exploration Tool:
//!
//! 1. The ticks of one measurement (all groups and sensors) are unwrapped together, because
//!    a wrap can occur between them, and they are not sorted.
//! 2. If the ticks of a batch spread over more than half the range, the low ticks wrapped.
//! 3. A batch is moved up by whole wraps until no tick is below the largest tick of the
//!    batch before.

/// Number of distinct raw tick values. The raw tick wraps at this value.
const TICK_RANGE: i128 = 1 << 32;

/// Converts raw `u32` ticks into a monotonic `u64` count across wraps.
///
/// Use one unwrapper for one stream of measurements. Feed every measurement, in order.
///
/// # Examples
///
/// ```
/// use a121::TickUnwrapper;
///
/// let mut unwrapper = TickUnwrapper::new();
/// assert_eq!(unwrapper.unwrap(u32::MAX - 1), u64::from(u32::MAX - 1));
/// assert_eq!(unwrapper.unwrap(3), (1_u64 << 32) + 3);
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TickUnwrapper {
    /// Largest unwrapped tick so far. `None` before the first batch.
    minimum: Option<u64>,
}

impl TickUnwrapper {
    /// Creates an unwrapper that has seen no tick.
    #[must_use]
    pub const fn new() -> Self {
        Self { minimum: None }
    }

    /// Unwraps the tick of a single-sensor measurement.
    pub fn unwrap(&mut self, tick: u32) -> u64 {
        self.unwrap_batch(&[tick]).next().unwrap_or(0)
    }

    /// Unwraps the ticks of one measurement, in the given order.
    ///
    /// The state changes before the iterator is returned. An empty batch changes nothing.
    pub fn unwrap_batch<'t>(&mut self, ticks: &'t [u32]) -> impl Iterator<Item = u64> + use<'t> {
        let shift_low = spreads_over_half(ticks);
        let wraps = self.minimum.map_or(0, |minimum| {
            ticks
                .iter()
                .map(|&tick| wraps_to_reach(minimum, spread_adjusted(tick, shift_low)))
                .max()
                .unwrap_or(0)
        });
        let unwrap =
            move |&tick: &u32| to_u64(wraps * TICK_RANGE + spread_adjusted(tick, shift_low));

        if let Some(largest) = ticks.iter().map(unwrap).max() {
            self.minimum = Some(largest);
        }

        ticks.iter().map(unwrap)
    }
}

/// Returns `true` if the ticks spread over more than half the tick range.
fn spreads_over_half(ticks: &[u32]) -> bool {
    match (ticks.iter().min(), ticks.iter().max()) {
        (Some(&low), Some(&high)) => i128::from(high - low) > TICK_RANGE / 2,
        _ => false,
    }
}

/// Moves a tick of the low half up by one wrap if the batch spreads over more than half.
fn spread_adjusted(tick: u32, shift_low: bool) -> i128 {
    let tick = i128::from(tick);
    if shift_low && tick < TICK_RANGE / 2 {
        return tick + TICK_RANGE;
    }

    tick
}

/// Returns the number of wraps to add so that `tick` is not below `minimum`.
///
/// The value is `ceil((minimum - tick) / 2^32)`. It is negative when `tick` is more than one
/// wrap above `minimum`, like the floor division of the Python tool.
fn wraps_to_reach(minimum: u64, tick: i128) -> i128 {
    (i128::from(minimum) - tick - 1).div_euclid(TICK_RANGE) + 1
}

/// Converts an unwrapped tick into `u64`.
///
/// Values never leave the `u64` range in practice: that needs 2^32 wraps. The conversion
/// saturates to keep the function free of panics.
fn to_u64(tick: i128) -> u64 {
    u64::try_from(tick.max(0)).unwrap_or(u64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Unwraps one batch and collects it.
    fn batch(unwrapper: &mut TickUnwrapper, ticks: &[u32]) -> [u64; 2] {
        let mut out = unwrapper.unwrap_batch(ticks);
        [out.next().unwrap(), out.next().unwrap()]
    }

    /// One wrap of the raw tick, as `u64`.
    const WRAP: u64 = 1 << 32;

    #[test]
    fn counts_up_without_wrap() {
        let mut unwrapper = TickUnwrapper::new();
        assert_eq!(unwrapper.unwrap(10), 10);
        assert_eq!(unwrapper.unwrap(20), 20);
        assert_eq!(unwrapper.unwrap(20), 20);
    }

    #[test]
    fn adds_one_wrap_per_rollover() {
        let mut unwrapper = TickUnwrapper::new();
        for lap in 0..3_u64 {
            for tick in [0, 1 << 30, 1 << 31, 3 << 30, u32::MAX] {
                assert_eq!(unwrapper.unwrap(tick), lap * WRAP + u64::from(tick));
            }
        }
    }

    #[test]
    fn wrap_inside_a_batch_moves_the_low_ticks_up() {
        let mut unwrapper = TickUnwrapper::new();
        assert_eq!(
            batch(&mut unwrapper, &[10, u32::MAX - 5]),
            [WRAP + 10, u64::from(u32::MAX - 5)]
        );
        assert_eq!(batch(&mut unwrapper, &[20, 30]), [WRAP + 20, WRAP + 30]);
    }

    #[test]
    fn later_batch_follows_earlier_wraps() {
        let mut unwrapper = TickUnwrapper::new();
        assert_eq!(unwrapper.unwrap(u32::MAX), u64::from(u32::MAX));
        assert_eq!(unwrapper.unwrap(5), WRAP + 5);
        assert_eq!(
            batch(&mut unwrapper, &[10, u32::MAX - 5]),
            [2 * WRAP + 10, WRAP + u64::from(u32::MAX - 5)]
        );
    }

    #[test]
    fn empty_batch_keeps_state() {
        let mut unwrapper = TickUnwrapper::new();
        assert_eq!(unwrapper.unwrap_batch(&[]).count(), 0);
        assert_eq!(unwrapper, TickUnwrapper::new());
    }
}
