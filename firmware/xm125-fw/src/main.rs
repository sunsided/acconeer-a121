//! XM125 firmware: drives the A121 through Acconeer's RSS library and serves the
//! Exploration Server protocol on the module UART.
//!
//! The host tools (the `a121` Exploration client, `radar-tui`, `radar-gui`) work with it
//! as with the stock Exploration Server. See the README for the supported subset.
#![no_std]
#![no_main]

mod board;
#[cfg(feature = "rss-distance")]
mod distance_demo;
#[cfg_attr(
    feature = "rss-distance",
    expect(
        dead_code,
        reason = "feature rss-distance does not serve the host over the UART"
    )
)]
mod link;
#[cfg(not(feature = "rss-distance"))]
mod server;

use a121_rss::{AlignedBuffer, LogLevel, Rss};
use defmt_rtt as _;
use embedded_alloc::LlffHeap;
use panic_probe as _;
use static_cell::ConstStaticCell;

#[cfg(not(feature = "rss-distance"))]
use crate::link::Link;

/// Size of the heap in bytes. The RSS library allocates its sensor, config and processing
/// state here (a few KiB per the SDK documentation).
const HEAP_SIZE: usize = 12 * 1024;

/// Size of the radar data buffer in bytes. A full sensor buffer is 4095 IQ points of
/// 4 bytes; the rest is room for what RSS adds. A larger config fails on prepare with
/// `BufferTooSmall`.
const BUFFER_SIZE: usize = 20 * 1024;

/// The allocator for the RSS library.
#[global_allocator]
static HEAP: LlffHeap = LlffHeap::empty();

/// The radar data buffer, in `.bss` so its size shows in the RAM use.
static BUFFER: ConstStaticCell<AlignedBuffer<BUFFER_SIZE>> =
    ConstStaticCell::new(AlignedBuffer::new());

/// Sets up the heap, the board and the RSS library, then serves the host.
#[cortex_m_rt::entry]
fn main() -> ! {
    init_heap();
    defmt::info!("xm125-fw, RSS {=str}", a121_rss::version());

    let board = board::init();
    #[cfg(not(feature = "rss-distance"))]
    let mut link = Link::new(board.uart);
    let mut pins = board.pins;
    // No error text: the Display of the error links the float formatter (see `server`).
    let Ok(rss) = Rss::new(board.spi, Some(log)) else {
        defmt::panic!("RSS HAL registration failed");
    };
    rss.set_log_level(LogLevel::Info);

    // The distance demo logs over defmt only; the UART stays idle.
    #[cfg(feature = "rss-distance")]
    let _idle_uart = board.uart;
    #[cfg(feature = "rss-distance")]
    distance_demo::run(&rss, &mut pins, BUFFER.take().as_mut_slice());

    #[cfg(not(feature = "rss-distance"))]
    server::run(&rss, &mut pins, &mut link, BUFFER.take().as_mut_slice())
}

/// Gives the heap its memory. Call it once, before the first allocation.
fn init_heap() {
    #[expect(unsafe_code, reason = "the heap memory needs a one-time unsafe init")]
    // SAFETY: this runs once, at the start of `main`, before any allocation. The macro
    // creates its own static memory, which nothing else uses.
    unsafe {
        embedded_alloc::init!(HEAP, HEAP_SIZE);
    }
}

/// Forwards the RSS log output to defmt.
fn log(level: LogLevel, module: &str, message: &str) {
    match level {
        LogLevel::Error => defmt::error!("{=str}: {=str}", module, message),
        LogLevel::Warning => defmt::warn!("{=str}: {=str}", module, message),
        LogLevel::Info => defmt::info!("{=str}: {=str}", module, message),
        LogLevel::Verbose | LogLevel::Debug => defmt::debug!("{=str}: {=str}", module, message),
    }
}
