//! XM125 firmware: drives the A121 through Acconeer's RSS library and serves the
//! Exploration Server protocol on the module UART.
//!
//! The host tools (the `a121` Exploration client, `radar-tui`, `radar-gui`) work with it
//! as with the stock Exploration Server. See the README for the supported subset.
//!
//! Log output goes to defmt (RTT, needs SWD) and to the host UART as Exploration protocol
//! log messages (see [`uart_log`]).
#![no_std]
#![no_main]

mod board;
#[cfg(feature = "rss-distance")]
mod distance_demo;
mod error_text;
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
mod uart_log;

use a121_rss::{AlignedBuffer, LogLevel, Rss};
use defmt_rtt as _;
use embedded_alloc::LlffHeap;
use panic_probe as _;
use static_cell::ConstStaticCell;
use xm125_fw::log::{FIRMWARE_MODULE, Level};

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
    clear_reset_vector_catch();
    let board = board::init();
    log_startup();

    #[cfg(not(feature = "rss-distance"))]
    let mut link = Link::new(board.uart);
    let mut pins = board.pins;
    // No error text: the Display of the error links the float formatter (see `error_text`).
    let Ok(rss) = Rss::new(board.spi, Some(log)) else {
        // A panic shows only in defmt, not in the UART log.
        defmt::panic!("RSS HAL registration failed");
    };
    rss.set_log_level(LogLevel::Info);

    // The distance demo writes its log lines to the UART after each result.
    #[cfg(feature = "rss-distance")]
    distance_demo::run(&rss, &mut pins, board.uart, BUFFER.take().as_mut_slice());

    #[cfg(not(feature = "rss-distance"))]
    server::run(&rss, &mut pins, &mut link, BUFFER.take().as_mut_slice())
}

/// Clears the core-reset vector catch that a debug session leaves in `DEMCR`.
///
/// probe-rs sets it while flashing. It survives the reset button and is only cleared by a
/// power-on reset, so after a debug session the next software reset (a UART break) would
/// halt the core at the reset vector. The hard-fault catch stays, so probe-rs still reports
/// faults.
fn clear_reset_vector_catch() {
    /// `DEMCR.VC_CORERESET`.
    const VC_CORERESET: u32 = 1;

    #[expect(
        unsafe_code,
        reason = "DEMCR is only writable through the raw register"
    )]
    // SAFETY: a read-modify-write of one debug control bit at startup, before interrupts
    // are enabled; nothing else in the firmware touches DEMCR.
    unsafe {
        (*cortex_m::peripheral::DCB::PTR)
            .demcr
            .modify(|value| value & !VC_CORERESET);
    }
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

/// Logs the firmware and RSS versions and the memory sizes.
///
/// The lines wait in the UART log until the first answer, so the host sees them after
/// its connect. The client drops the input of the first second after its reset.
fn log_startup() {
    uart_log::event(
        Level::Info,
        FIRMWARE_MODULE,
        format_args!(
            "xm125-fw {} started, RSS {}",
            env!("CARGO_PKG_VERSION"),
            a121_rss::version()
        ),
    );
    uart_log::event(
        Level::Info,
        FIRMWARE_MODULE,
        format_args!(
            "heap {HEAP_SIZE} B, radar buffer {BUFFER_SIZE} B, UART log buffer {} B",
            uart_log::CAPACITY
        ),
    );
}

/// Forwards the RSS log output to defmt and to the UART log, module `rss`.
///
/// `message` is the format string of the library without its arguments (see
/// [`a121_rss::LogFn`]), so numbers in it show as `%u` or similar.
fn log(level: LogLevel, module: &str, message: &str) {
    match level {
        LogLevel::Error => defmt::error!("{=str}: {=str}", module, message),
        LogLevel::Warning => defmt::warn!("{=str}: {=str}", module, message),
        LogLevel::Info => defmt::info!("{=str}: {=str}", module, message),
        LogLevel::Verbose | LogLevel::Debug => defmt::debug!("{=str}: {=str}", module, message),
    }

    uart_log::push(
        uart_level(level),
        "rss",
        format_args!("{module}: {message}"),
    );
}

/// Returns the UART log level of an RSS log level.
fn uart_level(level: LogLevel) -> Level {
    match level {
        LogLevel::Error => Level::Error,
        LogLevel::Warning => Level::Warning,
        LogLevel::Info => Level::Info,
        LogLevel::Verbose | LogLevel::Debug => Level::Debug,
    }
}
