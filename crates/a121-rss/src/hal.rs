//! The HAL of the RSS library: C callbacks that forward to Rust.
//!
//! The library calls the HAL through a static table of function pointers. The callbacks
//! find the SPI device and the log function in a global slot. [`Rss`](crate::Rss) fills
//! the slot when it is created and empties it when it is dropped.
//!
//! # Synchronization
//!
//! The slot is a `critical_section::Mutex`. A callback holds the critical section only
//! to take the SPI device out of the slot and to put it back, not during the transfer.
//! The library is single-threaded, so only one callback runs at a time.

use alloc::boxed::Box;
use core::alloc::Layout;
use core::cell::RefCell;
use core::ffi::{CStr, c_char, c_void};
use core::ptr::null_mut;

use critical_section::Mutex;
use embedded_hal::spi::SpiDevice;

use crate::Error;
use crate::buffer::BUFFER_ALIGN;
use crate::ffi::sys;

/// A function that receives the log output of the library.
///
/// The arguments are the level, the library module, and the message. The message is the
/// `printf` format string without its arguments: Rust cannot read C variadic arguments.
pub type LogFn = fn(LogLevel, &str, &str);

/// Level of a library log message, and the filter for [`Rss::set_log_level`](crate::Rss::set_log_level).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    /// Errors only.
    Error,
    /// Warnings and errors.
    Warning,
    /// Information, warnings and errors.
    Info,
    /// More details than [`LogLevel::Info`].
    Verbose,
    /// All messages.
    Debug,
}

/// The largest SPI transfer the library asks for, in bytes.
///
/// shortcut: fixed at the largest value; make it a parameter of `Rss::new` when an SPI
/// driver has a smaller DMA limit.
const MAX_SPI_TRANSFER_SIZE: u16 = u16::MAX;

/// Size of the header in front of each allocated block.
///
/// The header stores the block size for [`mem_free`]. Its size keeps the returned memory
/// aligned to [`BUFFER_ALIGN`].
const HEADER: usize = BUFFER_ALIGN;

/// The SPI device as a type-erased transfer function.
trait Bridge {
    /// Sends and receives `buffer` in place. Returns `false` if the transfer fails.
    fn transfer(&mut self, buffer: &mut [u8]) -> bool;
}

impl<S: SpiDevice<u8>> Bridge for S {
    fn transfer(&mut self, buffer: &mut [u8]) -> bool {
        self.transfer_in_place(buffer).is_ok()
    }
}

/// The content of the global slot while an [`Rss`](crate::Rss) exists.
struct State {
    /// The SPI device. `None` while a transfer uses it.
    spi: Option<Box<dyn Bridge + Send>>,
    /// The receiver of the log output.
    log: Option<LogFn>,
    /// An SPI transfer failed since the last [`take_spi_failure`].
    spi_failed: bool,
}

/// The global slot. `None` while no [`Rss`](crate::Rss) exists.
static STATE: Mutex<RefCell<Option<State>>> = Mutex::new(RefCell::new(None));

/// The HAL table that the library keeps a pointer to.
static TABLE: sys::acc_hal_a121_t = sys::acc_hal_a121_t {
    max_spi_transfer_size: MAX_SPI_TRANSFER_SIZE,
    mem_alloc: Some(mem_alloc),
    mem_free: Some(mem_free),
    transfer: Some(transfer),
    log: Some(LOG),
    optimization: sys::acc_hal_optimization_t { transfer16: None },
};

/// The non-variadic [`log`] callback, typed as the variadic C log function.
///
/// The SAFETY comment is on the `transmute`.
const LOG: unsafe extern "C" fn(sys::acc_log_level_t, *const c_char, *const c_char, ...) = {
    let log: extern "C" fn(sys::acc_log_level_t, *const c_char, *const c_char) = log;

    // SAFETY: on ARM (AAPCS) the first three arguments of a variadic call go in r0 to r2,
    // as for a non-variadic call, and the caller removes the variadic arguments. A callee
    // that reads only the first three arguments is therefore correct. The build script
    // enables this module only for ARM targets.
    unsafe {
        core::mem::transmute::<
            extern "C" fn(sys::acc_log_level_t, *const c_char, *const c_char),
            unsafe extern "C" fn(sys::acc_log_level_t, *const c_char, *const c_char, ...),
        >(log)
    }
};

/// Returns the HAL table for `acc_rss_hal_register`.
pub(crate) fn table() -> &'static sys::acc_hal_a121_t {
    &TABLE
}

/// Fills the global slot with `spi` and `log`.
///
/// # Errors
///
/// Returns [`Error::AlreadyInitialized`] if the slot is full.
pub(crate) fn install<S>(spi: S, log: Option<LogFn>) -> Result<(), Error>
where
    S: SpiDevice<u8> + Send + 'static,
{
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        if state.is_some() {
            return Err(Error::AlreadyInitialized);
        }

        *state = Some(State {
            spi: Some(Box::new(spi)),
            log,
            spi_failed: false,
        });

        Ok(())
    })
}

/// Empties the global slot and drops the SPI device.
pub(crate) fn uninstall() {
    let state = critical_section::with(|cs| STATE.borrow_ref_mut(cs).take());
    drop(state);
}

/// Returns `true` if an SPI transfer failed since the last call, and clears the flag.
pub(crate) fn take_spi_failure() -> bool {
    critical_section::with(|cs| {
        STATE
            .borrow_ref_mut(cs)
            .as_mut()
            .is_some_and(|state| core::mem::take(&mut state.spi_failed))
    })
}

/// The `mem_alloc` callback: allocates `size` bytes from the Rust global allocator.
///
/// Returns null if the allocator fails. The memory is aligned to [`BUFFER_ALIGN`].
extern "C" fn mem_alloc(size: usize) -> *mut c_void {
    let Some(layout) = size
        .checked_add(HEADER)
        .and_then(|total| Layout::from_size_align(total, HEADER).ok())
    else {
        return null_mut();
    };

    // SAFETY: `layout` has a non-zero size, because `HEADER` is not zero.
    let block = unsafe { alloc::alloc::alloc(layout) };
    if block.is_null() {
        return null_mut();
    }

    // SAFETY: `block` is valid for `HEADER` bytes and aligned to `HEADER`, which is at
    // least the size and alignment of `usize`.
    #[expect(
        clippy::cast_ptr_alignment,
        reason = "the block is aligned to HEADER, at least the alignment of usize"
    )]
    unsafe {
        block.cast::<usize>().write(layout.size());
    }

    // SAFETY: the block is `HEADER + size` bytes long, so the result stays inside it.
    unsafe { block.add(HEADER) }.cast()
}

/// The `mem_free` callback: frees memory from [`mem_alloc`].
extern "C" fn mem_free(ptr: *mut c_void) {
    if ptr.is_null() {
        return;
    }

    // SAFETY: `ptr` comes from `mem_alloc`, so the block starts `HEADER` bytes before it.
    let block = unsafe { ptr.cast::<u8>().sub(HEADER) };

    // SAFETY: `mem_alloc` wrote the block size at the start of the block.
    #[expect(
        clippy::cast_ptr_alignment,
        reason = "mem_alloc aligns the block to HEADER, at least the alignment of usize"
    )]
    let size = unsafe { block.cast::<usize>().read() };
    let Ok(layout) = Layout::from_size_align(size, HEADER) else {
        return;
    };

    // SAFETY: `mem_alloc` allocated `block` with this layout.
    unsafe { alloc::alloc::dealloc(block, layout) };
}

/// The `transfer` callback: sends and receives `size` bytes at `buffer` over SPI.
///
/// shortcut: one SPI device for all sensor IDs; dispatch on `_sensor_id` when a board has
/// more than one sensor.
extern "C" fn transfer(_sensor_id: sys::acc_sensor_id_t, buffer: *mut u8, size: usize) {
    if buffer.is_null() {
        return;
    }

    // SAFETY: the library gives a buffer that is valid for reads and writes of `size`
    // bytes during this call and that it does not touch during the call.
    let buffer = unsafe { core::slice::from_raw_parts_mut(buffer, size) };

    let spi = critical_section::with(|cs| {
        STATE
            .borrow_ref_mut(cs)
            .as_mut()
            .and_then(|state| state.spi.take())
    });
    let Some(mut spi) = spi else {
        return;
    };

    let ok = spi.transfer(buffer);

    critical_section::with(|cs| {
        if let Some(state) = STATE.borrow_ref_mut(cs).as_mut() {
            state.spi = Some(spi);
            state.spi_failed |= !ok;
        }
    });
}

/// The `log` callback: forwards a library message to the [`LogFn`] of the slot.
extern "C" fn log(level: sys::acc_log_level_t, module: *const c_char, format: *const c_char) {
    let receiver = critical_section::with(|cs| STATE.borrow_ref(cs).as_ref().and_then(|s| s.log));
    let Some(receiver) = receiver else {
        return;
    };

    // SAFETY: the library passes NUL-terminated strings that are valid during the call.
    let (module, format) = unsafe { (c_str(module), c_str(format)) };
    receiver(LogLevel::from_raw(level), module, format);
}

/// Returns the C string at `ptr` as `&str`, or a placeholder if it is null or not UTF-8.
///
/// # Safety
///
/// `ptr` must be null or point to a NUL-terminated string that is valid for `'a`.
unsafe fn c_str<'a>(ptr: *const c_char) -> &'a str {
    if ptr.is_null() {
        return "";
    }

    // SAFETY: the caller guarantees a valid NUL-terminated string.
    unsafe { CStr::from_ptr(ptr) }
        .to_str()
        .unwrap_or("<not UTF-8>")
}
