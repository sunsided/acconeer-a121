//! The XM125 board: clocks, the SPI bus to the A121, the sensor pins, and the host UART.
//!
//! Pin use of the module (STM32L431CB, WLCSP49):
//!
//! | Signal          | Pin  | Peripheral   |
//! |-----------------|------|--------------|
//! | A121 SPI clock  | PA5  | SPI1 SCK     |
//! | A121 SPI MISO   | PA6  | SPI1 MISO    |
//! | A121 SPI MOSI   | PA7  | SPI1 MOSI    |
//! | A121 chip select| PB0  | GPIO output  |
//! | A121 ENABLE     | PB12 | GPIO output  |
//! | A121 INTERRUPT  | PB3  | GPIO input   |
//! | Host UART TX    | PA2  | USART2 TX    |
//! | Host UART RX    | PA3  | USART2 RX    |
//! | Host UART RTS   | PA1  | USART2 RTS   |
//! | Host UART CTS   | PA0  | USART2 CTS   |
//!
//! The XE125 board connects USART2 to its USB-to-UART bridge.

use a121_rss::SensorPins;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::mode::Blocking;
use embassy_stm32::rcc::{Pll, PllMul, PllPreDiv, PllRDiv, PllSource, Sysclk};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, Uart};
use embassy_time::{Delay, Duration, Instant, block_for};
use embedded_hal_bus::spi::{ExclusiveDevice, NoDelay};

use crate::link::DEFAULT_BAUDRATE;

/// SPI clock of the A121 bus in hertz. The A121 accepts up to 50 MHz.
const SPI_FREQUENCY_HZ: u32 = 40_000_000;

/// The SPI device of the A121: SPI1 with a software chip select.
pub type SensorSpi =
    ExclusiveDevice<Spi<'static, Blocking, spi::mode::Master>, Output<'static>, NoDelay>;

/// The enable pin, the interrupt pin and the delay source of the A121.
pub type Pins = SensorPins<Output<'static>, Input<'static>, Delay>;

/// The board peripherals that the server uses.
pub struct Board {
    /// The host UART, at [`DEFAULT_BAUDRATE`] with RTS/CTS flow control.
    pub uart: Uart<'static, Blocking>,
    /// The SPI device of the A121.
    pub spi: SensorSpi,
    /// The A121 control pins. The sensor is disabled.
    pub pins: Pins,
}

/// Sets the clocks to 80 MHz and configures all board peripherals.
///
/// Waits until the host releases the UART RX line first: a host that resets the server
/// with a UART break holds the line low, and the UART would see a framing error.
pub fn init() -> Board {
    let mut p = embassy_stm32::init(clock_config());

    wait_for_idle_rx(&mut p);

    let uart = Uart::new_blocking_with_rtscts(p.USART2, p.PA3, p.PA2, p.PA1, p.PA0, uart_config())
        .expect("the UART config is valid for an 80 MHz kernel clock");
    let bus = Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_config());
    let chip_select = Output::new(p.PB0, Level::High, Speed::VeryHigh);
    let spi = ExclusiveDevice::new_no_delay(bus, chip_select)
        .expect("the chip select is a GPIO output, which never fails");

    let pins = SensorPins {
        enable: Output::new(p.PB12, Level::Low, Speed::Low),
        interrupt: Input::new(p.PB3, Pull::Down),
        delay: Delay,
    };

    Board { uart, spi, pins }
}

/// Returns the clock config: HSI16 through the PLL to 80 MHz, as the stock firmware.
fn clock_config() -> embassy_stm32::Config {
    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi = true;
    config.rcc.pll = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL10,
        divp: None,
        divq: None,
        divr: Some(PllRDiv::DIV2),
    });
    config.rcc.sys = Sysclk::PLL1_R;

    config
}

/// Returns the SPI config of the A121 bus: mode 0, [`SPI_FREQUENCY_HZ`].
fn spi_config() -> spi::Config {
    let mut config = spi::Config::default();
    config.frequency = Hertz(SPI_FREQUENCY_HZ);

    config
}

/// Polls the UART RX pin until it is high.
fn wait_for_idle_rx(p: &mut embassy_stm32::Peripherals) {
    let rx = Input::new(p.PA3.reborrow(), Pull::None);
    while rx.is_low() {
        block_for(Duration::from_millis(10));
    }
}

/// Returns the host UART config: [`DEFAULT_BAUDRATE`], 8 data bits, no parity, 1 stop bit.
fn uart_config() -> usart::Config {
    let mut config = usart::Config::default();
    config.baudrate = DEFAULT_BAUDRATE;

    config
}

/// Returns the time since boot in milliseconds, wrapped to 32 bits.
pub fn millis() -> u32 {
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the clock wraps at 2^32 ms by design; clients use wrapping deltas"
    )]
    let millis = Instant::now().as_millis() as u32;

    millis
}
