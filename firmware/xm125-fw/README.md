# xm125-fw

Rust firmware for the STM32L431CB on the Acconeer XM125 module. It drives the A121 over
SPI through Acconeer's RSS library ([`a121-rss`](../../crates/a121-rss)) and serves the
Exploration Server protocol on the module UART. The XE125 board bridges that UART to USB,
so the host tools work as with the stock firmware:

```sh
cargo run -p a121 --example dump --features exploration -- /dev/ttyUSB0
task run:tui
```

> **Status: runs on an XE125 (first run 2026-12-01), flashed over the UART ROM bootloader.**
> SWD and the defmt log are not working yet. See the `xm125-fw` entries in
> [`docs/hardware-validation.md`](../../docs/hardware-validation.md).

## Build

The firmware links the licensed RSS library. The SDK is not part of this repository.

```sh
rustup target add thumbv7em-none-eabihf
task xfw:build      # ACCONEER_SDK_DIR defaults to vendor/acconeer-sdk/xm125
task xfw:test       # host tests of the protocol code, no SDK needed
```

Release build: about 109 KiB of the 128 KiB flash, and 34 KiB of the 64 KiB RAM in
static data (20 KiB radar buffer, 12 KiB heap for RSS, 1 KiB defmt buffer). The rest of
the RAM is stack. A debug build does not fit into the flash.

Feature `rss-distance` (`cargo build --release --features rss-distance`) replaces the
Exploration Server with Acconeer's distance detector (0.25 m to 3 m) and logs each result
over defmt. It is a bench check of `a121_rss::distance` and needs SWD. Release build:
about 118 KiB flash, the same 34 KiB static RAM.

The `core` float parser and formatter need about 27 KiB of flash, so the protocol code
converts its few float values with its own small routines (`src/decimal.rs`).

## Protocol subset

| Command | Answer |
|---|---|
| `get_system_info` | RSS version, sensor `a121`, 1 sensor, 1000 ticks per second, hw `xm125`, max 2 Mbaud |
| `get_sensor_info` | sensor 1, connected if it answers over SPI |
| `setup` | one group with sensor 1 only; calibrates, prepares, answers with the metadata |
| `start_streaming` / `stop_streaming` | frames with a JSON header and the IQ payload |
| `set_uart_baudrate` | 9600 to 2000000 baud; the answer goes out at the old rate |

- A UART break from the host resets the MCU, as on the stock firmware. The client sends
  one on connect.
- The tick of a result is a millisecond clock since boot (RSS has no time stamp).
- A setup always calibrates. A result with `calibration_needed` makes the firmware
  calibrate and prepare again before the next frame.
- `update_rate` in the setup limits the frame rate on the firmware side.
- A sensor error (for example an interrupt timeout) sends an error message; the firmware
  then starts the sensor again and waits for a new setup.
- Not supported: several groups or sensors, stored calibrations in the setup, log
  messages to the host (the RSS log goes to defmt), float fields sent as integers.

## Board

STM32L431CB at 80 MHz (HSI16 through the PLL, as the stock firmware). Pin use, from the
pin configuration of the SDK board files:

| Signal | MCU pin | Peripheral |
|---|---|---|
| A121 SPI SCK, MISO, MOSI | PA5, PA6, PA7 | SPI1 at 40 MHz, mode 0 |
| A121 chip select | PB0 | GPIO, active low |
| A121 ENABLE | PB12 | GPIO output, low at reset |
| A121 INTERRUPT | PB3 | GPIO input, pull-down |
| Host UART TX, RX | PA2, PA3 | USART2 |
| Host UART RTS, CTS | PA1, PA0 | USART2 hardware flow control |
| SWD | PA13 (SWDIO), PA14 (SWCLK) | debug port (reset default; the firmware keeps it) |

PB3 is also the SWO trace pin, so SWO tracing is not available. USART1 (PA9, PA10) is the
debug UART of the SDK examples; this firmware logs over RTT (defmt) instead.

## Memory map

The SDK linker script puts the application at the start of the flash (`0x0800_0000`, all
128 KiB) and uses the 64 KiB SRAM as one block at `0x2000_0000` (SRAM2 is aliased there
after SRAM1). There is no bootloader in the flash: the DFU button of the XE125 starts the
ST ROM bootloader in system memory, which the Acconeer flash tool uses. `memory.x`
therefore uses the same layout, and flashing over SWD overwrites the whole application
area. The ROM bootloader stays, so the stock firmware can always come back.

## Flash without a debug probe

The ST ROM bootloader takes the image over the XE125 USB port, as for the stock firmware.
Put the module into DFU mode (hold DFU, press and release RESET, release DFU), then:

```sh
task xfw:build
llvm-objcopy -O binary target/thumbv7em-none-eabihf/release/xm125-fw xm125-fw.bin
python3 -m acconeer.exptool.flash flash XE125 --image xm125-fw.bin --port /dev/ttyUSB0
```

Press RESET to start it. There is no defmt log this way.

## Flash and run (needs hardware)

```sh
task xfw:run        # probe-rs, chip STM32L431CBYx, prints the defmt log
```

SWD wiring of the debug probe (CMSIS-DAP, for example a DAP-Link):

| Probe | XE125 |
|---|---|
| SWDIO | SWDIO |
| SWCLK | SWCLK |
| GND | GND |
| VTref | 3.3 V (only for the level reference) |
| nRESET (optional) | RESET |

**To confirm at the bench:** the SDK documentation names SWD debuggers (J-Link, ST-LINK)
but does not show the XE125 debug header. Find the header and its pin order in the XE125
user guide or schematic before you connect the probe. Power the board over USB.

## Provenance

[`docs/DIARY.md`](../../docs/DIARY.md) records which sources this was built from and what was not
done (no disassembly, no SDK files in the repository).

## Restore the stock firmware

The ROM bootloader is always there. Put the module into DFU mode (hold DFU, press and
release RESET, release DFU), then:

```sh
task flash APP=exploration-server
```

Press RESET after flashing.
