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
> SWD and the defmt log are not working yet; the firmware also logs over the host UART
> (see [Logs without SWD](#logs-without-swd)). See the `xm125-fw` entries in
> [`docs/hardware-validation.md`](../../docs/hardware-validation.md).

## Build

The firmware links the licensed RSS library. The SDK is not part of this repository.

```sh
rustup target add thumbv7em-none-eabihf
task xfw:build      # ACCONEER_SDK_DIR defaults to vendor/acconeer-sdk/xm125
task xfw:test       # host tests of the protocol code, no SDK needed
```

Release build: about 112 KiB of the 128 KiB flash, and 36 KiB of the 64 KiB RAM in
static data (20 KiB radar buffer, 12 KiB heap for RSS, 2 KiB UART log buffer, 1 KiB
defmt buffer). The rest of the RAM is stack. A debug build does not fit into the flash.

Feature `rss-distance` (`cargo build --release --features rss-distance`) replaces the
Exploration Server with Acconeer's distance detector (0.25 m to 3 m) and logs each result
over defmt and the host UART. It is a bench check of `a121_rss::distance`. Release build:
about 123 KiB flash, the same 36 KiB static RAM.

Feature `uart-log-warning` sends only `ERROR` and `WARNING` log messages to the host UART.
The default also sends `INFO`. defmt is not affected.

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
- Log messages go to the host as `{"status":"log",...}` lines (see below).
- Not supported: several groups or sensors, stored calibrations in the setup, float
  fields sent as integers.

## Logs without SWD

The firmware sends its log output to the host UART as Exploration protocol log messages,
as the stock server does. defmt (RTT) gets the same output.

```text
{"status":"log","level":"INFO","timestamp":1520,"module":"exploration_server","log":"calibrated at 27 degC"}
```

- `level`: `ERROR`, `WARNING`, `INFO` or `DEBUG`. RSS levels `VERBOSE` and `DEBUG` become
  `DEBUG`. Only `INFO` and more important levels go out (`WARNING` and `ERROR` with
  feature `uart-log-warning`).
- `timestamp`: milliseconds since boot, the clock of the result `tick`.
- `module`: `rss` for the RSS library log (the text starts with the RSS module name),
  `xm125-fw` for startup and UART events, `exploration_server` for setups, calibrations
  and sensor errors. The client adds an `ERROR` log of a module other than
  `exploration_server` to the next server error, as the Python tool does.
- The RSS log callback receives only the `printf` format string, not its arguments
  (Rust cannot read C variadic arguments). Numbers in RSS log lines show as `%u` or
  similar.
- The firmware keeps the lines in a 2 KiB buffer and sends them before its next answer
  or frame header, never inside a header line or a result payload. Lines that do not fit
  are dropped; the next flush reports how many. Startup lines (firmware and RSS versions,
  heap and buffer sizes) thus arrive with the answer to the first command, after the
  client's reset and input flush.
- A panic shows only in defmt.

To see the logs at the bench, run the `dump` example. It prints each log message as a
`log` line between the frames:

```sh
cargo run -p a121 --example dump --features exploration -- /dev/ttyUSB0
```

The `rss-distance` demo does not serve the protocol. It writes the same JSON lines after
each detector result, with distances in millimeters and strengths in whole dB. Read them
with any serial terminal at 115200 baud, for example `picocom -b 115200 /dev/ttyUSB0`.
The UART has RTS/CTS flow control, so the demo can block until a terminal opens the port
(this depends on the USB bridge).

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
debug UART of the SDK examples; this firmware logs over RTT (defmt) and the host UART
(USART2) instead.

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

Press RESET to start it. There is no defmt log this way; use the UART log
([Logs without SWD](#logs-without-swd)).

## Flash and run (needs hardware)

```sh
task xfw:run        # probe-rs, chip STM32L431CBYx, prints the defmt log
```

The ribbon cable alone is the setup in use since 2026-12-02; the jumper wires were only
needed to find the faults (see `docs/DIARY.md`, "SWD on the XE125").

SWD wiring (STLINK-V3SET, checked on 2026-12-02): the STDC14-to-MIPI10 ribbon from the
ST-LINK **module's own** STDC14 socket (not the MB1440 adapter board) to the XE125 10-pin
1.27 mm header, red stripe on pin 1 (the pin with 3.3 V). In the wrong orientation the probe
reports about 0.66 V target voltage.

The ribbon carries SWDIO, SWCLK, GND, NRST and VTref. `--connect-under-reset` works through
it; it leaves the core halted, and `probe-rs reset` starts it. Whether the STM32 answers depends on the
firmware, not on the cable:

- **Stock Acconeer firmware:** no SWD answer. Put the module into DFU mode (hold DFU, press and
  release RESET, release DFU); the ROM bootloader answers on SWD.
- **`xm125-fw`:** answers on SWD while it runs, so later flashes need no DFU mode.

The 20-pin 2.54 mm header also has SWD-IO, SWD-CLK and RESET; jumper wires there work as
well. Never take VTref from `VIN`, `VIN_EXT` or `1V6`: VTref senses the I/O level, and VIN may
be 5 V, which the probe does not tolerate. The MKR can stay connected to the XE125.

- Flash in DFU mode without a reset sequence, choosing the probe explicitly when several are
  connected:

  ```sh
  probe-rs run --chip STM32L431CBYx --probe 0483:374f:<serial> target/thumbv7em-none-eabihf/release/xm125-fw
  ```

- **After a debug session, a UART break leaves the core halted.** The firmware resets itself
  on a UART break, and probe-rs leaves the reset and hard-fault vector catch set in `DEMCR`
  (`0x401` was read). The RESET button does not clear it; only a power-on reset does. Clear it
  over SWD (firmware from this version on clears the reset catch itself at startup, so
  this is only needed once, for an older image):

  ```sh
  probe-rs write --chip STM32L431CBYx --probe <probe> b32 0xE000EDFC 0
  ```

- While probe-rs is attached, defmt blocks when its buffer is full. Keep `probe-rs attach`
  running for as long as the firmware logs, or power-cycle after detaching.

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

## License

`MIT OR Apache-2.0` only. Unlike the rest of the repository, this code is not offered under the
EUPL: it links Acconeer's RSS library, and Acconeer's license forbids combining the library so
that it becomes subject to open-source terms such as a copyleft license.
