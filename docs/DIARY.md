# Development diary

This diary records how the firmware and the RSS bindings in this repository were built:
which sources were used for what, under which license, and what was not done. It exists so
that the origin of every part of `crates/a121-rss` and `firmware/xm125-fw` can be traced
later, in particular with respect to Acconeer's software license.

Entries are added in the same pull request as the change they describe. Dates are
calendar dates (Europe/Berlin).

## Ground rules

These rules applied to all work below. Where a rule was given to an automated coding agent,
it was part of that agent's written task.

1. **Acconeer license.** The Acconeer A121 SDK is used under Acconeer's limited license
   agreement, accepted on 2026-12-01 when the stock XM125 firmware was first flashed with
   Acconeer's flash tool (`acconeer.exptool.flash --fetch`). Under that agreement the
   licensed materials (the RSS libraries, headers, documentation and firmware images) are
   not redistributed, not reverse engineered, and not used to derive algorithms.
2. **Nothing from the SDK is committed.** The SDK lives in `vendor/acconeer-sdk/`, which is
   listed in `.gitignore`. No header, library, generated binding, firmware image or
   documentation text from it is in the repository. `git ls-files` lists no `.h`, `.a`,
   `.bin`, `.elf` or `.hex` file.
3. **No disassembly, no decompilation.** No disassembler, decompiler or similar tool was run
   on the RSS libraries or on Acconeer firmware images. The libraries are linked unchanged.
4. **The RSS library is used only through its published API.** The functions, types and
   constants declared in the SDK headers are the interface Acconeer ships for integrating
   the library. The bindings are generated from these headers at build time on the user's
   machine and are not stored.
5. **Algorithms come only from open-source code.** Native Rust signal processing and
   detectors are ports of acconeer-python-exploration ("exptool"), which is published
   under the BSD-3-Clause-Clear license. They carry that attribution (see `REUSE.toml`).
   Golden tests compare them against exptool, never against the RSS detector libraries.
6. **Board facts are written in our own words.** Pin assignments, clock settings and the
   memory layout were read from the SDK's board configuration and are described in our own
   words. Pin numbers and addresses are facts about the hardware; no code, comment or prose
   from the SDK was copied.
7. **Reference measurements are not benchmarks.** Values measured with the stock firmware
   (frame interval, noise floor, peak level) serve only as a reference that our own
   implementation behaves the same. They are not published as performance comparisons of
   Acconeer's software (see the note in `docs/hardware-validation.md`).
8. **Black-box observation only.** Behaviour of the stock firmware was only observed from
   the outside: through its documented serial protocol, with our own client and exptool.
   A planned option, logging the SPI transfers of the A121 through our own HAL callbacks,
   has not been used so far.

## Sources

| Source | License | Used for | How |
|---|---|---|---|
| Acconeer A121 SDK 1.14.0, XM125 package (`vendor/acconeer-sdk/xm125`) | Acconeer limited license | RSS API headers, static libraries | bindgen at build time; libraries linked unchanged |
| Same SDK: `xm125.ioc`, board and integration sources (`Src/`, delivered as C source), linker script, makefile | Acconeer limited license | pin assignments, clock tree, flash/RAM layout, how the stock server treats a UART break | read for facts; written in own words in `firmware/xm125-fw/README.md`, `memory.x`, `src/board.rs` |
| Same SDK: register protocol headers (`Inc/*_reg_protocol.h`) and I²C user guides (`doc/XM125 I2C * User Guide.pdf`) | Acconeer limited license | register addresses, bit fields, enum values, default values, units and command semantics of the XM125 I²C applications | read for facts; registers described in own words in `crates/xm125-registers`, behaviour modelled in own code in `crates/xm125-sim` |
| acconeer-python-exploration (exptool) 7.18.2 | BSD-3-Clause-Clear | Exploration Server protocol semantics; signal processing and detector algorithms | protocol re-implemented; algorithms ported with attribution; golden test data |
| Stock Exploration Server firmware on the XE125 | Acconeer limited license | reference behaviour of the protocol and frame data | observed over USB serial only |
| STM32L431 reference manual, embassy-stm32, probe-rs | public / open source | MCU peripherals, HAL, flashing | normal use |

## Log

### 2026-12-01: license and project rules

- Flashed the stock XM125 Exploration Server with Acconeer's flash tool and accepted the
  Acconeer license in the process.
- Decided: never commit SDK files; no disassembly; RSS bindings generated at build time
  against a local SDK (`ACCONEER_SDK_DIR`); native algorithms only from exptool.
- `vendor/acconeer-sdk/` added to `.gitignore`.

### 2026-12-01: coverage matrix (#6)

- `docs/coverage.md` lists A121 capabilities. Capabilities are described in our own words;
  SDK headers were read for their API surface (function names), not copied.

### 2026-12-01: `a121-rss` crate (#8)

- `crates/a121-rss/build.rs` runs bindgen on the SDK headers that declare the RSS API
  (`acc_rss_a121.h`, `acc_sensor.h`, `acc_processing.h`, `acc_config.h`,
  `acc_config_subsweep.h`, `acc_version.h`; the HAL definitions come in through these) and
  writes the result
  to cargo's `OUT_DIR`, which is not tracked. Header comments are not generated.
- To compile the headers for a freestanding target, the build script writes two minimal
  stand-in headers (`inttypes.h`, `stdlib.h`) of its own, with only fixed-width integers
  and `size_t`.
- The HAL callbacks (SPI transfer, memory, log) are implemented in Rust from the function
  types declared in the HAL header. Calibration is done as the SDK's public example
  integration describes it (reset, step loop with interrupt waits).
- Without the SDK the crate builds without the bindings, so docs and CI work without any
  Acconeer material.
- `publish = false`; the README asks users to obtain the SDK themselves and to read the
  license's open-source clause before distributing anything built with it.

### 2026-12-01: `xm125-fw` firmware (#11)

- Built blind first, without hardware. Board facts taken from the SDK's `xm125.ioc` and
  board sources, written down in our own words: 80 MHz from HSI16 via the PLL; A121 on SPI1
  (PA5/PA6/PA7, chip select PB0); ENABLE on PB12; INTERRUPT on PB3; host UART on USART2
  (PA2/PA3, RTS PA1, CTS PA0); application at `0x0800_0000` with the full 128 KiB flash and
  64 KiB RAM; no bootloader in flash (DFU uses the ST ROM bootloader).
- The firmware serves the Exploration Server protocol as our own `a121` client and exptool
  speak it; the message format follows those two clients.
- The SDK ships the stock server's STM32 integration as C source
  (`Src/integration/acc_exploration_server_stm32.c` and the other integration files). These
  sources were read, as delivered source code, for how the stock server handles the UART.
  Two behaviours were re-implemented in our own Rust code: a UART break resets the MCU, and
  the server waits for RX to go high at boot. No code was translated or copied from them.
- First link of `libacconeer_a121.a`: the library linked without changes to `a121-rss`.
  Rust's float parsing and formatting were replaced by a small own `decimal` module to fit
  in flash.
- Hardware run (2026-12-01): SWD did not attach. The STLINK-V3SET on the XE125 10-pin
  header reported 0.66 V target voltage with the board powered at 3.3 V; a correct VTref
  connection would read about 3.3 V, so the probe connection was not right (wiring or
  header pinout). No further SWD attempt was made. Because of this, the firmware was flashed over the ST ROM bootloader with Acconeer's flash tool
  (`flash XE125 --image xm125-fw.bin`). Testing was done only through the serial protocol:
  connect, our own error messages, reconnect by UART break, frame timing, range profile
  level. One timing fix followed (start the next measurement before sending a frame). No
  SPI tracing, no memory dumps, no debugger session took place.

### 2026-12-01: XM125 I²C presence app

- Read two SDK files: `Inc/presence_reg_protocol.h` and
  `doc/XM125 I2C Presence Detector User Guide.pdf` (converted to text with `pdftotext` in a
  scratch directory outside the repository). No other SDK file was opened for this change.
- Facts taken from them: the register addresses (`0x0003`, `0x0010` to `0x0013`, `0x0020`,
  `0x0040` to `0x0057` without `0x0042`, `0x0080`, `0x0100`, `0xFFFF`); the bit positions of
  the detector status and the presence result; the profile and command enum values; the
  default value and unit of each configuration register (mm, mHz, ms, milli-units); the
  0 to 30 s range of the inter-frame presence timeout; and the command semantics (apply the
  configuration, start and stop the detector, reset before a new configuration, busy and
  error bits, the sticky flag that a read clears, detection on `MISC_GPIO0`).
- Everything is described in our own words in `crates/xm125-registers/src/presence.rs`,
  the simulation model and the driver docs. No header text, comment or user guide prose was
  copied. The HWAAS limit of 1 to 511 in the driver validation comes from general A121
  knowledge, not from these two files.
- The simulation model (`crates/xm125-sim`) is our own behavioural model of the documented
  register interface. It is not derived from Acconeer code; the presence filters are not
  modelled.
- No disassembly, decompilation or inspection of firmware images (`i2c_presence_detector.bin`
  or any other) took place. The stock presence image was then flashed with Acconeer's
  flash tool (`task flash APP=presence`) and tested only through its documented I²C
  registers, by our own driver on the MKR.

### 2026-12-01: XM125 I²C breathing and cargo apps (M5)

- Read four SDK files: `Inc/ref_app_breathing_reg_protocol.h`,
  `Inc/example_cargo_reg_protocol.h`,
  `doc/XM125 I2C Breathing Reference Application User Guide.pdf` and
  `doc/XM125 I2C Cargo Example Application User Guide.pdf` (both guides converted to text
  with `pdftotext` in a scratch directory outside the repository). No other SDK file was
  opened for this change. The general A121 user guides of the two applications, which the
  I²C guides refer to, were not read.
- Facts taken for the breathing app (ID 3): the register addresses (`0x0003`, `0x0010` to
  `0x0012`, `0x0040` to `0x004C`, `0x0100`); the bit positions of the application status
  (the same layout as the presence detector) and of the breathing result (ready, sticky,
  temperature); the values of the application state, profile and command enums; the
  default value and unit of each configuration register (mm, mHz, s, breaths per minute,
  milli-units); the breathing rate in milli-breaths per minute, 0 without a rate; and the
  command semantics (apply, start and stop the app, reset before a new configuration,
  busy and error bits, application errors only in the status, the sticky flag that a read
  clears).
- Facts taken for the cargo app (ID 4): the register addresses (`0x0003`, `0x0004`,
  `0x0010` to `0x0019`, `0x0020` to `0x0026`, `0x0030`); the bit positions of the
  application status (OK bits 0 to 7, error bits 8 and 10 to 17, busy bit 18) and of the
  result header (temperature, two valid bits); the command enum values; the valid container
  sizes (10, 20, 40 ft); the units (mm, %, mHz, milli-units); that the guide gives no
  power-up values for the configuration registers, except that presence is off until
  enabled; that each measurement command needs its activation register; that the presence
  measurement is a burst of about 5 s; and the shared command flow (apply, measure, reset).
- Everything is described in our own words in `crates/xm125-registers/src/breathing.rs`
  and `cargo.rs`, the simulation model and the driver docs. No header text, comment or user
  guide prose was copied. The HWAAS limit of 1 to 511 again comes from general A121
  knowledge. The checks in `CargoConfig::validate` and `BreathingConfig::validate` beyond
  the documented facts (for example, the lowest breathing rate below the highest) are our
  own assumptions.
- Because the cargo guide gives no power-up values, `CargoConfig` writes a tuning register
  only when the host sets it. The values in the simulation model for these registers, and
  its use of the nominal 10, 20 and 40 ft lengths as container lengths, are our own
  assumptions, marked as such in the model.
- The simulation model (`crates/xm125-sim`) is our own behavioural model of the documented
  register interfaces. It is not derived from Acconeer code. The breathing analysis and the
  cargo algorithms are not modelled: the model reports the rate and the distances that the
  test sets.
- Review of PR #20: the same four files were read again, and no other SDK file. Facts
  checked: the cargo status has no bit 9 (its header defines 18 status fields, bits 0 to 8
  and 10 to 18), so bit 9 stays reserved and out of the error mask. The setup examples of
  both user guides accept a configuration only if the status equals all eight OK bits. The
  driver now requires all eight OK bits for these two applications, not only
  `CONFIG_APPLY_OK`. The presence detector keeps its check; its guide was not read again.
- No disassembly, decompilation or inspection of firmware images
  (`i2c_ref_app_breathing.bin`, `i2c_example_cargo.bin` or any other) took place. Neither
  app has been flashed or run on hardware yet; the bench checks are listed in
  `docs/hardware-validation.md`.

### 2026-12-02: `a121-rss` distance and presence detector wrappers (M2 follow-up)

- SDK files read for this change, and no others:
  - `Inc/acc_detector_distance.h`, `Inc/acc_detector_distance_definitions.h` and
    `Inc/acc_detector_presence.h`, completely. They are the published API of the two
    detector libraries.
  - `Src/examples/getting_started/example_detector_distance.c` (completely) and
    `Src/examples/getting_started/example_detector_presence.c` (the main loop and the
    calibration helper, about lines 100 to 330), only for the call order.
  - The `#include` lines of the three headers, and five lines of
    `Inc/acc_definitions_a121.h` (the profile enum values, found with `grep`). The other
    headers that the detector headers include were already part of the bindgen input
    of #8 and were not read again.
  - File names in `Inc/`, `lib/` and `Src/` (directory listings), to find the headers, the
    library names and the examples.
- Facts taken: the function, type and constant names (bindgen generates the bindings from
  the three headers at build time; they are not stored); the fields of the distance
  result, the presence result and the presence metadata; the enum values of the threshold
  method, the peak sorting and the reflector shape; the size of the dynamic calibration
  result (8 bytes) and the limit of 10 distances; the parameter ranges that the headers
  state (signal quality -10 to 35 dB, threshold sensitivity 0 to 1, at least 6 sweeps per
  frame, a positive frame rate, a presence timeout of 0 to 30 s).
- Call order taken from the examples, implemented in own Rust code: distance: create the
  config and set it, create the detector, get the buffer and static calibration sizes,
  calibrate the sensor, calibrate the detector in steps with interrupt waits; for each
  result, repeat prepare, measure, wait, read and process until a result is available; on
  `calibration_needed`, calibrate the sensor and update the detector calibration.
  Presence: create the config and the detector (with its metadata), get the buffer size,
  calibrate the sensor, prepare once, then measure, wait, read and process per frame; on
  `calibration_needed`, calibrate the sensor and prepare again.
- Not taken: header comments and example code, including the example presets. The config
  types keep `None` for the library defaults, so no default value was copied. All docs
  are written in our own words. The 0.25 m to 3 m range of the firmware demo is the range
  of the radar apps' existing `distance-detector` preset.
- `libacc_detector_distance_a121.a` and `libacc_detector_presence_a121.a` are linked
  unchanged, before `libacconeer_a121.a`. The first link of the distance detector (the
  `xm125-fw` feature `rss-distance`) failed with two undefined symbols, `cabsf` and
  `cexpf`: the C99 complex functions, which bare-metal Rust has no C library for. Only the
  linker's own error message was used. `crates/a121-rss/src/ffi/complex.rs` defines
  them from their C99 definitions with `libm`. No symbol table, disassembly or other
  inspection of the libraries took place.
- Nothing from the SDK is committed. Nothing ran on hardware; the bench checks are in
  `docs/hardware-validation.md`.

### 2026-12-02: UART log of `xm125-fw`

- Reason: SWD does not attach on the XE125 at the bench (see the #11 entry), so the defmt
  log is not visible. The firmware now also sends its log output to the host UART as
  Exploration protocol log messages. defmt stays as it was.
- No SDK file was read for this change. The log message shape (`status`, `level`,
  `timestamp`, `module`, `log`) and the client behavior come from our own `a121` client
  (`crates/a121/src/exploration`), which follows exptool. The level names are the ones our
  client documents. The module name `exploration_server` for the server's own events
  follows the client rule that leaves logs of that module out of the error context.
- The RSS log callback still gets only the format string, not its arguments; this is the
  limit of the existing `a121-rss` callback (#8), not a new one.
- Separately, the main session (not the agent that wrote this change) read the debugging
  section of the SDK's `doc/XM125 Software User Guide.pdf` ("4.1 Using a Debugger", the
  J-Link and ST-LINK paragraphs), converted to text with `pdftotext` outside the
  repository, to check whether the XM125 supports SWD. Facts taken: SWD debugging with
  J-Link or ST-LINK is supported; an application that sleeps puts the SWD pins into
  analog mode, so connecting the reset line is recommended. Nothing was copied.
- Nothing ran on hardware; the bench checks are in `docs/hardware-validation.md`.

### 2026-12-02: SWD on the XE125, from blocked to the ribbon cable alone

How the debug connection to the XM125's STM32 was found, step by step, at the bench. Only
our own probe, cable and firmware were involved; no Acconeer software was read, inspected
or traced for this beyond the guide section listed in the UART log entry above.

- **First attempts (2026-12-01 and the start of 2026-12-02):** STLINK-V3SET with the STDC14-to-MIPI10 ribbon on the
  XE125's 10-pin 1.27 mm header. The probe either read about 0.66 V target voltage or got no
  SWD answer (`JtagNoDeviceConnected`), also under reset and in DFU mode. Firmware was
  flashed over the UART ROM bootloader instead, and the firmware log moved to the UART.
- **Causes, found later:**
  - The ribbon sat on the MB1440 adapter board instead of the ST-LINK module's own STDC14
    socket.
  - One plug orientation puts VTref on the wrong pin (the 0.66 V reading). Pin 1 of the
    10-pin header carries 3.3 V.
  - The stock Acconeer firmware does not answer on SWD at all; earlier checks always ran
    against it.
- **Unblocking:** jumper wires from the ST-LINK adapter's 2.54 mm pins to the XE125's 20-pin
  header (SWD-IO, SWD-CLK, GND, RESET), VTref from pin 1 of the 10-pin header through the
  ribbon, module in DFU mode. `probe-rs` then saw the Cortex-M4 and its ST ROM table, and
  `xm125-fw` was flashed over SWD. From then on our firmware kept SWD enabled.
- **Two pitfalls on the way, both in our own tooling and firmware:** probe-rs left the
  core-reset vector catch in `DEMCR`, so a UART-break reset halted the core; the firmware now
  clears that bit at startup (#29). And defmt blocks when its buffer is full after the
  probe detaches.
- **Back to the ribbon:** with `xm125-fw` running, the jumpers were removed one at a time
  (SWDIO, SWCLK, then GND and NRST). SWD and `--connect-under-reset` kept working, so the
  ribbon carries SWDIO, SWCLK, GND, NRST and VTref.
- **Since then:** the ribbon cable alone is used for SWD. Only the first flash from the stock
  firmware needs DFU mode.

### 2026-12-02: breathing rate unit (bench finding)

- On hardware, the I²C breathing app reported raw Breathing Rate values of 7–8 for one person
  standing still, while the person counted about 10 breaths per minute. As milli-breaths per
  minute, which the driver assumed, that would be 0.008 bpm.
- To check the unit, the main session read, in addition to the files listed in the breathing
  and cargo entry: the Breathing Rate register description (section 6.2.6) and the example's
  `printf` of the rate in `doc/XM125 I2C Breathing Reference Application User Guide.pdf`
  (converted with `pdftotext` outside the repository), and grepped
  `Inc/ref_app_breathing_reg_protocol.h` for the rate defines. Facts taken: the description
  says the value is "a factor 1000 larger than the RSS value", while the example prints the
  raw value as bpm; the header states no unit. Nothing was copied.
- Decision: the hardware wins. `xm125` 0.4.0 reads the register as whole breaths per minute
  (`BreathingResult::rate_bpm`, `rate()`), and the register docs note the guide's statement.

### 2026-12-02: license review and follow-ups

A structured first assessment of Acconeer's "Limited License Agreement" (LLA) was made with
an AI legal-analysis skill; it is not legal advice. The LLA text was read from Acconeer's
public page (`developer.acconeer.com/software-license-agreement/`).

- **Which SDK files the LLA covers.** The example and integration sources in the SDK
  (`Src/integration/*.c`, `Src/*.c`, the `example_*` and `ref_app_*` headers) carry the
  **BSD 3-Clause** license (`LICENSES/license_acconeer.txt`), which the LLA ranks above
  itself (section 6). The integration sources read for the `xm125-fw` UART behavior (see
  the `xm125-fw` entry) are therefore open source. The core API headers (`acc_*.h`, the
  `*_reg_protocol.h` register protocols), the RSS libraries and the PDF documentation are
  "All rights reserved" and fall under the LLA.
- **Decisions taken:**
  - `a121-rss` and `xm125-fw` are licensed `MIT OR Apache-2.0` only, without the EUPL, because
    they link the RSS library and section 6 forbids combining it so that it becomes subject to
    open-source terms.
  - The repository publishes no performance figures of Acconeer software (section 2 forbids
    disclosing benchmark results). `docs/hardware-validation.md` keeps our own values, exptool
    values and bench values (tape measure, counted breaths), and only says whether Acconeer's
    firmware works and whether our implementation matches it. The four characterization
    reports measured through the stock firmware were removed from the repository;
    `docs/characterization/*.json` is now ignored by git.
- **Check of the register maps:** a scripted comparison of 601 comment lines of 45 characters
  or more from the licensed headers (the register protocols, `acc_rss_a121.h`,
  `acc_detector_*.h`, `acc_config.h`) against all crate sources and docs found no copied
  text. The register maps contain only facts (addresses, fields, values).
- **Native A121 driver (M11):** stays gated. Besides copyright, the LLA forbids using the
  licensed materials to create a product that competes with them (section 2), the A121
  register interface is not public, and no patent license is granted. A written check by a
  lawyer for Swedish/EU licensing and competition law comes first.

### 2026-12-02: compensation techniques in native DSP (M10)

New module `crates/a121-dsp/src/compensation.rs` (Clear BSD port, listed in `REUSE.toml`).
Sources, all public:

- exptool 7.18.2 wheel from PyPI (`acconeer_exptool-7.18.2-py3-none-any.whl`), files
  read: `a121/algo/_utils.py` (`get_temperature_adjustment_factors`,
  `get_distance_offset`, `calculate_loopback_peak_location`),
  `a121/algo/distance/_processors.py` (close range: loopback angle,
  `_apply_phase_jitter_compensation`, `PHASE_JITTER_RESTART_STD`),
  `a121/algo/vibration/_processor.py` (loopback phase correction of the low frequency
  enhancement), `a121/algo/obstacle/_detector.py` (offset calibration with loopback),
  `a121/_core/entities/configs/subsweep_config.py` (docstrings of `enable_loopback`,
  `phase_enhancement`, `iq_imbalance_compensation`) and
  `a121/_core/communication/exploration_protocol/_no_iq_imb_comp.py` (only drops the IQ
  imbalance key for old servers; no algorithm).
- Acconeer's public handbook page "Loopback"
  (`docs.acconeer.com/en/latest/radar_data_and_control/a121/in_depth_topics/loopback.html`):
  what loopback is, its use as distance offset and phase-jitter reference, and the
  descriptions of phase enhancement and IQ imbalance compensation.

Most of it was already ported with the distance detector; the module gathers it and the
distance processor and vibration app now call it. New: `CoherentBackground` averages
several leakage frames, each rotated to the first frame's loopback phases (exptool records
one frame; with one frame the result is the same). The handbook describes IQ imbalance
compensation and phase enhancement only in words, without a model or coefficients, and
both run in the sensor software behind config flags. They were not implemented and not
derived from RSS. Golden data: `tests/fixtures/compensation.py` runs exptool on synthetic
frames. No SDK header, library or PDF was used; no RSS output was compared; no hardware
was used.

### 2026-12-03: heapless 0.9 in the firmware

`firmware/xm125-fw` and `crates/a121-rss` move from `heapless` 0.8 to 0.9.4, and xm125-fw
from `serde-json-core` 0.6 to 0.7 (which uses `heapless` 0.9). The only code change is the
error type of `heapless::Vec::extend_from_slice` (`CapacityError` instead of `()`). Sources:
the `heapless` and `serde-json-core` crates on crates.io. No SDK header, library or
documentation was read; the thumb build linked the RSS library unchanged from the local,
untracked `vendor/acconeer-sdk/`. No hardware was used.
