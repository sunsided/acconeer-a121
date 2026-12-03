# Hardware validation backlog

Changes merged without a hardware run. Each entry lists the check to do on real hardware
and where it came from. Remove an entry once it passes; open an issue or PR if it fails.

Hardware: XE125 (XM125, PB41 v1.2) over USB, Arduino MKR WiFi 1010 as I²C host.

> **No performance figures of Acconeer software.** Acconeer's license forbids disclosing
> performance benchmark results of its software. Numbers in this file are therefore our own:
> from our implementation, from exptool (open source), or from the bench itself (tape
> measure, counted breaths). Where Acconeer's firmware or libraries are involved, the entries
> only say whether something works and whether our implementation matches the stock firmware.

## Pending

### Radar detector modes

Firmware: stock Exploration Server on the XE125. Run each check in `radar-tui` and
`radar-gui` (`task run:tui -- --preset distance-detector`, keys `4` and `5` switch modes;
the GUI preset box has the same entries).

Distance detector (`--preset distance-detector`, 0.25 m to 3 m, CFAR threshold):

- [ ] Calibration: start with a still scene. The status shows "calibrating the distance
  detector", then the envelope view appears without an error. Note the time it takes.
- [ ] Accuracy: put a flat reflector (metal plate, or a book in foil) at 0.50 m, 1.00 m and
  2.00 m from the front of the sensor, measured with a tape. The first distance in the
  list is the reflector. Record the reading at each mark; expect a constant offset of a
  few cm at most.
- [ ] Markers: the red marker sits on the envelope peak, and the peak is above the yellow
  threshold. Without the reflector, the list is empty or shows only fixed clutter.
- [ ] Recalibration: select the preset again (GUI box or key `4`). The detector calibrates
  again and the view comes back.

Speed detector (`--preset speed`, 0.3 m to about 1.6 m, up to 3 m/s):

- [ ] Move a hand toward and away from the sensor at about 0.5 m to 1 m. The speed is
  positive away from the sensor and negative toward it (the sign is not checked on
  hardware yet). A still hand reads 0.
- [ ] The per-depth speed is non-zero only near the distance of the hand. "max" holds the
  speed of largest magnitude since the start.

Both modes:

- [ ] The frame rate is near 10 Hz over USB serial, without `frame delayed`.
- [ ] Recording: record 10 s in each mode (`r` key or `--record`), then replay with
  `--replay`. The replay shows the same detector view and does not calibrate again.

### XM125 I²C presence app (#14)

Firmware: stock `i2c_presence_detector.bin` on the XM125, `firmware/mkr-xm125` with
`--features presence` on the MKR (`task flash APP=presence`, then
`task fw:run -- --features presence`).

- [ ] Reset the MKR while the detector runs: `reconfigure()` restarts the module and the log
  continues without a power cycle.
- [ ] The status after `APPLY_CONFIGURATION` has `CONFIG_APPLY_OK` and no error bits. Record
  which other OK bits the real module sets (needs a status log line).

### XM125 I²C breathing app (M5)

Firmware: stock `i2c_ref_app_breathing.bin` on the XM125, `firmware/mkr-xm125` with
`--features breathing` on the MKR. Needs the user at the bench: `task flash APP=breathing`,
then `task fw:run -- --features breathing`.

- [ ] The driver wakes the module, checks app ID 3, configures 300..1500 mm and starts
  without `configuration failed` or `start failed`. The status after
  `APPLY_CONFIGURATION` has all eight OK bits (0 to 7) and no error bits; the driver
  rejects the configuration otherwise.
- [ ] The first reads show state `Init`; with nobody in range the state becomes
  `NoPresence`.
- [ ] A person sits still at about 0.8 m: the state goes to `DetermineDistance` for about
  5 s, then to `EstimateBreathingRate`. After about 20 s (the time series length) a rate
  appears with `ready` set. Count breaths for one minute and compare; record both values.
- [ ] The person moves an arm: the state becomes `IntraPresence` and no new rate comes.
- [ ] Sticky flag: one read shows `sticky true` after a new rate, the next read `false`.
- [ ] Reset the MKR while the app runs: `reconfigure()` restarts the module and the log
  continues without a power cycle.

### XM125 I²C cargo app (M5)

Firmware: stock `i2c_example_cargo.bin` on the XM125, `firmware/mkr-xm125` with
`--features cargo` on the MKR. Needs the user at the bench: `task flash APP=cargo`, then
`task fw:run -- --features cargo`.

- [ ] The driver wakes the module, checks app ID 4 and configures a 10 ft container with
  presence enabled, without `configuration failed`. This also checks the status register at
  `0x0004` and the command register at `0x0030` on real hardware.
- [ ] Record the status after `APPLY_CONFIGURATION`. The user guide's example expects all
  eight OK bits (0 to 7) and nothing else, and the driver rejects the configuration without
  all eight.
- [ ] Fill level: put a flat reflector at 1.00 m and 2.00 m. `cargo at` reads the distance;
  `fill level` is the container length (about 3 m for 10 ft) minus it. Record the length
  that the app uses (level + distance).
- [ ] Presence burst: each burst takes about 5 s and ends without `Timeout`. A person who
  moves in front of the sensor gives `presence true`; an empty scene gives `false`. Record
  the actual presence update rate and the max scores.
- [ ] Read back the tuning registers (`0x0012`, `0x0013`, `0x0015` to `0x0019`) before
  the first configuration and record them: the user guide gives no power-up values.
- [ ] Reset the MKR during a presence burst: `reconfigure()` waits for the burst to end,
  restarts the module and the log continues without a power cycle.

### Exploration Server client gaps (M4)

Firmware: stock Exploration Server. Run the automated part with
`A121_PORT=/dev/ttyUSB0 cargo test -p a121 --features exploration --test hardware -- --ignored --test-threads=1`.

- [ ] Sensor check: connect to a server whose sensor is not detected (needs a board without a
  working sensor). Expect `Error::NoSensor`, not a hang or a setup error.
- [ ] Server error context: set up a config that passes local validation but that the server
  rejects. The `Error::Server` text carries the RSS error log in parentheses, and
  `take_logs()` returns the log lines. No such config found yet; local validation catches
  the obvious ones.
- [ ] Not practical here: a run past the u32 tick wrap. At 1000 ticks per second the wrap
  comes after about 49.7 days. Coverage relies on the unit tests of `a121::TickUnwrapper`
  and the scripted-server test in `crates/a121/tests/session.rs`.
- [ ] Not testable here: the older-server fallbacks. They need a server with RSS before
  1.9.1; coverage relies on the version-gate tests.

### Two sensors and bilateration (M7)

Hardware: a second XE125. Both boards run the stock Exploration Server (one sensor each),
on two USB ports, for example `/dev/ttyUSB0` and `/dev/ttyUSB2` (each XE125 shows two
ports; use the one that `task run:dump` answers on). Mount the boards side by side,
antennas forward, with a measured spacing (for example 0.10 m between the sensor centers).

- [ ] Each board alone: `task run:tui PORT=/dev/ttyUSB0`, then `PORT=/dev/ttyUSB2`. Both
  stream without errors.
- [ ] Dual source: `cargo run --release -p radar --bin radar-tui -- --port /dev/ttyUSB0
  --port /dev/ttyUSB2`. The status shows `dual live /dev/ttyUSB0 + live /dev/ttyUSB2`.
  The range-Doppler view shows sensor 1 (the first port). The frame rate is near the
  preset rate, not half of it (no lost pairs). The waterfall panel is replaced by the
  bilateration plane (see below).
- [ ] Pairing: unplug the second board while streaming. The session ends with an error
  and does not hang. Note: the two sensors are not hardware-synchronized; the frames of a
  pair are up to 0.4 frame periods apart in host time.
- [ ] Recording: record 10 s with `--record two.a121rec`. The header says `"version":4`
  and has one group with sensors 1 and 2. The file size is about twice a single-sensor
  recording of the same length. Replay it with `--replay two.a121rec`.
- [ ] Old recordings: replay a v3 `.a121rec` made before this change. It plays as before.
- [ ] Bilateration in the apps: measure the spacing of the sensor centers and pass it:
  `cargo run --release -p radar --bin radar-tui -- --port /dev/ttyUSB0 --port
  /dev/ttyUSB2 --sensor-spacing 0.10` (and the same with `--bin radar-gui`). The first
  port is sensor 1, on the left seen from behind the boards (facing the same way as the
  antennas); the second port is sensor 2, on the right. The bilateration panel shows the
  two sensors at `y` = 0, filled dots for objects that both sensors see, and arcs for
  objects that one sensor sees (blue: sensor 1, magenta: sensor 2). Keep the default
  `range-Doppler` preset (10 Hz, 0.15 m to 1.35 m). The apps feed the processor from the
  clustered CFAR targets of each sensor, not from the distance detector (see
  `apps/radar/src/pipeline/dual.rs`), so only moving objects count: wave a hand, or
  press `s` (TUI) or set `min. speed` to 0 (GUI) to include static reflectors.
  - [ ] Move a waving hand (or a metal plate on a stick, moved back and forth) at about
    0.5 m from the left board to the right board. `x` goes from negative to positive, `y`
    stays near 0.5 m. A dot appears after about 1.2 s (12 frames of Kalman start-up).
  - [ ] Cover one board with a hand at 0.3 m: the object shows as an arc of that sensor.
  - [ ] Swap the ports: `x` changes sign.
  - [ ] Replay `two.a121rec` (from the recording check) with `--replay two.a121rec
    --sensor-spacing 0.10`: the same bilateration panel, without boards. The recording
    does not store the spacing; pass the same value.
  - Record the spacing, the setup and a screenshot.
- [ ] Bilateration with the distance detector (exptool's input): not in the apps. The
  dual source refuses `--preset distance-detector`, as its calibration belongs to one
  board. Run the detector on each board in its own session and feed both results to
  `a121_dsp::bilateration::Processor` through `TimeMatcher` (a small test harness).
- [ ] I²C variant: put a second XM125 with the I²C distance app on the MKR bus. Tie its
  `I2C_ADDR` pin so that it answers at 0x51 or 0x53 (the first module stays at 0x52), and
  drive it with `xm125::Xm125::with_address`. Both modules give distances. Pair the
  results by host time with `TimeMatcher` and run bilateration as above. The MKR
  firmware drives one module today; the second module needs a firmware change.

### Multi-sensor sessions (#7)

Firmware: stock Exploration Server.

- [ ] Not testable here: a real multi-sensor server (needs a board with several A121s, such as an XE121).
  Coverage relies on the scripted-server test in `crates/a121/tests/session.rs`.

### `a121-rss` (#8)

Needs the M3 firmware (`firmware/xm125-fw`) on the XM125's STM32L431. This replaces the
stock firmware, so schedule it for when someone is at the bench.

- [x] The firmware links against `libacconeer_a121.a` (first time the bindings are linked).
  The `xm125-fw` release build links without changes to `a121-rss` (no hardware needed).
- [ ] The RSS log callback prints sensible messages. The crate types the variadic C log function
  as a 3-argument function, which is sound on ARM AAPCS but not yet run. Check it in the
  UART log of `xm125-fw`: the `dump` example prints lines of module `rss` (format strings
  without their arguments).
- [ ] RSS frees memory through `mem_free` with the pointers `mem_alloc` handed out (allocator header).
- [x] Calibration, prepare, measure and read give frames at the level of the Exploration
  Server (see the #11 run under Done).
- [ ] Assembly test passes all six tests on a healthy module.
- [ ] Hibernate and wake keep producing valid frames.

### `a121-rss` detector wrappers (M2 follow-up)

Needs the user at the bench and a firmware swap: build `firmware/xm125-fw` with
`--features rss-distance`, which replaces the Exploration Server with a loop that runs the
distance detector and logs each result. SWD is not needed: the demo writes its log as JSON
lines to the host UART (`picocom -b 115200 /dev/ttyUSB0`, see "Logs without SWD" in the
firmware README). Distances show in millimeters, strengths in whole dB.
Restore the stock firmware afterwards (`task flash APP=exploration-server`).

Distance detector (`a121_rss::distance`, range 0.25 m to 3 m, library defaults otherwise):

- [ ] The startup log shows the buffer size, the static calibration size and the frames per
  result. The buffer size is at most the 20 KiB radar buffer, and the 12 KiB heap is
  enough (no `DistanceCreate` or allocation failure).
- [ ] Sensor and detector calibration complete with a free scene in front of the sensor.
- [ ] A flat reflector at 0.5 m, 1.0 m and 2.0 m (tape-measured) is the first reflector in
  the log, with a constant offset of a few cm at most.
- [ ] `cabsf` and `cexpf` (own `libm` versions in `ffi/complex.rs`) give sensible results:
  the distances and strengths are finite and stable.
- [ ] Warming the module sets `calibration_needed`; the sensor calibration and
  `update_calibration` run, and the distances stay the same.
- [ ] Store the `DetectorCalibration` bytes and the sensor `Calibration`, restore them
  after a reset, and skip the calibrations: the results match (needs a small firmware
  change).

Presence detector (`a121_rss::presence`): no firmware uses it yet. Add a feature like
`rss-distance` first; it must also fit into the 128 KiB flash.

- [ ] The detector links (the presence library may need other C functions).
- [ ] A person who walks into the range sets `detected`; the inter score rises for slow
  motion, the intra score for fast motion. The distance follows the person.
- [ ] The depthwise scores have `num_points` values from the metadata.
- [ ] `calibration_needed`: calibrate the sensor and prepare again; results continue.

### Characterization (M9)

Firmware: stock Exploration Server (`task flash APP=exploration-server`), or
`firmware/xm125-fw`. Always pass `--firmware exploration-server` or `--firmware xm125-fw`:
both servers send the same system info, so the tool cannot tell them apart and writes
`null` without the flag. Each run writes a dated JSON report to
`docs/characterization/` (see its README). The reports are references for our own
implementation, not benchmarks (see the note at the top). Use a flat reflector (metal
plate, or a book in foil) on a fixed mount, measure its distance from the sensor front
with a tape, and keep people out of the beam. Add a `--note` with the reflector, mount and
room. The default preset is `distance` (0.2 m to 3.2 m, 20 Hz); add
`--preset distance-detector` to `distance-bias` to also run the native distance detector.

- [ ] HIL tests first (reflector at 1 m, or set `A121_REFLECTOR_M`):
  `A121_PORT=/dev/ttyUSB0 cargo test -p radar --test characterize_hardware -- --ignored --test-threads=1`.
- [ ] Distance bias at 0.50 m, 1.00 m and 2.00 m, with the profile peak and the detector:
  `task characterize -- distance-bias --reference-m 1.00 --frames 200` and
  `task characterize -- --preset distance-detector distance-bias --reference-m 1.00`.
- [ ] Phase noise at 1 m, short and long: `task characterize -- phase-noise --distance-m 1.0 --frames 200`,
  then `--frames 2000` (the long run includes drift).
- [ ] SNR at 0.5 m, 1 m and 2 m: `task characterize -- snr --distance-m 1.0`.
- [ ] Calibration repeatability, cold start and warm: `task characterize -- calibration-repeatability --runs 10 --distance-m 1.0 --frames 20`.
- [ ] Frame timing: `task characterize -- timing --frames 1000`. Repeat with
  `--preset range-doppler` and over TCP (`--tcp <address>` with `cargo run`, see below).
- [ ] Temperature drift: repeat `distance-bias` and `phase-noise` from a cold start and
  after 30 min of streaming; the reports hold the temperature of each run.

Over TCP or on a recording, call the binary directly:
`cargo run --release -p radar --bin radar-characterize -- --tcp 192.168.1.10:6110 timing`,
or `-- --replay file.a121rec snr --distance-m 1.0` (a replay plays once and cannot
calibrate again).

### Compensation techniques (M10)

Firmware: stock Exploration Server on the XE125 (`task flash APP=exploration-server`), or
`firmware/xm125-fw`; pass the one in use with `--firmware`. The `loopback` preset is the
close range group of the distance detector with leakage cancellation (exptool layout):
subsweep 0 is a one-point loopback (profile 4), subsweep 1 measures with profile 1 from
about -4 cm to 23 cm, and subsweep 2 repeats subsweep 1 with the transmitter off as the
noise level; 10 sweeps per frame at 5 Hz. The checks run in `radar-characterize` on such
frames, live or from a recording; record with `--record` in `radar-characterize`,
`radar-tui` or `radar-gui` (`--preset loopback`). The reports stay local, like all
characterization reports, and the file records only whether a check passes.

Still scene: nothing within about 1 m in front of the sensor, no people moving nearby.

- [ ] Recording tests: record a still scene once, then run the ignored tests on it:
  `task characterize -- --preset loopback --firmware exploration-server --frames 300 --record still.a121rec leakage-residual`,
  then
  `A121_LOOPBACK_RECORDING=still.a121rec cargo test -p radar --test compensation_recording -- --ignored --test-threads=1`
  (add `A121_TEMPERATURE_RECORDING=warmup.a121rec A121_REFLECTOR_M=0.10` once the
  temperature recording below exists).
- [ ] Loopback phase reference, still scene:
  `task characterize -- --preset loopback --firmware exploration-server --frames 300 leakage-residual`.
  `loopback_phase_std_rad` shows that the loopback phase changes between frames;
  `residual_rms` (first frame subtracted, rotated by the loopback phases) is near
  `tx_off_rms` and below `residual_without_phases_rms` and `raw_rms`.
- [ ] `CoherentBackground` over 1, 10 and 50 still frames:
  `task characterize -- --preset loopback --firmware exploration-server --frames 200 coherent-background --background-frames 1,10,50`.
  `residual_rms` falls from 1 to 50 frames. Then after a sensor restart (new setup and
  calibration, new phase jitter):
  `task characterize -- --preset loopback --firmware exploration-server --frames 100 coherent-background --background-frames 1,10,50 --restart`;
  `residual_rms` stays low. `--restart` runs live only and does not record.
- [ ] Close range: the native distance detector with `close_range_leakage_cancellation`
  finds a reflector at 5 cm, 8 cm and 10 cm (tape). No preset sets the flag yet.
- [ ] Temperature factors: a fixed reflector (metal plate) at about 10 cm on a fixed
  mount, module cold (unplugged for 30 min), then 30 min of streaming:
  `task characterize -- --preset loopback --firmware exploration-server --frames 9000 --record warmup.a121rec --note "plate at 10 cm, cold start" temperature-amplitude --distance-m 0.10`.
  Each bin holds the mean amplitude at one sensor temperature: `measured_ratio` against
  the first frame (or `--reference-c`) next to `model_ratio`, the signal factor of
  `temperature_adjustment_factors` for profile 1. Feeds the M9 tables. Replays of the
  recording need no sensor:
  `cargo run --release -p radar --bin radar-characterize -- --replay warmup.a121rec --frames 9000 temperature-amplitude --distance-m 0.10`.

### `xm125-fw` (#11)

Firmware: `firmware/xm125-fw` (replaces the stock firmware). Flashed over the UART ROM
bootloader (DFU), because SWD did not attach (see below); there is no defmt log without SWD.
The firmware also logs over the host UART as Exploration protocol log messages; the `dump`
example prints them as `log` lines.

- [ ] A setup with 4 subsweeps and a large frame (near 4095 points) prepares; a too large one
  gives a `buffer too small` error message (and an `ERROR` log line of module
  `exploration_server`), and the next setup works.
- [ ] Warming the module (or a long run) sets `calibration_needed`; the firmware recalibrates
  and keeps streaming. The UART log shows `calibration needed: recalibrate`, then
  `calibrated at ... degC`.
- [ ] UART log: after the connect, `dump` prints the startup lines (firmware and RSS
  version; heap, radar buffer and log buffer sizes), then `set up: ... points per frame`
  and `calibrated at ... degC`. All frames still decode (no log line inside a payload),
  also at 2 Mbaud.
- [ ] The RSS log lines (module `rss`) are readable; see the `a121-rss` entry above. With
  SWD, the same lines show in defmt.

## Done

- 2026-12-02, presence app detection on GPIO: `MISC_GPIO0` wired to MKR D4 (PB10, input with
  pull-down), MKR `--features presence` logs its level with each result. It followed the
  presence flag in every read: `false` with nobody in the beam, `true` for the whole time a
  person moved in front, `false` again after they left. The
  scores and distance registers read 0 before the first detection and keep their last values
  while nobody is detected (documented on `PresenceResult`).
- 2026-12-02, I²C cargo app (`i2c_example_cargo.bin`, MKR `--features cargo`, 10 ft container,
  presence on), flat target at about 88 cm: the driver configures and alternates utilization
  and presence measurements. Every utilization result reports the target at its
  tape-measured distance, and fill level plus distance always adds up to the same length:
  the module uses about 3.0 m per 10 ft, not 3048 mm (the simulator now uses 3000 mm).
  Presence occasionally reported `true` with nobody moving in front, from the person at the
  bench. Follow-up run: with nobody in the beam every burst was `false`; with a person
  moving at about 1 m most bursts were `true`. The driver reads and decodes both kinds of
  results correctly.
- 2026-12-02, I²C breathing app (`task flash APP=breathing` equivalent, MKR `--features breathing`):
  the driver configures 300..1500 mm and starts the app; the state machine runs through `Init`,
  `DetermineDistance` and `EstimateBreathingRate`. With nobody or two people in front it stays
  in or returns to `DetermineDistance`. One person standing still for about 3 minutes, who
  counted about 31 breaths (about 10 per minute): the raw register values were single-digit
  numbers in the range of the counted rate, with the sticky flag every few seconds. That
  shows the register holds whole breaths per minute, not milli-bpm as the guide says; the
  driver was fixed accordingly (`xm125` 0.4.0).
- 2026-12-02, SWD over the ribbon alone: with `xm125-fw` running, the STM32 still answers after
  removing the SWDIO and then the SWCLK jumpers. The STDC14-to-MIPI10 ribbon on the ST-LINK
  module's socket carries SWD, and after removing the GND and NRST jumpers too, SWD and
  `--connect-under-reset` still work, so it carries NRST as well. The earlier failures came
  from the adapter-board socket, the plug orientation and the stock firmware, which does not
  answer on SWD. This resolves the former pending SWD item.
- 2026-12-02, PR #29 firmware (UART log, reset-catch fix) flashed over SWD: two `dump` runs in
  a row (two UART-break resets) both connected without clearing DEMCR by hand, and the log
  arrived over the UART between the frames (`xm125-fw` startup and sizes, then
  `exploration_server` calibration and setup).
- 2026-12-02, `xm125-fw --features rss-distance` from main, flashed over SWD (DFU mode), defmt
  over the STLINK-V3SET, flat target tape-measured at 84.5–85 cm:
  - Acconeer's distance detector runs through the `a121-rss` wrapper: calibration, prepare,
    measure and process work; the target is reported at its tape-measured distance in almost
    every result, together with other room reflectors. A person moving in from the range
    start was followed, with the near-edge flag set at the start. The results match those of
    the stock firmware on the same setup.
  - The RSS log callback works on hardware (RSS `config:` lines arrive; format strings only,
    as documented), so the three-argument callback type is fine on this target.
  - `cabsf`/`cexpf` ran for minutes without a fault; no `BufferTooSmall`, so the 20 KiB radar
    buffer and the 12 KiB heap suffice for this configuration.
  - On the same setup, exptool's detector (open source) gave 0.855–0.870 m and our native
    port 0.857 m.
- 2026-12-02, SWD works: STLINK-V3SET jumpered to the XE125 20-pin header (SWD-IO, SWD-CLK,
  GND, RESET), VTref from pin 1 of the 10-pin header, module in DFU mode. `probe-rs` sees a
  Cortex-M4 with an ST ROM table. `xm125-fw` from main flashed over SWD and logged
  `xm125-fw, RSS a121-v1.14.0` over defmt (first `a121-rss` run with a debug log); `dump` then
  streamed frames. Pitfalls (vector catch left in DEMCR after a debug session, defmt blocking
  after detach) are in the firmware README.
- 2026-12-02, SWD on the XE125 (STLINK-V3SET, STDC14 to MIPI10 cable on the ST-LINK module):
  pin 1 of the XE125 10-pin header carries 3.3 V. In one plug orientation the probe reads the
  target voltage correctly but gets no SWD answer (`JtagNoDeviceConnected`), also under reset
  and in DFU mode; in the other it reads 0.66 V. So the SWD lines do not reach the STM32
  through this header and cable; the XE125 header pinout needs its schematic. Earlier
  attempts had the cable on the MB1440 adapter board. Fallback: RSS log over the UART.
- 2026-12-02, speed preset (#18): moving a hand toward the sensor and away gives the expected
  speed signs.
- 2026-12-02, distance detector and characterization, stock Exploration Server (RSS a121-v1.14.0),
  flat target tape-measured at 84.5–85 cm, the close object removed:
  - exptool's distance detector: 0.855–0.870 m in every frame, about −11 dB.
  - Our native detector (`radar-characterize distance-bias --preset distance-detector`): mean
    0.857 m, std 5.8 mm, 100 of 100 frames. The earlier "nothing beyond 40 cm" came from the
    strong object close to the sensor, not from the port.
  - `radar-characterize` ran all its modes (distance bias, SNR, phase noise, timing) end to
    end. The results were measured through Acconeer's firmware, so they are kept locally and
    not in the repository (see `docs/characterization/README.md`).
- 2026-12-01, #11, restore of the stock firmware: DFU, `task flash APP=exploration-server`,
  RESET. The stock server answers again (`dump` streams; its own log lines from module
  `exploration_server_base` show it is Acconeer's firmware, not ours).
- 2026-12-01, #14, stock I²C presence app, MKR with `--features presence`:
  - The driver wakes the module, checks app ID 2, reads RSS 1.14.0, configures
    300..2500 mm and starts without `configuration failed` or `start failed`.
  - The first three results are all zero (no frame yet, temperature 0 °C).
  - Static object only, about 15 cm in front of the sensor (outside the 300..2500 mm range):
    PRESENT near the range start for several seconds after start, then `presence false`.
    Likely the strong close reflector leaking into the start of the range while the detector
    filters settle.
  - Sticky flag: one read shows `presence false (sticky true)`, the next `sticky false`.
  - Person moving at 0.6–1.0 m: PRESENT throughout, with distances in the person's range.
    Some reads report the range start, probably the near-range leakage of the close object.
    Distances come in coarse steps, which follow from the profile and step length the app
    picks for the range.
  - Open: whether a strong reflector just before the range start causes PRESENT in steady
    state, or only while the filters settle. Retest with the object removed, then at 15 cm.
- 2026-12-01, #11, `xm125-fw` flashed over the UART bootloader:
  `python3 -m acconeer.exptool.flash flash XE125 --image xm125-fw.bin --port /dev/ttyUSB0`
  (the `.bin` from `llvm-objcopy -O binary`).
  - The `dump` example connects through the #10 checks (RSS a121-v1.14.0, sensor 1) and streams.
  - Our firmware answers: its own error texts come back for unknown commands and bad setups.
  - Reconnects with a UART break work repeatedly without a power cycle.
  - The range-Doppler preset first streamed at 113 ms per frame instead of 100 ms. The
    next measurement now starts before the frame goes out over the UART; after that,
    frames come every 99–100 ms, as on the stock firmware, and ticks advance at 1000/s.
  - With a close object: peak 1964 at 0.15 m, noise floor 22 (our firmware). The levels
    match the stock firmware on a similar scene.
- 2026-12-01, M4, stock Exploration Server (RSS a121-v1.14.0), `tests/hardware.rs`:
  - Connect with the strict checks (`sensor` is `a121`, RSS version parses, sensor 1 connected).
  - Baud rates 9600 and max + 1 are rejected with `Error::BaudRate`; streaming works after.
  - Calibration reuse: one stored calibration for sensor 1; a second setup with it streams
    without `calibration_needed`.
  - Streaming at a 0.2 Hz update rate does not time out.
  - The `dump` example still streams.
- 2026-12-01, #7, stock Exploration Server (RSS a121-v1.14.0):
  - The `dump` example streams single-sensor frames (16 sweeps × 120 points, 26 °C).
  - `radar-tui` ran live with `--record`.
  - A version 2 recording replays.
  - A version 1 recording made with the pre-#7 binary replays.
  - `radar-gui` live, range-Doppler preset (profile 2, 0.15–1.34 m, 32 sweeps at 1 kHz, 10 Hz):
    one person standing (peak and presence at 0.66 m), one person moving (Doppler up to
    about +0.8 m/s), and two people standing (peaks near 0.3 m and 0.9 m). Presence followed
    the person in all three.
    - **Finding:** CFAR reported 0 targets and 0 tracks in all three, including the moving
      person, although the range-Doppler map showed clear moving energy. Standing people at
      0 m/s are expected to be dropped (min. speed 0.05 m/s), but the moving person is not.
      To investigate: the CFAR threshold of 12 dB with 2/6 training cells over a blob smeared
      by 3-frame integration, and the min-speed mask.
    - **Outcome (fix/presence-cfar):** replayed two recordings of this preset: a static
      scene (object close to the sensor, nobody present, 180 frames) and one person moving
      toward and away from the sensor (245 frames).
      - CFAR root cause: self-masking. The person fills 10 to 20 distance points and 10 or
        more velocity bins at 15 to 25 dB above the noise floor. The cell-averaging window
        (±3 rows, ±8 columns) lay inside the person, so the noise estimate rose by 6 to
        10 dB. The strongest moving cell was a median of 8 dB above the local estimate, but
        14 dB above the median power of the map. The min-speed mask and the peak test were
        not the cause. Fix: the noise estimate is now the median power of the whole map
        (order-statistic CFAR). Before: targets in 35 of 245 frames. After: targets in 139
        of 245 frames, which are all frames with motion in range, and in none of the 76
        frames (60 to 135) where the person was out of range. Static scene: 0 targets
        before and after.
      - Follow-up: one person gives up to 14 local peaks per frame (body parts at different
        speeds), so the tracker opens several tracks per person.
      - **Outcome (feature/detection-clustering):** the pipeline now groups the targets of
        one frame before the tracker (`radar::cluster`). Two targets are linked if they are
        at most 0.3 m apart in distance and 0.5 m/s in velocity. Each connected group
        becomes one target at its power-weighted centroid. Replay of the person recording
        (245 frames, 139 with targets, 4.09 targets per such frame, up to 14):
        - Clusters per frame with targets: before 4.09 (max 14), after 1.11 (max 3). The
          person gives more than one cluster in 14 frames, before in 114.
        - Live tracks per frame, over all 245 frames: before 3.80 on average, max 16 (the track limit, in 2
          frames). After 0.82, max 3.
        - Confirmed tracks: before 5.48 per frame with a confirmed track and 43 track IDs;
          after 1.25 and 7 track IDs. A second confirmed track remains in 30 frames. These
          come from fast velocity reversals, which leave the tracker gate; the old track
          then coasts for 5 frames. Tracker tuning, not clustering.
        - Static scene: 0 targets, 0 clusters and 0 tracks, as before.
      - Presence: the Rust port matches exptool's presence processor on both recordings
        (scores within 5e-5, the same decision in every frame). The static scene never
        reports presence (intra at most 1.18 of 1.3, inter at most 0.91 of 1.0). The false
        PRESENT at about 0.9 m came after the person left the range: with no inter-frame
        timeout, the inter score decays with a 5 s time constant and stays above 1.0 for
        about 8 s (76 of 76 empty frames reported presence). The app now uses the 3 s
        timeout of exptool's presence detector: 17 of 76 empty frames, all in the first
        1.7 s. The port also scaled the score of the previous frame instead of the new
        one (up to 0.31 off from exptool with a timeout). That is fixed, and a golden test
        with a timeout covers it.
