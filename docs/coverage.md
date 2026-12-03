# A121 coverage matrix

This matrix tracks how much of the Acconeer A121 ecosystem the workspace covers. It is the
backlog for the roadmap: every row names a capability, the layers that should provide it and
how far each layer is.

Baseline: Acconeer A121 SDK **1.14.0** (XM125 package) and acconeer-exptool (the Python
Exploration Tool) **7.18.2**.
Capabilities are described in our own words. The SDK headers are licensed and are not
reproduced here; SDK symbols are only named so a row can be traced back.

## Legend

| Mark | Meaning |
|---|---|
| ✅ | done |
| 🟡 | partial (see notes) |
| ❌ | missing |
| — | does not apply to this layer |
| ⛔ | excluded on purpose (reason in notes) |

Layers (columns):

- **model**: types and validation in `a121` (no_std).
- **expl**: Exploration Server client (`a121`, feature `exploration`).
- **rss**: direct sensor access through Acconeer's RSS library (`a121-rss`).
- **i2c**: XM125 I²C applications (`xm125-registers`, `xm125`, `xm125-sim`).
- **native**: own Rust implementation (`a121-dsp`, no_std + `alloc`). No module needs
  the `std` feature; it only selects `std` float math and `rustfft`.
- **fw**: own XM125 firmware (`firmware/xm125-fw`), section 9 only.

Milestones (M0–M8) refer to the roadmap.

## 1. Sensor and subsweep configuration

All parameters exist per subsweep (up to 4). The sensor-level setters in the SDK act on
subsweep 0; in `a121` every parameter lives on `SubsweepConfig` inside
`SensorConfig::subsweeps`.

| Capability | SDK | model | expl | rss | Notes |
|---|---|---|---|---|---|
| Number of subsweeps (1–4) | `acc_config_num_subsweeps_*` | ✅ | ✅ | ✅ | |
| Sweeps per frame | `acc_config_sweeps_per_frame_*` | ✅ | ✅ | ✅ | |
| Sweep rate | `acc_config_sweep_rate_*` | ✅ | ✅ | ✅ | `Option`, `None` = off |
| Frame rate | `acc_config_frame_rate_*` | ✅ | ✅ | ✅ | `Option`, `None` = off |
| Continuous sweep mode | `acc_config_continuous_sweep_mode_*` | ✅ | ✅ | ✅ | |
| Double buffering | `acc_config_double_buffering_*` | ✅ | ✅ | ✅ | |
| Inter-frame / inter-sweep idle state | `acc_config_inter_*_idle_state_*` | ✅ | ✅ | ✅ | ordering validated |
| Start point, number of points, step length | `acc_config*_start_point_*` etc. | ✅ | ✅ | ✅ | step-length rule validated |
| Profile 1–5 | `acc_config*_profile_*` | ✅ | ✅ | ✅ | |
| HWAAS (1–511) | `acc_config*_hwaas_*` | ✅ | ✅ | ✅ | |
| Receiver gain (0–23) | `acc_config*_receiver_gain_*` | ✅ | ✅ | ✅ | |
| Enable TX, loopback | `acc_config*_enable_tx_*`, `*_enable_loopback_*` | ✅ | ✅ | ✅ | loopback vs. profile 2 validated |
| Phase enhancement, IQ imbalance compensation | `acc_config*_phase_enhancement_*` etc. | ✅ | ✅ | ✅ | |
| PRF (6 values) | `acc_config*_prf_*` | ✅ | ✅ | ✅ | 19.5 MHz needs profile 1; MMD/MUR helpers |
| Validation | (inside RSS) | ✅ | — | 🟡 | own rules in `config/error.rs`; `a121-rss` runs them before RSS, which checks again on prepare; no cross-check test yet |
| Config logging | `acc_config_log` | ✅ | — | — | `Debug` |

## 2. Sessions: groups and multiple sensors

| Capability | SDK / server | model | expl | rss | Notes |
|---|---|---|---|---|---|
| Several sensors measuring at once | session groups | ✅ | ✅ | ❌ | `SessionConfig`; up to 5 sensors per group (fixed capacity, no `alloc`) |
| Several groups run in sequence | session groups | ✅ | ✅ | ❌ | up to 4 groups |
| Session update rate | server setup | ✅ | ✅ | — | `SessionConfig::update_rate`; excludes a sensor frame rate |
| Two boards as one session | — (host side) | — | 🟡 | — | `radar` `DualSource` (`--port A --port B`): two single-sensor Exploration Servers become sensors 1 and 2 of one group, frames paired by host time; not hardware-synchronized, no distance detector; a panicking board reader ends the session; radar-tui and radar-gui show the bilateration of the two sensors (`--sensor-spacing`); no hardware run yet |
| Pairing of independent sources by time | — (host side) | — | — | — | native: `a121-dsp::bilateration::TimeMatcher`, for two servers or two XM125 I²C apps; not in exptool |

## 3. Sensor lifecycle and RSS core

| Capability | SDK | expl | rss | Notes |
|---|---|---|---|---|
| Create / destroy sensor | `acc_sensor_create`, `_destroy` | 🟡 | ✅ | the server owns the sensor |
| Calibrate | `acc_sensor_calibrate` | 🟡 | ✅ | implicit in server setup |
| Calibration info (temperature) | `acc_sensor_get_cal_info` | ✅ | ✅ | `Metadata::calibration_temperature`, `CalibrationInfo::temperature` |
| Validate calibration | `acc_sensor_validate_calibration` | ❌ | ✅ |  |
| Store / restore calibration result | `acc_cal_result_t` | ✅ | ✅ | expl: `Client::calibrations` / `setup_with_calibrations`; needed for low-power use |
| Prepare | `acc_sensor_prepare` | 🟡 | ✅ | server `setup` |
| Measure, wait for interrupt, read | `acc_sensor_measure`, `_read` | 🟡 | ✅ | server streaming |
| Sensor connected | `acc_sensor_connected` | 🟡 | ✅ | from server sensor info |
| Sensor status dump | `acc_sensor_status` | ❌ | ✅ |  |
| Hibernate on / off | `acc_sensor_hibernate_*` | ❌ | ✅ |  |
| HAL: SPI transfer, max transfer size, memory, log | `acc_hal_a121_t` | — | 🟡 | over embedded-hal 1.0 `SpiDevice`; no 16-bit transfer, fixed max transfer size, log without format arguments, one SPI device for all sensor IDs |
| HAL integration: supply, enable, interrupt, sensor count | `acc_hal_integration_*` | — | 🟡 | `SensorPins`: enable, interrupt (polled or async); no supply control; one sensor |
| Log level | `acc_rss_set_log_level` | ❌ | ✅ |  |
| Buffer size for a config | `acc_rss_get_buffer_size` | — | ✅ | model has a point budget, not bytes |
| Assembly test (6 hardware tests) | `acc_rss_assembly_test_*` | — | ✅ | M2/M3 diagnostics |
| RSS version | `acc_version_get*` | 🟡 | ✅ | string from server, no hex |

## 4. Processing, metadata and results

| Capability | SDK | model | native | Notes |
|---|---|---|---|---|
| Processing create / execute | `acc_processing_*` | 🟡 | — | IQ decoding on the host (`iq.rs`); `a121-rss` runs RSS processing on the target |
| Metadata: frame/sweep length, subsweep offsets/lengths, max sweep rate, high-speed mode | `acc_processing_metadata_t` | ✅ | — | plus base step length, tick period |
| Result: saturated, frame delayed, calibration needed, temperature, frame | `acc_processing_result_t` | ✅ | — | plus tick |
| Complex int16 IQ | `acc_int16_complex_t` | ✅ | — | |
| Points → metres | `acc_processing_points_to_meter` | ✅ | ✅ | |
| Metres → points | `acc_processing_meter_to_points` | ❌ | ❌ | |
| Temperature adjustment factors | `acc_processing_get_temperature_adjustment_factors` | ❌ | ✅ | `algo::temperature_adjustment_factors` |
| Per-point / per-sweep IQ vectors | `acc_get_iq_*_vector` | ✅ | — | `Frame` accessors |
| IQ amplitude, phase, coherent / non-coherent mean | `acc_vector_iq_*` | — | ✅ | `sparse_iq.rs` |
| Time constant → smoothing factor, dynamic factor | `acc_processing_helper_tc_to_sf` etc. | — | 🟡 | private in `presence.rs`; expose when a second user appears |
| Exponential averages (float, IQ) | `acc_vector_*_update_exponential_average` | — | 🟡 | private in `presence.rs` |
| Argmax, with edge skip | `acc_vector_float_argmax*` | — | 🟡 | private in `presence.rs`, no edge skip |
| Peak position interpolation | `acc_processing_helper_interpolate_peak_position` | — | ✅ | `algo::interpolate_peaks`, `algo::find_peaks` |
| Depth filter (FIR along the distance axis) | `acc_vector_float_create_depth_filter_vector` etc. | — | ✅ | `algo::DistanceFilter`: exptool's first-order Butterworth, zero phase (`filtfilt`); obstacle detection uses it |
| IQ vector arithmetic | `acc_vector_iq_*` | — | — | `num-complex` covers it |
| Welch PSD (two-sided, Hann, no overlap), `fftfreq`, `fftshift` | — | — | ✅ | `algo::spectrum::Welch`; shared by the speed detector and surface velocity |

## 5. Distance detector

The rss column is `a121_rss::distance`, a wrapper of Acconeer's distance detector library.
It builds and links, but has not run on hardware yet (see `hardware-validation.md`).

| Capability | SDK | i2c | rss | native | Notes |
|---|---|---|---|---|---|
| Start / end range | `acc_detector_distance_config_start_*`, `_end_*` | ✅ | ✅ | ✅ | `distance::DetectorConfig` → multi-group `SessionConfig` |
| Max step length, max profile | `..._max_step_length_*`, `_max_profile_*` | ✅ | ✅ | ✅ | |
| Close-range leakage cancellation | `..._close_range_leakage_cancellation_*` | ✅ | ✅ | ✅ | loopback phase compensation |
| Signal quality | `..._signal_quality_*` | ✅ | ✅ | ✅ | |
| Threshold: fixed amplitude, fixed strength, recorded, CFAR | `..._threshold_method_*` | ✅ | ✅ | ✅ | |
| Threshold sensitivity, recorded-threshold frames | `..._threshold_sensitivity_*` etc. | ✅ | ✅ | ✅ | |
| Peak sorting, reflector shape | `..._peak_sorting_*`, `_reflector_shape_*` | ✅ | ✅ | ✅ | |
| Calibrate, update calibration | `acc_detector_distance_calibrate`, `_update_calibration` | 🟡 | ✅ | ✅ | I²C has full recalibrate only; native is sans-IO (offset, noise, close range, recorded threshold steps; update = offset) |
| Store / restore detector calibration | `acc_detector_cal_result_*` | ❌ | ✅ | ✅ | `distance::DetectorContext` with feature `serde`; stores derived values, not raw frames; rss: `distance::DetectorCalibration` as static and dynamic byte blobs |
| Sizes, frames per result | `acc_detector_distance_get_*` | — | ✅ | — | rss: `Detector::buffer_size`, `static_calibration_size`, `frames_per_result`; native takes one frame per group and returns one result |
| Result: distances, strengths (≤ 10), near edge, calibration needed, temperature | result struct | ✅ | ✅ | ✅ | native has no limit of 10; rss: `distance::DetectorResult` |
| Result: underlying frame, metadata, config | result struct | ⛔ | ❌ | 🟡 | not exposed over I²C; native returns each processor's envelope, threshold and distances, the caller keeps the frames; `a121-rss` does not expose them |

## 6. Presence detector

The rss column is `a121_rss::presence`, a wrapper of Acconeer's presence detector library.
It builds, but has not run or been linked into a firmware yet (see `hardware-validation.md`).

| Capability | SDK | i2c | rss | native | Notes |
|---|---|---|---|---|---|
| Intra / inter detection and thresholds | `acc_detector_presence_config_*` | ❌ | ✅ | ✅ | |
| Inter-frame timeout, fast/slow cutoff, deviation and output time constants | `acc_detector_presence_config_*` | ❌ | ✅ | ✅ | |
| Intra-frame and output time constants | `acc_detector_presence_config_*` | ❌ | ✅ | ✅ | |
| Frame rate, app-driven frame rate | `..._frame_rate_*` | ❌ | ✅ | 🟡 | app-driven missing; native uses the configured rate, not a measured one; rss has both |
| Range, step length, auto step length, profile, auto profile | `..._start_*` etc. | ❌ | ✅ | ✅ | `presence::DetectorConfig::sensor_config`; golden-tested on presets and a grid of ranges |
| HWAAS, sweeps per frame, signal quality, automatic subsweeps | `acc_detector_presence_config_*` | ❌ | ✅ | ✅ | exptool `_subsweep_utils` split (profiles 1–4, then profile 5 by HWAAS); presets short, medium, long range and low power |
| Reset filters (on prepare, on demand) | `acc_detector_presence_reset_filters` etc. | ❌ | ✅ | ❌ | rss: `reset_filters_on_prepare` and `Detector::reset_filters` |
| Result: detected, intra/inter score, distance, depthwise scores | result struct | ❌ | ✅ | ✅ | |
| Metadata: range in metres, points, profile, config | `acc_detector_presence_metadata_t` | ❌ | 🟡 | ✅ | `presence::DetectorMetadata`; rss: range, step length, points, profile, no sensor config or processing metadata |

## 7. Speed detector

Not part of the C SDK; exptool only (Welch PSD over sweeps per point, speed = f·λ/2, peak above
median × threshold, interpolated).

| Capability | native | Notes |
|---|---|---|
| Welch PSD speed estimate with direction | ✅ | `speed`; Welch on `rustfft` (ruststft lacks per-segment detrend, see commit) |
| Speed detector config → sensor config | ✅ | auto profile, sweep rate, HWAAS |
| Velocity from Doppler FFT + CFAR + tracker | ✅ | different method, in `a121-dsp` and `apps/radar` |

## 8. XM125 I²C applications

| Application | App ID | Register protocol | i2c | Notes |
|---|---|---|---|---|
| Common registers: version, protocol status, measure counter, app ID, reset | all | `acc_reg_protocol` | ✅ | |
| I²C address selection (0x51 / 0x52 / 0x53) | all | — | ✅ | |
| Distance detector: status, result, 10 peaks, 13 config registers | 1 | `distance_reg_protocol` | ✅ | |
| Distance: measure on wake-up | 1 | `distance_reg_protocol` | 🟡 | register only |
| Distance: apply-only / calibrate-only commands | 1 | `distance_reg_protocol` | 🟡 | enum only, no driver method |
| Distance: UART log commands | 1 | `distance_reg_protocol` | 🟡 | enum only |
| Presence detector: status, result (detected, sticky, error, temperature), distance, intra/inter scores, actual frame rate, 23 config registers | 2 | `presence_reg_protocol` | ✅ | `PresenceDetector`; sim model; not yet run on hardware |
| Presence: apply, start, stop, reset commands | 2 | `presence_reg_protocol` | ✅ | |
| Presence: detection on GPIO (`MISC_GPIO0`) | 2 | `presence_reg_protocol` | ✅ | config field; the pin itself is not read by the driver |
| Presence: UART log commands | 2 | `presence_reg_protocol` | 🟡 | enum only |
| Breathing reference app: status, result (ready, sticky, temperature), breathing rate, app state, 13 config registers | 3 | `ref_app_breathing_reg_protocol` | ✅ | `BreathingApp`; sim model; not yet run on hardware |
| Breathing: apply, start, stop, reset commands | 3 | `ref_app_breathing_reg_protocol` | ✅ | |
| Breathing: UART log commands | 3 | `ref_app_breathing_reg_protocol` | 🟡 | enum only |
| Cargo example: status, actual presence rate, result header, fill level (distance, mm, %), presence burst (detected, max scores), 10 config registers | 4 | `example_cargo_reg_protocol` | ✅ | `CargoApp`; sim model; not yet run on hardware. Status at `0x0004`, command at `0x0030` |
| Cargo: apply, measure utilization level, measure presence, reset commands | 4 | `example_cargo_reg_protocol` | ✅ | the presence burst blocks for about 5 s |
| Cargo: power-up values of the tuning registers | 4 | `example_cargo_reg_protocol` | 🟡 | not documented; `CargoConfig` writes tuning only when set |
| Cargo: UART log commands | 4 | `example_cargo_reg_protocol` | 🟡 | enum only |
| Door open detection | 5 | no header in SDK 1.14 | ❌ | blocked on documentation |
| Kani proofs: register decoding, poll bounds of commands and restarts, result decoding | all | — | ✅ | `task kani`; bounded to `max_polls` ≤ 3 where the limits matter, see the roadmap (M12) |

## 9. Exploration Server protocol

Baseline: acconeer-exptool 7.18.2. Column **fw** is the server side in `firmware/xm125-fw`
(M3, built but not yet run on hardware).

| Capability | expl | fw | Notes |
|---|---|---|---|
| Framing: JSON header line, optional binary payload | ✅ | ✅ | adds size limits (header 64 KiB, payload 1 MiB); fw: command lines up to 2 KiB |
| Message parse order | ✅ | — | same order as exptool |
| `get_system_info` | ✅ | ✅ | typed accessors for all keys; connect fails unless `sensor == "a121"` |
| `get_sensor_info` | ✅ | ✅ | called on connect; fails with `Error::NoSensor` if no sensor is connected; fw: sensor 1 only |
| `start_streaming` / `stop_streaming` | ✅ | ✅ | stop drains by message count, not by timeout |
| `set_uart_baudrate` | ✅ | ✅ | setter checks `115200..=max_baudrate`; fw: 9600 to 2000000 |
| `setup`, one group, one sensor | ✅ | ✅ | fw: calibrates on every setup, recalibrates on `calibration_needed` |
| `setup` with several groups and sensors, extended results | ✅ | ⛔ | `Client::setup(&SessionConfig)`; fw: the XM125 has one sensor |
| Send stored calibration in `setup` | ✅ | ❌ | `Client::setup_with_calibrations` |
| Parse calibration info in setup response | ✅ | ❌ | `Client::calibrations`, `CalibrationInfo` (serde) |
| Setup response metadata | ✅ | ✅ | fw: tick period 0, as the stock XM125 server |
| Result info fields | ✅ | ✅ | fw: tick is a millisecond clock since boot |
| Result payload split per group and sensor | ✅ | — | wrong payload size is an error |
| Empty result message | ✅ | — | an error, like exptool: the server streams without a session the client knows; fw never sends it |
| Error message | ✅ | ✅ | last `ERROR` log of a module other than the Exploration Server appended, like exptool |
| Log messages | ✅ | ❌ | last 256 kept, `Client::take_logs`; the protocol has no set-log-level command; fw: RSS log goes to defmt |
| Older-server fallbacks (calibration reuse, 5.2 / 15.6 MHz PRF, IQ imbalance key) | ✅ | 🟡 | gate on the parsed RSS version: rejects what the server cannot do, omits the IQ imbalance key before 1.9.1.dev84; fw accepts a setup without the IQ imbalance key |
| Tick unwrapping (u32 wrap) | ✅ | — | `a121::TickUnwrapper` (no_std); `SensorResult::unwrapped_tick` |
| Time drift monitor | ❌ | — | no warning channel in the crate; callers can compare `unwrapped_tick` / `ticks_per_second` with wall time |
| Link timeout scaled from update rate | ✅ | — | `max(1.5 · period + 1 s, 2 s)` on start; frame duration counts `sweeps_per_frame / sweep_rate` only |
| Session state checks | ✅ | ✅ | fw: start without setup is an error |
| Serial transport (RTS/CTS, break on connect) | ✅ | ✅ | fw: a break resets the MCU |
| TCP transport | ✅ | — | no default port 6110 |
| Direct USB bulk transport (XC120 / XE121) | ❌ | — | no such hardware here; low priority |
| Device auto-detection by VID/PID | ❌ | — |  |
| Mock server (synthetic frames from a config) | ❌ | — | replay of recordings exists |
| Server-side update rate limit | — | ✅ | fw: minimum time between frames |

## 10. Applications

All from exptool `a121/algo`; native ports land in `a121-dsp` (M6/M7). The shared helpers in
`algo/_utils.py` (peak finding and interpolation, temperature compensation, distance filter,
double-buffering frame filter, PRF/profile selection, strength) are a prerequisite for most of
them; `a121-dsp::algo` has all of them.

| Application | Depends on | Needs | native | Notes |
|---|---|---|---|---|
| Sparse IQ processing | — | — | ✅ | single subframe per call |
| Presence processor | — | — | ✅ | all points, no subsweep selection |
| Presence detector (config → sensor config, subsweep split) | presence processor | — | ✅ | `presence::DetectorConfig`; presets, automatic subsweeps, metadata, golden-tested; no frame rate measurement |
| Distance detector | `_utils` | several groups and sensor IDs | ✅ | `distance`; golden-tested end to end; I²C variant in `xm125` |
| Speed detector | — | — | ✅ | `speed`, see section 7 |
| Phase tracking | — | — | ✅ | `phase_tracking`; processor and sensor config, golden-tested |
| Breathing | presence processor | — | ✅ | `breathing`; app config → sensor config, presets, state machine, golden-tested with and without presence distance |
| Vibration | double-buffer filter | continuous sweep mode, 1–2 subsweeps | ✅ | `vibration`; app config → sensor config, presets, both modes, low frequency enhancement, golden-tested |
| Touchless button | `_utils` | 1–2 subsweeps | ✅ | `touchless_button`; presets per range, close/far/both, background reset, golden-tested |
| Tank level | distance detector | several groups | ✅ | `tank_level`; app config → detector config, presets, processor golden-tested; level tracking returns the next detector config (unit-tested), no time history plot |
| Waste level | — | — | ✅ | `waste_level`; preset sensor config, processor golden-tested |
| Smart presence | presence detector | config swap | ✅ | `smart_presence`; presets, zones, wake up swap as a returned mode; golden-tested end to end over 3 swaps |
| Parking | `_utils` | 1–2 subsweeps | ✅ | `parking`; presets, sensor/session config, calibration from tx-off frames (one frame gives both noise levels), car and obstruction processors, golden-tested with calibration |
| Hand motion | presence processor | config swap | ✅ | `hand_motion`; example app and mode handler, swap as a returned mode; golden-tested over two wake ups; no history plot |
| Surface velocity | `_utils` | continuous sweeps | ✅ | `surface_velocity`; app config → sensor config, processor golden-tested in both sweep modes; frames under 32 sweeps skip the double-buffering filter |
| Obstacle detection | touchless button, `_utils` | several sensors, subsweeps | ✅ | `obstacle`; config → sensor and session configs (one group per sensor), offset and threshold calibration from frames, depth filter, range-Doppler peaks, subsweep merge, Kalman tracking, close proximity via `touchless_button`, robot-speed angle; golden-tested with 1 and 2 sensors, 2 subsweeps and close proximity; no tick time, no H5 record |
| Cargo | distance + presence detectors | alternating configs | ✅ | `cargo`; presets, detector configs, swap schedule as a returned mode, distance results from the caller; golden-tested with a fake distance detector |
| Bilateration | distance detector | exactly 2 sensors | ✅ | `bilateration`; peak cleanup, 1-D Kalman per track and sensor, pairing into (x, y) points, objects without counterpart; golden-tested on synthetic distance results; `TimeMatcher` pairs two independent sources by time (not in exptool); the radar apps feed it the clustered CFAR targets of each sensor instead of distance detector results (moving objects only); no hardware run yet |

Rust-only extras not in exptool: non-coherent integration over frames, 2D OS-CFAR on the
range-Doppler map, multi-target Kalman tracker.

## 10a. Compensation techniques (M10)

`a121-dsp::compensation`, from exptool 7.18.2 and Acconeer's public handbook page on
loopback. The sensor-side compensations (phase enhancement, IQ imbalance compensation) are
config flags in section 1.

| Technique | Source | native | Notes |
|---|---|---|---|
| Temperature: amplitude and tx-off noise factors | exptool `get_temperature_adjustment_factors` | ✅ | `compensation::temperature_adjustment_factors` (shared with `algo`); used by distance, parking, obstacle; golden-tested |
| Distance offset from the loopback peak, per temperature band | exptool `calculate_loopback_peak_location`, `get_distance_offset` | ✅ | `compensation::{offset_sensor_config, loopback_peak_location_m, distance_offset_m}`; golden-tested |
| Loopback phase reference per sweep | exptool distance close range, vibration low frequency enhancement; handbook "Loopback" | ✅ | `compensation::loopback_phases`, `align_to_loopback`; vibration uses it |
| Phase-jitter compensation of the direct leakage | exptool `distance._processors._apply_phase_jitter_compensation`; handbook "Loopback" | ✅ | `compensation::subtract_leakage`; the distance processor uses it; golden-tested |
| Coherent background estimate and subtraction | exptool distance leakage calibration (one frame) | ✅ | `compensation::CoherentBackground`: mean of several frames, each rotated to the first frame's loopback phases (the averaging is ours); one frame equals exptool, golden-tested |
| IQ imbalance correction | handbook "Loopback" describes it in words only | ❌ | not documented publicly (no model, no coefficients), not implemented; the sensor software does it when `iq_imbalance_compensation` is set |
| Phase enhancement | handbook "Loopback" describes it in words only | ❌ | not documented publicly, not implemented; the sensor software does it when `phase_enhancement` is set |
| Temperature tables from own measurements | M9 reports | ❌ | waits for the M9 bench runs |

## 11. Recording

| Capability | radar | Notes |
|---|---|---|
| Own `.a121rec` format (JSON header + binary frames) | ✅ | |
| Per-frame result info and IQ | ✅ | tick stored raw (u32); unwrap on read with `a121::TickUnwrapper` |
| Session config with groups and sensor IDs | ✅ | format v4: header stores the session, one record per sensor of each group; v1–v3 still load (v2/v3 hold the first sensor of each group, and the reader keeps only that sensor in the session) |
| Server / client info, UUID, timestamp in header | ❌ | the `.h5` reader uses `ticks_per_second` of the server info; the rest is not read |
| Several sessions per file | ❌ | the `.h5` reader plays session 0 only |
| Stored calibrations | ❌ | not read from `.h5` either |
| Algorithm config and context | ❌ | `.h5` `algo` group not read: an exptool recording replays through the range-Doppler pipeline |
| Read exptool `.h5` recordings | 🟡 | M8, feature `h5` (`hdf5-metno`, bundled static libhdf5): session config, metadata, result info and frames of all groups and sensors; ticks stored modulo 2^32 |
| Write exptool `.h5` recordings | ❌ | M8, only if needed |
| Replay regression suite with golden outputs | ✅ | M12: synthetic format v4 recordings in `apps/radar/tests/replay/`, `task replay`, `task replay:bless` |
