# Characterization data (M9)

Dated measurements of the A121 on our bench, written by `radar-characterize`
(`task characterize`, see [`../hardware-validation.md`](../hardware-validation.md) for how
to run each mode).

> **Kept out of the repository.** The values are measured through Acconeer's firmware (the
> stock Exploration Server) or through RSS in our own `xm125-fw`. Acconeer's license forbids
> disclosing performance benchmark results of its software, so the reports stay on the bench
> machine (`*.json` here is ignored by git). They are used locally to check and tune our own
> implementation, for example the M10 compensation work. Every report repeats this in its
> `notice` field.

## Files

One JSON file per run, named `<UTC date>T<hhmmss>Z-<mode>.json`, for example
`2026-12-02T101112Z-distance-bias.json`. A second run of the same mode in the same second
gets a suffix (`-2`, `-3`, …); the tool never overwrites a report, also not with `--out`.
Do not commit the reports; describe in a commit only what a change was checked against.

Each file has these top-level keys:

| Key | Content |
|---|---|
| `format`, `version` | `"a121-characterization"`, `1` |
| `notice` | The rule: local use only, not a benchmark, not published or committed |
| `created_utc` | Time of the run, `YYYY-MM-DDThh:mm:ssZ` |
| `tool` | `name`, crate `version`, `commit` (`git describe --always --dirty`, `null` outside a checkout) |
| `setup` | `source` (port, address or recording), `firmware` (`exploration-server` or `xm125-fw`, declared with `--firmware`, `null` if not declared: both servers send the same system info, so the tool cannot detect it), `rss_version` (from the server system info, `null` for a replay), `preset` (`null` for a replay), `detector`, `session` (sensor config), `metadata` (with `calibration_temperature` and `base_step_length_m`), `ticks_per_second`, `note` (from `--note`) |
| `measurement` | The values; `mode` selects the shape, see below |

A summary is `{count, mean, std, min, max}`, with the sample standard deviation. A
summary is `null` if there was no value. Temperatures are sensor readings in °C (relative
accuracy only) and are in every measurement. Distances are in m from the sensor front.

| `mode` | Values |
|---|---|
| `distance-bias` | `reference_m` (tape), `window_m`, `temperature_c`, `profile_peak_m` (interpolated peak of the coherent range profile per frame), `profile_bias_m` (mean minus reference), `detector_m` / `detector_bias_m` / `detector_misses` (native distance detector, only with `--preset distance-detector`) |
| `phase-noise` | `distance_m`, `point_m` (tracked point), `temperature_c`, `amplitude`, `phase_std_rad` (unwrapped phase, drift included), `displacement_std_um` |
| `snr` | `distance_m`, `window_m`, `temperature_c`, `peak_amplitude`, `noise_floor` (median of the profile outside `window_m` around the peak), `snr_db` (per frame) |
| `calibration-repeatability` | `distance_m`, `runs` (per calibration: `calibration_temperature_c`, `temperature_c`, `peak_m`, `peak_amplitude`), `peak_m_over_runs`, `peak_amplitude_over_runs` (summaries of the run means) |
| `leakage-residual` | `--preset loopback`. `temperature_c`, `loopback_phase_std_rad` (loopback phase of the first sweep over the frames), RMS per frame of the regular subsweep: `raw_rms`, `residual_rms` (first frame subtracted as the leakage, rotated by the loopback phases), `residual_without_phases_rms` (without the rotation), `tx_off_rms` (transmitter-off subsweep: the noise level) |
| `coherent-background` | `--preset loopback`. `restart`, `test_frames`, `temperature_c`, `tx_off_rms`, `backgrounds` (per size: `frames`, `residual_rms` with loopback phases, `residual_without_phases_rms` plain mean, over the test frames) |
| `temperature-amplitude` | `distance_m`, `window_m`, `point_m`, `profile`, `temperature_c`, `bins` (per sensor temperature: `temperature_c`, `frames`, `amplitude` mean, `measured_ratio` against the reference temperature, `model_ratio` from `temperature_adjustment_factors`) |
| `timing` | `temperature_c`, `interval_ms` (from the sensor ticks), `jitter_ms` (peak to peak), `delayed_frames` (`frame_delayed` flag), `long_gaps` (intervals above 1.5 × median), `host_interval_ms`, `host_minus_sensor_ms` (host delivery jitter and clock drift) |
