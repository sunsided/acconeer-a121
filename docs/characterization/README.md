# Characterization data (M9)

Dated measurements of the A121 on our bench, written by `radar-characterize`
(`task characterize`, see [`../hardware-validation.md`](../hardware-validation.md) for how
to run each mode).

> **These are references, not benchmarks.** The values are measured with Acconeer's
> firmware (the stock Exploration Server) or with RSS in our own `xm125-fw`. They are only
> used as a reference to check and tune our own implementation (for example the M10
> compensation work) on the same hardware. They are not performance comparisons or ratings
> of Acconeer's software, and they must not be published or used as such. Every report
> repeats this rule in its `notice` field.

## Files

One JSON file per run, named `<UTC date>T<hhmmss>Z-<mode>.json`, for example
`2026-12-02T101112Z-distance-bias.json`. A second run of the same mode in the same second
gets a suffix (`-2`, `-3`, …); the tool never overwrites a report, also not with `--out`. Commit the files that matter with the change that
uses them; a note in the commit body says what the setup was.

Each file has these top-level keys:

| Key | Content |
|---|---|
| `format`, `version` | `"a121-characterization"`, `1` |
| `notice` | The "references, not benchmarks" rule |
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
| `timing` | `temperature_c`, `interval_ms` (from the sensor ticks), `jitter_ms` (peak to peak), `delayed_frames` (`frame_delayed` flag), `long_gaps` (intervals above 1.5 × median), `host_interval_ms`, `host_minus_sensor_ms` (host delivery jitter and clock drift) |
