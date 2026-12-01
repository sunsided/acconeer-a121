# A121 signal processing

Signal processing for Acconeer A121 IQ frames:

- `sparse_iq`: amplitude, phase and the distance-velocity (range-Doppler) map;
- `presence`: intra-frame and inter-frame presence detection;
- `distance`: the distance detector (config translation, matched filter, CFAR, fixed and
  recorded thresholds, close range leakage cancellation, calibration context);
- `speed`: the speed detector (Welch power spectrum over the sweeps of each point);
- `algo`: helpers the detectors share (peaks, distance filter, strength, PRF selection);
- `cfar`: two-dimensional order-statistic CFAR (map median) on a range-Doppler map;
- `integrate`: non-coherent integration of maps over frames;
- `axes`: distance and velocity axes.

Golden tests compare `sparse_iq`, `presence`, and the distance and speed detectors with the Acconeer
Python Exploration Tool on the same frames.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. `sparse_iq` and
`presence` are ports of the Acconeer Python Exploration Tool (Copyright Acconeer AB, Clear
BSD license, `BSD-3-Clause-Clear`), as are `algo`, `distance` and `speed`; those parts are licensed
under both. The license texts are in `LICENSES/`.

Unofficial; not affiliated with or endorsed by Acconeer AB.
