# A121 signal processing

Signal processing for Acconeer A121 IQ frames:

- `sparse_iq`: amplitude, phase and the distance-velocity (range-Doppler) map;
- `presence`: intra-frame and inter-frame presence detection;
- `distance`: the distance detector (config translation, matched filter, CFAR, fixed and
  recorded thresholds, close range leakage cancellation, calibration context);
- `speed`: the speed detector (Welch power spectrum over the sweeps of each point);
- `phase_tracking`: relative motion of the strongest reflector from its phase;
- `breathing`: breathing rate from the chest motion, located with the presence detector;
- `vibration`: displacement spectrum of one point, with a CFAR threshold over the peaks;
- `algo`: helpers the detectors share (peaks, distance filter, double-buffering filter,
  phase unwrapping, strength, PRF selection);
- `cfar`: two-dimensional order-statistic CFAR (map median) on a range-Doppler map;
- `integrate`: non-coherent integration of maps over frames;
- `axes`: distance and velocity axes.

Golden tests compare `sparse_iq`, `presence`, the distance and speed detectors, and the
phase tracking, breathing and vibration applications with the Acconeer Python Exploration
Tool on the same frames.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. `sparse_iq` and
`presence` are ports of the Acconeer Python Exploration Tool (Copyright Acconeer AB, Clear
BSD license, `BSD-3-Clause-Clear`), as are `algo`, `distance`, `speed`, `phase_tracking`, `breathing` and `vibration`; those parts are licensed
under both. The license texts are in `LICENSES/`.

Unofficial; not affiliated with or endorsed by Acconeer AB.
