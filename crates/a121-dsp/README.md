# A121 signal processing

Signal processing for Acconeer A121 IQ frames:

- `sparse_iq`: amplitude, phase and the distance-velocity (range-Doppler) map;
- `presence`: intra-frame and inter-frame presence detection;
- `cfar`: two-dimensional order-statistic CFAR (map median) on a range-Doppler map;
- `integrate`: non-coherent integration of maps over frames;
- `axes`: distance and velocity axes.

Golden tests compare `sparse_iq` and `presence` with the Acconeer Python Exploration Tool on
the same frames.

## License

Licensed under any of EUPL-1.2, Apache-2.0 or MIT, at your option. `sparse_iq` and
`presence` are ports of the Acconeer Python Exploration Tool (Copyright Acconeer AB, Clear
BSD license, `BSD-3-Clause-Clear`); those parts are licensed under both. The license texts
are in `LICENSES/`.

Unofficial; not affiliated with or endorsed by Acconeer AB.
