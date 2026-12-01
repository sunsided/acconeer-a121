"""Writes small exptool `.h5` recordings for the radar H5 reader tests.

Run: python3 -I apps/radar/tests/fixtures/generate_h5.py
Needs acconeer-exptool (Clear BSD) and h5py. Writes single.h5 and multi.h5 next to this
file. The recorder of exptool writes the files, so the layout is exactly what exptool
writes for a recording of a live session.

The IQ value of frame f, entry e, sweep s, point p is
re = 1000 * f + 100 * e + 10 * s + p and im = -re.
"""

import pathlib

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool._core.entities import ClientInfo
from acconeer.exptool._core.int_16_complex import complex_array_to_int16_complex
from acconeer.exptool.a121._core.entities import Metadata, Result, SensorInfo, ServerInfo
from acconeer.exptool.a121._core.entities.containers import ResultContext
from acconeer.exptool.a121._core.recording.h5_record.recorder import H5Recorder

HERE = pathlib.Path(__file__).parent
TICKS_PER_SECOND = 1000
# The ticks start just below 2^32, so the stored (unwrapped) ticks go past the u32 range.
FIRST_TICK = 2**32 - 150
TICK_STEP = 100


def metadata(config, entry):
    """Metadata as the server reports it for `config`, with values that the tests can check."""
    lengths = [s.num_points for s in config.subsweeps]
    offsets = np.cumsum([0] + lengths[:-1])
    sweep = sum(lengths)
    return Metadata(
        frame_data_length=sweep * config.sweeps_per_frame,
        sweep_data_length=sweep,
        subsweep_data_offset=np.array(offsets),
        subsweep_data_length=np.array(lengths),
        calibration_temperature=20 + entry,
        tick_period=0,
        base_step_length_m=0.0025,
        max_sweep_rate=1000.0 + entry,
        high_speed_mode=entry % 2 == 0,
    )


def frame(f, e, config, meta):
    """Deterministic frame [sweeps, points] of entry `e` in frame `f`."""
    sweeps = np.arange(config.sweeps_per_frame)[:, None]
    points = np.arange(meta.sweep_data_length)[None, :]
    re = 1000 * f + 100 * e + 10 * sweeps + points
    return complex_array_to_int16_complex((re - 1j * re).astype(np.complex128))


def write(path, session, frames):
    """Records `frames` measurements of `session` into `path`."""
    entries = [
        [(sensor_id, cfg) for sensor_id, cfg in group.items()] for group in session.groups
    ]
    metas, index = [], 0
    for group in entries:
        metas.append({})
        for sensor_id, cfg in group:
            metas[-1][sensor_id] = metadata(cfg, index)
            index += 1

    server_info = ServerInfo(
        rss_version="a121-v1.14.0",
        sensor_count=2,
        ticks_per_second=TICKS_PER_SECOND,
        sensor_infos={1: SensorInfo(connected=True), 2: SensorInfo(connected=True)},
        hardware_name="xm125",
    )

    path.unlink(missing_ok=True)
    with H5Recorder(
        path,
        _lib_version="7.18.2",
        _timestamp="2026-12-01T12:00:00",
        _uuid="00000000-0000-0000-0000-000000000001",
    ) as recorder:
        recorder._start(client_info=ClientInfo(), server_info=server_info)
        recorder._start_session(config=session, metadata=metas, calibrations=None)
        for f in range(frames):
            extended, index = [], 0
            for g, group in enumerate(entries):
                extended.append({})
                for sensor_id, cfg in group:
                    meta = metas[g][sensor_id]
                    extended[-1][sensor_id] = Result(
                        data_saturated=f == 1,
                        frame_delayed=f == 2,
                        calibration_needed=index == 1,
                        temperature=30 + f,
                        frame=frame(f, index, cfg, meta),
                        tick=FIRST_TICK + TICK_STEP * f + g,
                        context=ResultContext(metadata=meta, ticks_per_second=TICKS_PER_SECOND),
                    )
                    index += 1
            recorder._sample(extended)


def subsweep(**kwargs):
    """A subsweep config with a short range."""
    return a121.SubsweepConfig(start_point=80, step_length=2, **kwargs)


def main():
    single = a121.SessionConfig(
        a121.SensorConfig(
            subsweeps=[subsweep(num_points=6, hwaas=4)],
            sweeps_per_frame=4,
            frame_rate=10.0,
        )
    )
    write(HERE / "single.h5", single, 5)

    multi = a121.SessionConfig(
        [
            {
                1: a121.SensorConfig(
                    subsweeps=[
                        subsweep(num_points=3, profile=a121.Profile.PROFILE_1, prf=a121.PRF.PRF_19_5_MHz),
                        subsweep(num_points=2, profile=a121.Profile.PROFILE_3, receiver_gain=10),
                    ],
                    sweeps_per_frame=2,
                    inter_sweep_idle_state=a121.IdleState.SLEEP,
                ),
                2: a121.SensorConfig(
                    subsweeps=[subsweep(num_points=4, profile=a121.Profile.PROFILE_5, prf=a121.PRF.PRF_5_2_MHz)],
                    sweeps_per_frame=3,
                    sweep_rate=500.0,
                ),
            },
            {
                1: a121.SensorConfig(
                    subsweeps=[subsweep(num_points=5, enable_loopback=True, phase_enhancement=True)],
                    sweeps_per_frame=1,
                    inter_frame_idle_state=a121.IdleState.READY,
                    inter_sweep_idle_state=a121.IdleState.READY,
                ),
            },
        ],
        update_rate=20.0,
    )
    write(HERE / "multi.h5", multi, 3)


if __name__ == "__main__":
    main()
