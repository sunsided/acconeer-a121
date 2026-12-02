"""Generates golden data for the a121-dsp tests with the Acconeer Python Exploration Tool.

Run: python3 -B crates/a121-dsp/tests/fixtures/generate.py
Needs acconeer-exptool (Clear BSD). Writes golden.json, detectors.json, apps.json,
apps2.json, apps3.json, obstacle.json, bilateration.json and compensation.json
next to this file.
"""

import json
import pathlib

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121._core.entities.containers import ResultContext
from acconeer.exptool.a121.algo import presence, sparse_iq

SPF, POINTS, FRAMES, FRAME_RATE = 16, 12, 40, 10.0
# The reflector stops moving after this frame, so the inter score falls and the timeout acts.
MOVING_FRAMES = 10
# Inter-frame presence timeout of the second presence processor, in seconds.
TIMEOUT_S = 1


def make_frames():
    """Deterministic frames: static reflector, a reflector that moves and then stops, and noise."""
    rng = np.random.default_rng(1234)
    frames = []
    for f in range(FRAMES):
        sweeps = np.arange(SPF)[:, None]
        points = np.arange(POINTS)[None, :]
        static = 800 * np.exp(-((points - 3) ** 2) / 2.0)
        phase = 2 * np.pi * (0.15 * sweeps + 0.05 * f)
        moving = 400 * np.exp(-((points - 8) ** 2) / 2.0) * np.exp(1j * phase) * (f < MOVING_FRAMES)
        noise = rng.normal(0, 20, (SPF, POINTS)) + 1j * rng.normal(0, 20, (SPF, POINTS))
        z = np.round(static + moving + noise)
        frames.append(z)
    return frames


def main():
    frames = make_frames()
    config = a121.SensorConfig(
        sweeps_per_frame=SPF, num_points=POINTS, start_point=100, step_length=2,
        frame_rate=FRAME_RATE,
    )
    session = a121.SessionConfig(config)

    sparse = sparse_iq.Processor(
        session_config=session,
        processor_config=sparse_iq.ProcessorConfig(amplitude_method=sparse_iq.AmplitudeMethod.COHERENT),
    )
    metadata = a121.Metadata(
        frame_data_length=SPF * POINTS, sweep_data_length=POINTS,
        subsweep_data_offset=np.array([0]), subsweep_data_length=np.array([POINTS]),
        calibration_temperature=25, tick_period=0, base_step_length_m=0.0025,
        max_sweep_rate=1000.0, high_speed_mode=False,
    )
    pres = presence._processors.Processor(
        sensor_config=config, metadata=metadata,
        processor_config=presence._processors.ProcessorConfig(),
    )
    pres_timeout = presence._processors.Processor(
        sensor_config=config, metadata=metadata,
        processor_config=presence._processors.ProcessorConfig(inter_frame_presence_timeout=TIMEOUT_S),
    )

    out = {
        "spf": SPF, "points": POINTS, "frame_rate": FRAME_RATE, "timeout_s": TIMEOUT_S, "frames": [],
    }
    for z in frames:
        frame_struct = np.empty(z.shape, dtype=[("real", "i2"), ("imag", "i2")])
        frame_struct["real"], frame_struct["imag"] = z.real, z.imag
        result = a121.Result(
            data_saturated=False, frame_delayed=False, calibration_needed=False,
            temperature=25, tick=0, frame=frame_struct,
            context=ResultContext(metadata=metadata, ticks_per_second=1000),
        )
        s = sparse.process([{1: result}])[0][1][0]
        p = pres.process(result)
        pt = pres_timeout.process(result)
        out["frames"].append({
            "iq": [[int(v.real), int(v.imag)] for v in z.flatten()],
            "amplitudes": s.amplitudes.tolist(),
            "phases": s.phases.tolist(),
            "dv_map": s.distance_velocity_map.flatten().tolist(),
            "intra_score": float(p.intra_presence_score),
            "inter_score": float(p.inter_presence_score),
            "intra": p.intra.tolist(),
            "inter": p.inter.tolist(),
            "detected": bool(p.presence_detected),
            "distance": float(p.presence_distance),
            "timeout_inter_score": float(pt.inter_presence_score),
            "timeout_detected": bool(pt.presence_detected),
        })

    path = pathlib.Path(__file__).with_name("golden.json")
    path.write_text(json.dumps(out))
    print(f"wrote {path}")

    import detectors

    path = pathlib.Path(__file__).with_name("detectors.json")
    path.write_text(json.dumps(detectors.generate(), separators=(",", ":")))
    print(f"wrote {path}")

    import apps

    path = pathlib.Path(__file__).with_name("apps.json")
    path.write_text(json.dumps(apps.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")

    import apps2

    path = pathlib.Path(__file__).with_name("apps2.json")
    path.write_text(json.dumps(apps2.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")

    import apps3

    path = pathlib.Path(__file__).with_name("apps3.json")
    path.write_text(json.dumps(apps3.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")

    import obstacle

    path = pathlib.Path(__file__).with_name("obstacle.json")
    path.write_text(json.dumps(obstacle.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")

    import bilateration

    path = pathlib.Path(__file__).with_name("bilateration.json")
    path.write_text(json.dumps(bilateration.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")

    import compensation

    path = pathlib.Path(__file__).with_name("compensation.json")
    path.write_text(json.dumps(compensation.generate(), separators=(",", ":"), allow_nan=False))
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
