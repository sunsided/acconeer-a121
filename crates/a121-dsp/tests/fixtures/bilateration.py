"""Golden data of the bilateration processor, from the Acconeer Python Exploration Tool.

generate.py calls generate() and writes bilateration.json. The inputs are synthetic distance
detector results of two sensors: targets that move in front of the sensor pair, a target
that only one sensor sees, misses, clutter, closely spaced peaks and frames with more than
10 peaks. The processor uses only the distances and strengths of a detector result.
"""

import types

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import bilateration

from apps import clean

FRAMES = 120

SCENARIOS = [
    # One target that moves from the left to the right, and a static target that only the
    # left sensor sees.
    dict(
        config=dict(),
        update_rate=20.0,
        sensor_ids=[1, 2],
        targets=[((-0.4, 0.6), (0.8, 0.0)), ((0.3, 0.5), (0.0, 0.0))],
        only_left=[1],
        miss=0.1,
        clutter=0.1,
        crowd=0.0,
    ),
    # Two moving targets, a wide sensor pair and a responsive filter.
    dict(
        config=dict(sensor_spacing_m=0.2, sensitivity=0.9, max_anticipated_velocity_mps=1.0),
        update_rate=10.0,
        sensor_ids=[2, 1],
        targets=[((0.5, 0.4), (-0.5, 0.2)), ((-0.2, 1.2), (0.1, -0.3))],
        only_left=[],
        miss=0.2,
        clutter=0.2,
        crowd=0.0,
    ),
    # A robust filter, a short dead reckoning and frames with many closely spaced peaks.
    dict(
        config=dict(sensitivity=0.1, dead_reckoning_duration_s=0.2),
        update_rate=30.0,
        sensor_ids=[1, 2],
        targets=[((0.0, 0.3), (0.0, 0.4)), ((0.2, 0.9), (-0.2, 0.0))],
        only_left=[],
        miss=0.05,
        clutter=0.3,
        crowd=0.15,
    ),
]


def sensor_distances(rng, scenario, frame, position, spacing):
    """Returns the distances and strengths that one sensor sees in a frame."""
    x_sensor = -spacing / 2 if position == "left" else spacing / 2
    t = frame / scenario["update_rate"]
    distances, strengths = [], []

    for index, ((x0, y0), (vx, vy)) in enumerate(scenario["targets"]):
        if position == "right" and index in scenario["only_left"]:
            continue
        if rng.random() < scenario["miss"]:
            continue
        x, y = x0 + vx * t, y0 + vy * t
        distances.append(np.hypot(x - x_sensor, y) + rng.normal(0, 0.002))
        strengths.append(rng.normal(10.0, 3.0))

    if rng.random() < scenario["clutter"]:
        distances.append(rng.uniform(0.1, 2.0))
        strengths.append(rng.normal(0.0, 3.0))

    # A crowded frame: 16 extra peaks, some of them closer than the sensor spacing.
    if rng.random() < scenario["crowd"]:
        for _ in range(16):
            distances.append(rng.uniform(0.1, 3.0))
            strengths.append(rng.normal(5.0, 3.0))

    return distances, strengths


def run(rng, scenario):
    """Runs one scenario and returns its inputs and results."""
    config = bilateration.ProcessorConfig(**scenario["config"])
    session = a121.SessionConfig(
        {1: a121.SensorConfig(), 2: a121.SensorConfig()}, update_rate=scenario["update_rate"]
    )
    left_id, right_id = scenario["sensor_ids"]
    processor = bilateration.Processor(session, config, scenario["sensor_ids"])
    frames = []

    for frame in range(FRAMES):
        left = sensor_distances(rng, scenario, frame, "left", config.sensor_spacing_m)
        right = sensor_distances(rng, scenario, frame, "right", config.sensor_spacing_m)
        result = processor.process(
            {
                left_id: types.SimpleNamespace(distances=np.array(left[0]), strengths=np.array(left[1])),
                right_id: types.SimpleNamespace(distances=np.array(right[0]), strengths=np.array(right[1])),
            }
        )
        frames.append(
            {
                "left": {"distances": clean(left[0]), "strengths": clean(left[1])},
                "right": {"distances": clean(right[0]), "strengths": clean(right[1])},
                "points": [
                    clean([p.angle, p.distance, p.x_coord, p.y_coord]) for p in result.points
                ],
                "objects": [
                    {"distance": float(o.distance), "position": o.sensor_position}
                    for o in result.objects_without_counterpart
                ],
            }
        )

    return {
        "sensor_spacing_m": config.sensor_spacing_m,
        "max_anticipated_velocity_mps": config.max_anticipated_velocity_mps,
        "dead_reckoning_duration_s": config.dead_reckoning_duration_s,
        "sensitivity": config.sensitivity,
        "update_rate": scenario["update_rate"],
        "frames": frames,
    }


def generate():
    """Returns the golden data of all scenarios."""
    rng = np.random.default_rng(7182)
    return [run(rng, scenario) for scenario in SCENARIOS]
