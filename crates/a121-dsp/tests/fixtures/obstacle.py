"""Golden data of the obstacle detector, from the Acconeer Python Exploration Tool.

generate.py calls generate() and writes obstacle.json. The frames are synthetic: a loopback
for the offset calibration, static clutter, reflectors that move with a known speed, an
object close to the sensor for the close proximity detection, and Gaussian noise. A fake
client feeds them to the Python detector, which drives a client itself.
"""

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import obstacle

from apps import PERCEIVED_WAVELENGTH, clean, noise, sensor_json
from detectors import BASE_STEP_M, envelope, iq_json, make_offset_frame, make_result, metadata_for

NOISE_STD = 8.0
CALIBRATION_TEMPERATURES = [24, 26, 25]


class FakeClient:
    """A client with several sensors that gives frames from a function.

    `frame(sensor_id, config, index)` returns a complex frame and a temperature. Each
    get_next gives one frame per sensor of each group, in group order.
    """

    def __init__(self, frame):
        self.frame = frame
        self.session = None
        self.metadata = None
        self.index = 0
        self.log = []

    def setup_session(self, session_config):
        self.session = session_config
        self.index = 0
        self.metadata = [
            {sensor_id: metadata_for(config) for sensor_id, config in group.items()}
            for group in session_config.groups
        ]
        return self.metadata

    def start_session(self):
        pass

    def stop_session(self):
        pass

    def attach_recorder(self, recorder):
        pass

    def detach_recorder(self):
        return None

    def get_next(self):
        results, entries = [], []
        for group, metadata in zip(self.session.groups, self.metadata):
            result = {}
            for sensor_id, config in group.items():
                z, temperature = self.frame(sensor_id, config, self.index)
                z = np.round(z)
                entries.append({"sensor_id": sensor_id, "iq": iq_json(z), "temperature": temperature})
                result[sensor_id] = make_result(z, metadata[sensor_id], temperature)
            results.append(result)
        self.index += 1
        self.log.append(entries)
        return results


TRANSLATIONS = [
    dict(),
    dict(enable_close_proximity_detection=True),
    dict(start_m=0.1, end_m=1.0, profile=3, step_length=2, hwaas=20),
    dict(start_m=0.05, end_m=0.3, profile=1, step_length=1, sweeps_per_frame=32),
    dict(start_m=0.3, end_m=2.0, profile=5, step_length=6, max_robot_speed=1.2),
    dict(start_m=0.2, end_m=0.5, profile=2, step_length=4, enable_close_proximity_detection=True),
    dict(subsweep_configurations=[
        dict(start_point=8, num_points=2, step_length=6, profile=1, hwaas=40),
        dict(start_point=70, num_points=40, step_length=2, profile=1, hwaas=8),
    ], enable_close_proximity_detection=True, update_rate=30.0),
]

SCENARIOS = [
    {
        "name": "single",
        "sensor_ids": [1],
        "config": dict(start_m=0.2, end_m=0.5, step_length=4, profile=2, sweeps_per_frame=8,
                       max_robot_speed=0.2, update_rate=15.0, num_frames_in_recorded_threshold=5),
        # Per sensor: start distance (m), speed (m/s), amplitude, first and last frame.
        "targets": {1: [(0.45, -0.1, 1500, 0, 20), (0.35, 0.06, 800, 3, 14)]},
        "frames": 20,
    },
    {
        "name": "multi",
        "sensor_ids": [1, 2],
        "config": dict(subsweep_configurations=[
            dict(start_point=70, num_points=40, step_length=2, profile=1, hwaas=8),
            dict(start_point=90, num_points=34, step_length=3, profile=2, hwaas=8),
        ], sweeps_per_frame=8, max_robot_speed=0.3, update_rate=20.0, peak_sorting_method=2,
            num_frames_in_recorded_threshold=4, kalman_sensitivity=0.9, dead_reckoning_duration_s=0.15),
        "targets": {
            1: [(0.265, -0.04, 1500, 0, 14)],
            2: [(0.21, 0.08, 1200, 0, 6), (0.29, -0.12, 900, 2, 14)],
        },
        "frames": 14,
    },
    {
        "name": "close",
        "sensor_ids": [1],
        "config": dict(start_m=0.15, end_m=0.45, step_length=4, profile=1, sweeps_per_frame=8,
                       max_robot_speed=0.1, update_rate=10.0, num_frames_in_recorded_threshold=4,
                       enable_close_proximity_detection=True),
        # The target at 0.16 m lasts one frame. Its Kalman filter ends in the next frame, so
        # the filter of the target at 0.40 m skips that frame, as exptool iterates a list
        # that it shrinks.
        "targets": {1: [(0.3, -0.05, 1000, 0, 30), (0.16, 0.0, 1200, 10, 11),
                        (0.40, -0.03, 1200, 10, 28)]},
        "close": (18, 23),
        # Frame index: robot speed set with update_robot_speed before the frame.
        "robot_speed": {5: 0.07, 12: -0.02},
        "frames": 28,
    },
]


def detector_config(fields):
    """Returns a detector config from JSON fields."""
    fields = dict(fields)
    if "subsweep_configurations" in fields:
        fields["subsweep_configurations"] = [
            a121.SubsweepConfig(**s) for s in fields["subsweep_configurations"]
        ]
    return obstacle.DetectorConfig(**fields)


def frame_function(scenario, client_state, rng):
    """Returns the frame function of the fake client of a scenario."""
    config = detector_config(scenario["config"])
    close_from, close_to = scenario.get("close", (None, None))

    def frame(sensor_id, sensor_config, index):
        first = sensor_config.subsweeps[0]
        if first.enable_loopback:
            return make_offset_frame(rng), 25
        spf = sensor_config.sweeps_per_frame
        sweeps = np.arange(spf)[:, None]
        running = client_state["running"]
        columns = []
        for s in sensor_config.subsweeps:
            d = (s.start_point + np.arange(s.num_points) * s.step_length) * BASE_STEP_M
            column = 600 * envelope(d, 0.32, s.profile) * np.exp(0.7j) * np.ones((spf, 1))
            column = column + 3000 * envelope(d, 0.0, s.profile) * np.exp(1.3j)
            if running:
                t = index / config.update_rate + sweeps / sensor_config.sweep_rate
                for start, speed, amplitude, begin, end in scenario["targets"][sensor_id]:
                    if begin <= index < end:
                        distance = start + speed * t
                        phase = 2 * np.pi * distance / PERCEIVED_WAVELENGTH
                        column = column + amplitude * envelope(d, distance, s.profile) * np.exp(1j * phase)
                is_close = s.start_point == 8 and s.num_points == 2
                if is_close and close_from is not None and close_from <= index < close_to:
                    column = column + 2500 * np.exp(1j * rng.uniform(0, 2 * np.pi, (spf, 1)))
            columns.append(column + noise(rng, (spf, s.num_points), NOISE_STD))
        z = np.concatenate(columns, axis=1)
        if running:
            temperature = 25 + index // 6
        else:
            temperature = CALIBRATION_TEMPERATURES[index % 3]
        return z, temperature

    return frame


def target_json(targets):
    """Returns targets as [distance, velocity, strength] lists."""
    return [[float(t.distance), float(t.velocity), float(t.strength)] for t in targets]


def context_json(context):
    """Returns the calibration of one sensor."""
    return {
        "loopback_peak_location_m": float(context.loopback_peak_location_m),
        "reference_temperature": float(context.reference_temperature),
        "mean_sweeps": [clean(s.mean_sweep) for s in context.subsweep_contexts],
        "std_sweeps": [clean(s.std_sweep) for s in context.subsweep_contexts],
    }


def scenario_golden(scenario, rng):
    """Calibrates and runs the Python detector on one scenario."""
    state = {"running": False}
    client = FakeClient(frame_function(scenario, state, rng))
    sensor_ids = scenario["sensor_ids"]
    detector = obstacle.Detector(
        client=client, sensor_ids=sensor_ids, detector_config=detector_config(scenario["config"])
    )
    detector.calibrate_detector()
    offset, *threshold = client.log
    client.log = []

    state["running"] = True
    detector.start()
    frames = []
    for index in range(scenario["frames"]):
        robot_speed = scenario.get("robot_speed", {}).get(index)
        if robot_speed is not None:
            detector.update_robot_speed(robot_speed)
        result = detector.get_next()
        results = {}
        for sensor_id in sensor_ids:
            r = result.processor_results[sensor_id]
            entry = {
                "targets": target_json(r.targets),
                "dv": float(r.extra_result.dv),
                "close_proximity_trig": None if result.close_proximity_trig is None
                else bool(result.close_proximity_trig[sensor_id]),
            }
            if index == 0:
                entry["subsweeps"] = [
                    {
                        "fft_map": clean(e.fft_map.flatten()),
                        "fft_map_threshold": clean(e.fft_map_threshold.flatten()),
                        "r": clean(e.r),
                    }
                    for e in r.subsweeps_extra_results
                ]
            results[str(sensor_id)] = entry
        frames.append({
            "inputs": client.log[-1], "results": results, "robot_speed": robot_speed,
            "current_velocity": float(result.current_velocity),
        })
    detector.stop()

    return {
        "name": scenario["name"],
        "sensor_ids": sensor_ids,
        "config": scenario["config"],
        "offset": offset,
        "threshold": threshold,
        "context": {
            str(sensor_id): context_json(detector.context.single_sensor_contexts[sensor_id])
            for sensor_id in sensor_ids
        },
        "frames": frames,
    }


def generate():
    """Returns all golden data of this module."""
    rng = np.random.default_rng(97531)
    translations = []
    for fields in TRANSLATIONS:
        sensor = obstacle.Detector._get_sensor_config(detector_config(fields))
        translations.append({"config": fields, "sensor": sensor_json(sensor)})
    return {
        "translations": translations,
        "scenarios": [scenario_golden(s, rng) for s in SCENARIOS],
    }
