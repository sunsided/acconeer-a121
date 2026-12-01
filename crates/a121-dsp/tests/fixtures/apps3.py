"""Golden data of the parking, hand motion, surface velocity and cargo applications, from the
Acconeer Python Exploration Tool.

generate.py calls generate() and writes apps3.json. The frames are synthetic: static clutter,
reflectors with a known motion and Gaussian noise. Fake clients feed them to the Python
applications, which drive a client themselves.
"""

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import parking

from apps import clean, noise, sensor_json
from detectors import BASE_STEP_M, iq_json, make_result, metadata_for

SENSOR_ID = 1


class FakeClient:
    """A client that gives frames from a function of the session and the frame index.

    `frame(config, index)` returns a complex frame and a temperature for a sensor config. A
    session with several groups gives one frame per group.
    """

    def __init__(self, frame):
        self.frame = frame
        self.session = None
        self.index = 0
        self.log = []

    def setup_session(self, session_config):
        self.session = session_config
        metadata = [{SENSOR_ID: metadata_for(group[SENSOR_ID])} for group in session_config.groups]
        self.metadata = metadata
        return metadata if len(metadata) > 1 else metadata[0][SENSOR_ID]

    def start_session(self):
        pass

    def stop_session(self):
        pass

    def attach_recorder(self, recorder):
        pass

    def detach_recorder(self):
        return None

    def get_next(self):
        results = []
        entries = []
        previous = None
        for group, metadata in zip(self.session.groups, self.metadata):
            config = group[SENSOR_ID]
            # Groups with the same config get the same frame: the Rust port measures it once.
            if previous is None or previous[0] != config:
                z, temperature = self.frame(config, self.index)
                z = np.round(z)
                previous = (config, z, temperature)
            _, z, temperature = previous
            entries.append({"iq": iq_json(z), "temperature": temperature})
            results.append({SENSOR_ID: make_result(z, metadata[SENSOR_ID], temperature)})
        self.index += 1
        self.log.append(entries)
        return results if len(results) > 1 else results[0][SENSOR_ID]


def parking_config_json(config):
    """Returns the sensor config and update rate of a parking config."""
    app = parking.RefApp(client=None, sensor_id=SENSOR_ID, ref_app_config=config)
    return {"sensor": sensor_json(app.sensor_config), "update_rate": app.session_config.update_rate}


PARKING_CUSTOM = [
    dict(range_start_m=0.5, range_end_m=4.9, profile=3, hwaas=12),
    dict(range_start_m=0.32, range_end_m=0.33, profile=5, obstruction_detection=True,
         obstruction_start_m=0.01, obstruction_end_m=0.011),
    dict(range_start_m=0.09, range_end_m=1.0, profile=1, obstruction_detection=True,
         obstruction_start_m=0.02, obstruction_end_m=0.07),
]

# Parking scenarios: config, and per frame the car distance (None without a car), the
# extra amplitude on the obstruction points, and the temperature.
PARKING_SCENARIOS = [
    {
        "name": "pole",
        "config": dict(range_start_m=0.2, range_end_m=3.0, hwaas=24, profile=2,
                       amplitude_threshold=6.0, weighted_distance_threshold_m=0.9,
                       update_rate=6.0, queue_length_n=6),
        "frames": [(None, 0, 25)] * 3 + [(1.4, 0, 26)] * 8 + [(None, 0, 27), (1.45, 0, 27)]
        + [(2.6, 0, 30)] * 3 + [(0.6, 0, 31), (2.4, 0, 32)] * 3 + [(None, 0, 40)] * 7,
    },
    {
        "name": "ground",
        "config": dict(range_start_m=0.1, range_end_m=0.4, hwaas=24, profile=1,
                       update_rate=2.0, queue_length_n=3, amplitude_threshold=8.0,
                       obstruction_detection=True, obstruction_start_m=0.03,
                       obstruction_end_m=0.05, obstruction_distance_threshold=0.06),
        "frames": [(None, 0, 20)] * 2 + [(0.25, 0, 21)] * 4 + [(0.25, 2500, 22)] * 5
        + [(None, 0, 22)] * 6 + [(0.3, 0, 5)] * 4,
    },
]

PARKING_CALIBRATION_TEMPERATURES = [24, 26, 25]


def parking_frame_function(config, scenario, rng):
    """Returns the frame function of the fake client of a parking scenario."""
    ref_config = parking.RefAppConfig(**config)
    configs = parking._ref_app.get_sensor_configs(ref_config)
    base_points = configs["base_config"].subsweeps[0].num_points

    def frame(sensor_config, index):
        points = sum(s.num_points for s in sensor_config.subsweeps)
        d = []
        for s in sensor_config.subsweeps:
            d.extend((s.start_point + np.arange(s.num_points) * s.step_length) * BASE_STEP_M)
        d = np.array(d)
        tx = [s.enable_tx for s in sensor_config.subsweeps]
        z = noise(rng, (1, points), 10.0)
        if sensor_config.subsweeps[0].enable_tx is False and not any(tx):
            calibration = index
            return z, PARKING_CALIBRATION_TEMPERATURES[calibration % 3]
        if len(tx) > 1 and tx[1] and not tx[0]:
            # Obstruction calibration: the leakage on the obstruction points.
            z[0, base_points:] += 2000 * np.exp(1j * 0.3) * np.exp(-((d[base_points:] - 0.03) / 0.02) ** 2)
            return z, PARKING_CALIBRATION_TEMPERATURES[index % 3]
        car, obstruction, temperature = scenario[index - 3]
        if car is not None:
            width = 0.05
            z[0, :base_points] += 1500 * np.exp(1j * 1.1) * np.exp(-((d[:base_points] - car) / width) ** 2)
        if len(tx) > 1:
            leak = 2000 * np.exp(1j * 0.3) * np.exp(-((d[base_points:] - 0.03) / 0.02) ** 2)
            z[0, base_points:] += leak + obstruction * np.exp(-((d[base_points:] - 0.045) / 0.01) ** 2)
        return z, temperature

    return frame


def parking_golden(rng):
    """Returns parking config translations and app runs with a calibration."""
    configs = []
    for name, config in [
        ("default", parking.RefAppConfig()),
        ("ground", parking.get_ground_config()),
        ("pole", parking.get_pole_config()),
    ]:
        configs.append({"preset": name, **parking_config_json(config)})
    for fields in PARKING_CUSTOM:
        configs.append({"config": fields, **parking_config_json(parking.RefAppConfig(**fields))})

    scenarios = []
    for s in PARKING_SCENARIOS:
        client = FakeClient(parking_frame_function(s["config"], s["frames"], rng))
        app = parking.RefApp(client=client, sensor_id=SENSOR_ID, ref_app_config=parking.RefAppConfig(**s["config"]))
        app.calibrate_ref_app()
        context = app.context
        calibration = [
            {"tx_off": entries[0], "obstruction": entries[2] if len(entries) > 2 else None}
            for entries in client.log
        ]
        client.log = []
        app = parking.RefApp(client=client, sensor_id=SENSOR_ID, ref_app_config=parking.RefAppConfig(**s["config"]),
                             context=context)
        app.start()
        frames = []
        for _ in s["frames"]:
            r = app.get_next()
            e = r.extra_result
            frames.append({
                **client.log[-1][0],
                "car_detected": bool(r.car_detected), "obstruction_detected": bool(r.obstruction_detected),
                "closest_object_m": float(e.closest_object_dist),
                "signature_history": [[float(a), float(b)] for a, b in e.signature_history],
                "parking_data": clean(e.parking_data),
                "obstruction_signature": None if e.obstruction_data is None else clean(e.obstruction_signature),
                "obstruction_data": [] if e.obstruction_data is None else clean(e.obstruction_data),
            })
        scenarios.append({
            "name": s["name"], "config": s["config"], "calibration": calibration,
            "noise_level": context.noise_level, "calibration_temperature": context.calibration_temperature,
            "obstruction_center": clean(context.obstruction_center) if context.obstruction_calibration_done else None,
            "obstruction_noise_level": context.obstruction_noise_level if context.obstruction_calibration_done else None,
            "frames": frames,
        })
    return {"configs": configs, "scenarios": scenarios}


def generate():
    """Returns all golden data of this module."""
    rng = np.random.default_rng(24680)
    return {
        "parking": parking_golden(rng),
    }
