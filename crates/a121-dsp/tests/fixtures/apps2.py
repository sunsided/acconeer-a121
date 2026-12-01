"""Golden data of the touchless button, tank level, waste level and smart presence
applications and of the presence detector config, from the Acconeer Python Exploration Tool.

generate.py calls generate() and writes apps2.json. The frames are synthetic: static
clutter, reflectors with a known motion and Gaussian noise.
"""

import types

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import PeakSortingMethod, ReflectorShape, presence, smart_presence
from acconeer.exptool.a121.algo import tank_level, touchless_button, waste_level
from acconeer.exptool.a121.algo._utils import ENVELOPE_FWHM_M
from acconeer.exptool.a121.algo.distance import ThresholdMethod
from acconeer.exptool.a121.algo.presence import _configs as presence_presets
from acconeer.exptool.a121.algo.smart_presence import _configs as smart_configs
from acconeer.exptool.a121.algo.smart_presence import _ref_app as smart_ref_app
from acconeer.exptool.a121.algo.tank_level import _configs as tank_configs
from acconeer.exptool.a121.algo.tank_level._processor import Processor as TankProcessor
from acconeer.exptool.a121.algo.tank_level._processor import ProcessorConfig as TankProcessorConfig
from acconeer.exptool.a121.algo.touchless_button import _configs as button_configs
from acconeer.exptool.a121.algo.waste_level import _configs as waste_configs

from apps import clean, noise, sensor_json
from detectors import BASE_STEP_M, TEMPERATURE, iq_json, make_result, metadata_for


def presence_processor_json(config):
    """Returns the processor parameters of a presence detector config."""
    return {
        "intra_detection_threshold": config.intra_detection_threshold,
        "inter_detection_threshold": config.inter_detection_threshold,
        "inter_frame_fast_cutoff": config.inter_frame_fast_cutoff,
        "inter_output_time_const": config.inter_output_time_const,
        "intra_frame_time_const": config.intra_frame_time_const,
        "inter_frame_presence_timeout": config.inter_frame_presence_timeout,
    }


PRESENCE_STARTS = [0.0, 0.06, 0.2, 0.5, 0.64, 1.0, 3.0]
PRESENCE_ENDS = [0.1, 0.5, 0.64, 1.2, 2.5, 7.5, 15.0]
PRESENCE_VARIANTS = [
    dict(automatic_subsweeps=True),
    dict(),
    dict(automatic_subsweeps=True, signal_quality=35.0),
    dict(profile=2, step_length=6, hwaas=20),
    dict(automatic_subsweeps=True, signal_quality=-5.0),
    dict(step_length=48),
]


def presence_configs():
    """Returns the sensor config of the presence detector for presets and a grid of ranges."""
    cases = []
    presets = [
        ("short_range", presence_presets.get_short_range_config()),
        ("medium_range", presence_presets.get_medium_range_config()),
        ("long_range", presence_presets.get_long_range_config()),
        ("low_power", presence_presets.get_low_power_config()),
        ("default", presence.DetectorConfig()),
    ]
    for name, config in presets:
        cases.append({
            "preset": name, "sensor": sensor_json(config.to_sensor_config()),
            "processor": presence_processor_json(config),
        })
    index = 0
    for start in PRESENCE_STARTS:
        for end in PRESENCE_ENDS:
            if end < start:
                continue
            fields = dict(start_m=start, end_m=end, **PRESENCE_VARIANTS[index % len(PRESENCE_VARIANTS)])
            index += 1
            config = presence.DetectorConfig(**fields)
            cases.append({"config": fields, "sensor": sensor_json(config.to_sensor_config())})
    return cases


BUTTON_SCENARIOS = [
    {
        # Close range: a hand for 6 frames, a short blip, then quiet.
        "name": "close", "type": "CLOSE_RANGE", "spf": 16,
        "hands": [(14, 20, 1), (26, 27, 2)], "frames": 40, "processor": dict(),
    },
    {
        # Far range with a long detection that starts a new background, and double
        # buffering outliers on 32 sweeps.
        "name": "far", "type": "FAR_RANGE", "spf": 32,
        "hands": [(12, 40, 1)], "frames": 52,
        "processor": dict(calibration_interval_s=1.0, patience_far=3, sensitivity_far=1.5),
    },
    {
        # Close and far range: first close, then far, then both.
        "name": "close_and_far", "type": "CLOSE_AND_FAR_RANGE", "spf": 16,
        "hands": [(14, 19, 0), (24, 30, 4), (34, 38, 2), (34, 38, 5)], "frames": 46,
        "processor": dict(patience_close=1),
    },
]

BUTTON_SENSORS = {
    "CLOSE_RANGE": button_configs.get_close_sensor_config,
    "FAR_RANGE": button_configs.get_far_sensor_config,
    "CLOSE_AND_FAR_RANGE": button_configs.get_close_and_far_sensor_config,
}


def button_frame(scenario, f, points, rng):
    """Returns a frame: static leakage per point and noise, and a hand on some points."""
    spf = scenario["spf"]
    clutter = 900 * np.exp(1j * (0.4 + 0.7 * np.arange(points)))[None, :]
    z = clutter + noise(rng, (spf, points), 6.0)
    for start, end, point in scenario["hands"]:
        if start <= f < end:
            phase = rng.uniform(-np.pi, np.pi, spf)
            z[:, point] += 500 * np.exp(1j * phase)
    if spf >= 32:
        for sweep in rng.choice(np.arange(3, spf - 3), 2, replace=False):
            z[sweep] *= 1.5 * np.exp(0.6j)
    return np.round(z)


def range_json(r):
    """Returns the values of a touchless button range result."""
    if r is None:
        return None
    return {"detection": bool(r.detection), "threshold": float(r.threshold), "score": clean(r.score.flatten())}


def button_golden(rng):
    """Runs the touchless button processor on the scenarios."""
    out = {"configs": [], "scenarios": []}
    for kind, sensor in BUTTON_SENSORS.items():
        out["configs"].append({"type": kind, "sensor": sensor_json(sensor())})
    for s in BUTTON_SCENARIOS:
        config = BUTTON_SENSORS[s["type"]]()
        config.sweeps_per_frame = s["spf"]
        metadata = metadata_for(config)
        processor = touchless_button.Processor(
            sensor_config=config, metadata=metadata,
            processor_config=touchless_button.ProcessorConfig(
                measurement_type=getattr(touchless_button.MeasurementType, s["type"]), **s["processor"],
            ),
        )
        points = sum(ss.num_points for ss in config.subsweeps)
        frames = []
        for f in range(s["frames"]):
            z = button_frame(s, f, points, rng)
            r = processor.process(make_result(z, metadata, TEMPERATURE))
            frame = {"iq": iq_json(z), "close": range_json(r.close), "far": range_json(r.far)}
            if f % 8 != 0:
                for key in ("close", "far"):
                    if frame[key] is not None:
                        del frame[key]["score"]
            frames.append(frame)
        out["scenarios"].append({
            "name": s["name"], "type": s["type"], "spf": s["spf"], "processor": s["processor"],
            "frames": frames,
        })
    return out


WASTE_SUBSWEEPS = [(40, 8, 6, 1), (100, 12, 8, 3)]
WASTE_PROCESSOR = dict(bin_start_m=0.15, bin_end_m=0.4, threshold=0.4, distance_sequence_n=3, median_filter_length=3)
# Index of the first point of the waste surface per frame; None for an empty frame.
WASTE_SURFACES = [None, 9, 9, 8, None, None, None, 4, 5, 4, 12, 13, 2, None]


def waste_golden(rng):
    """Runs the waste level processor: a surface that moves, frames without a surface."""
    config = a121.SensorConfig(
        subsweeps=[
            a121.SubsweepConfig(start_point=s, step_length=st, num_points=n, profile=a121.Profile(p))
            for s, st, n, p in WASTE_SUBSWEEPS
        ],
        sweeps_per_frame=8, frame_rate=5.0,
    )
    metadata = metadata_for(config)
    processor = waste_level.Processor(
        sensor_config=config, metadata=metadata,
        processor_config=waste_level.ProcessorConfig(**WASTE_PROCESSOR),
    )
    points = sum(n for _, _, n, _ in WASTE_SUBSWEEPS)
    frames = []
    for surface in WASTE_SURFACES:
        z = noise(rng, (8, points), 30.0)
        if surface is not None:
            phase = np.linspace(0.3, 2.5, points)[None, :]
            jitter = rng.normal(0, 0.03, (8, points))
            z[:, surface:] += 600 * np.exp(1j * (phase[:, surface:] + jitter[:, surface:]))
        z = np.round(z)
        r = processor.process(make_result(z, metadata, TEMPERATURE))
        frames.append({
            "iq": iq_json(z), "level_m": r.level_m, "level_percent": r.level_percent,
            "phase_std": r.extra_result.phase_std.tolist(), "distance_m": r.extra_result.distance_m,
        })
    return {
        "subsweeps": WASTE_SUBSWEEPS, "processor": WASTE_PROCESSOR, "frames": frames,
        "preset": sensor_json(waste_configs.get_sensor_config()),
    }


def detector_config_json(config):
    """Returns the fields of a distance detector config."""
    return {
        "start_m": config.start_m, "end_m": config.end_m, "max_step_length": config.max_step_length,
        "max_profile": config.max_profile.value,
        "close_range_leakage_cancellation": config.close_range_leakage_cancellation,
        "signal_quality": config.signal_quality, "threshold_method": config.threshold_method.name,
        "peaksorting_method": config.peaksorting_method.name,
        "reflector_shape": config.reflector_shape.name,
        "num_frames_in_recorded_threshold": config.num_frames_in_recorded_threshold,
        "fixed_threshold_value": config.fixed_threshold_value,
        "fixed_strength_threshold_value": config.fixed_strength_threshold_value,
        "threshold_sensitivity": config.threshold_sensitivity, "update_rate": config.update_rate,
    }


TANK_CUSTOM = dict(
    start_m=0.2, end_m=4.0, max_step_length=6, max_profile=4, level_tracking_active=True,
    partial_tracking_range_m=0.8, threshold_method="FIXED", peaksorting_method="CLOSEST",
    reflector_shape="PLANAR", signal_quality=25.0, median_filter_length=3,
)
TANK_LEVELS = [-0.5, 0.0, 0.4, 1.7, 3.0, 3.9, 4.5]


def tank_app_config(fields):
    """Returns a tank level app config from JSON-friendly fields."""
    fields = dict(fields)
    if "threshold_method" in fields:
        fields["threshold_method"] = ThresholdMethod[fields["threshold_method"]]
    if "peaksorting_method" in fields:
        fields["peaksorting_method"] = PeakSortingMethod[fields["peaksorting_method"]]
    if "reflector_shape" in fields:
        fields["reflector_shape"] = ReflectorShape[fields["reflector_shape"]]
    if "max_profile" in fields:
        fields["max_profile"] = a121.Profile(fields["max_profile"])
    return tank_level.RefAppConfig(**fields)


# Tank processor scenarios: tank range, filter lengths, detector starts per frame, and per
# frame the first distance (None without one) and the near edge status.
TANK_SCENARIOS = [
    {
        "config": dict(tank_range_start_m=0.1, tank_range_end_m=2.0, median_filter_length=3, num_medians_to_average=2),
        "detector_start_m": 0.085,
        "frames": (
            [(1.2, False)] * 6 + [(1.25, False), (None, False), (1.3, False)] * 2
            + [(None, False)] * 6 + [(2.4, False)] * 6 + [(0.05, False)] * 6
            + [(None, True)] * 6 + [(0.12, True), (0.12, True), (0.5, False)] * 2
            + [(0.8, True), (None, True), (0.8, False)] * 2
        ),
    },
    {
        "config": dict(tank_range_start_m=0.03, tank_range_end_m=0.5, median_filter_length=2, num_medians_to_average=3),
        "detector_start_m": 0.015,
        "frames": [(0.2 + 0.01 * (i % 5), i % 7 == 0) for i in range(30)] + [(None, True)] * 6,
    },
]


def tank_golden():
    """Returns tank level config translations and processor runs."""
    configs = []
    presets = [
        ("default", tank_level.RefAppConfig()),
        ("small", tank_configs.get_small_config()),
        ("medium", tank_configs.get_medium_config()),
        ("large", tank_configs.get_large_config()),
    ]
    for name, app in presets:
        configs.append({"preset": name, "detector": detector_config_json(app.to_detector_config())})
    custom = tank_app_config(TANK_CUSTOM)
    configs.append({
        "config": TANK_CUSTOM, "detector": detector_config_json(custom.to_detector_config()),
        "tracking": [
            {"level": level, "detector": detector_config_json(custom.to_detector_level_tracking_config(level))}
            for level in TANK_LEVELS
        ],
    })

    scenarios = []
    for s in TANK_SCENARIOS:
        processor = TankProcessor(TankProcessorConfig(**s["config"]))
        frames = []
        for distance, near_edge in s["frames"]:
            result = types.SimpleNamespace(
                distances=[] if distance is None else [distance, distance + 0.3],
                near_edge_status=near_edge,
            )
            r = processor.process({1: result}, s["detector_start_m"])
            level = r.filtered_level
            frames.append({
                "distance": distance, "near_edge": near_edge, "peak_detected": r.peak_detected,
                "peak_status": None if r.peak_status is None else r.peak_status.name,
                "level": None if level is None or np.isnan(level) else float(level),
            })
        scenarios.append({"config": s["config"], "detector_start_m": s["detector_start_m"], "frames": frames})
    return {"configs": configs, "scenarios": scenarios}


def smart_presence_configs():
    """Returns the sensor configs and zones of the smart presence presets."""
    cases = []
    for name, getter in [
        ("short_range", smart_configs.get_short_range_config),
        ("medium_range", smart_configs.get_medium_range_config),
        ("long_range", smart_configs.get_long_range_config),
        ("ceiling", smart_configs.get_ceiling_config),
        ("low_power", smart_configs.get_low_power_config),
    ]:
        app = getter()
        cases.append({
            "preset": name,
            "nominal": sensor_json(app.nominal_config.to_sensor_config()),
            "nominal_zones": app.nominal_config.num_zones,
            "nominal_processor": presence_processor_json(app.nominal_config),
            "wake_up": sensor_json(app.wake_up_config.to_sensor_config()),
            "wake_up_zones": app.wake_up_config.num_zones,
            "num_zones_for_wake_up": app.wake_up_config.num_zones_for_wake_up,
            "wake_up_processor": presence_processor_json(app.wake_up_config),
        })
    return cases


SMART_NOMINAL = dict(
    start_m=0.3, end_m=2.0, frame_rate=5.0, sweeps_per_frame=16, automatic_subsweeps=True,
    signal_quality=20.0, inter_output_time_const=1.0, inter_frame_presence_timeout=1, num_zones=4,
)
SMART_WAKE_UP = dict(
    start_m=0.9, end_m=1.5, frame_rate=2.0, sweeps_per_frame=8, automatic_subsweeps=False,
    hwaas=16, intra_detection_threshold=1.5, num_zones=3, num_zones_for_wake_up=1,
)
# The person is in the range from this frame to the next.
SMART_PRESENCE_SPANS = [(10, 40), (60, 64)]
SMART_FRAMES = 80


class FakeClient:
    """A client that gives synthetic frames for the session it was set up with."""

    def __init__(self, rng):
        self.rng = rng
        self.config = None
        self.index = 0
        self.frames = []

    def setup_session(self, session_config):
        self.config = session_config.sensor_config
        self.metadata = metadata_for(self.config)
        return self.metadata

    def start_session(self):
        pass

    def stop_session(self):
        pass

    def detach_recorder(self):
        return None

    def get_next(self):
        config, f = self.config, self.index
        self.index += 1
        spf = config.sweeps_per_frame
        columns = []
        present = any(start <= f < end for start, end in SMART_PRESENCE_SPANS)
        for s in config.subsweeps:
            d = (s.start_point + np.arange(s.num_points) * s.step_length) * BASE_STEP_M
            fwhm = ENVELOPE_FWHM_M[s.profile]
            env = lambda c: np.exp(-4 * np.log(2) * ((d - c) / fwhm) ** 2)
            z = 400 * env(0.5)[None, :] * np.exp(0.7j) + noise(self.rng, (spf, s.num_points), 10.0)
            if present:
                center = 1.2 + 0.1 * np.sin(f / 3)
                phase = self.rng.uniform(-np.pi, np.pi, (spf, 1))
                z = z + 900 * env(center)[None, :] * np.exp(1j * phase)
            columns.append(z)
        z = np.round(np.concatenate(columns, axis=1))
        self.frames.append(z)
        return make_result(z, self.metadata, TEMPERATURE)


def smart_presence_golden(rng):
    """Runs the smart presence reference application with a fake client."""
    nominal = smart_ref_app.PresenceZoneConfig(**SMART_NOMINAL)
    wake_up = smart_ref_app.PresenceWakeUpConfig(**SMART_WAKE_UP)
    config = smart_ref_app.RefAppConfig(nominal_config=nominal, wake_up_config=wake_up, wake_up_mode=True)
    context = smart_ref_app.RefAppContext(
        nominal_detector_context=presence.DetectorContext(estimated_frame_rate=nominal.frame_rate),
        wake_up_detector_context=presence.DetectorContext(estimated_frame_rate=wake_up.frame_rate),
    )
    client = FakeClient(rng)
    app = smart_ref_app.RefApp(client=client, sensor_id=1, ref_app_config=config, ref_app_context=context)
    app.start()
    frames = []
    for _ in range(SMART_FRAMES):
        r = app.get_next()
        frames.append({
            "iq": iq_json(client.frames[-1]), "points": int(client.frames[-1].shape[1]),
            "used_config": r.used_config.name, "presence_detected": bool(r.presence_detected),
            "intra_score": float(r.intra_presence_score), "inter_score": float(r.inter_presence_score),
            "zone_limits": r.zone_limits.tolist(),
            "max_presence_zone": r.max_presence_zone,
            "total": r.total_zone_detections.tolist(), "inter": r.inter_zone_detections.tolist(),
            "max_inter_zone": r.max_inter_zone, "intra": r.intra_zone_detections.tolist(),
            "max_intra_zone": r.max_intra_zone,
            "wake_up_detections": r.wake_up_detections.tolist(), "switch_delay": bool(r.switch_delay),
        })
    return {
        "nominal": SMART_NOMINAL, "wake_up": SMART_WAKE_UP, "frames": frames,
        "configs": smart_presence_configs(),
    }


def generate():
    """Returns all golden data of this module."""
    rng = np.random.default_rng(97531)
    return {
        "presence": presence_configs(),
        "touchless_button": button_golden(rng),
        "waste_level": waste_golden(rng),
        "tank_level": tank_golden(),
        "smart_presence": smart_presence_golden(rng),
    }
