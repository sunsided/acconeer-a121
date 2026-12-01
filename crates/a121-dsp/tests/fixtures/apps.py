"""Golden data of the phase tracking, breathing and vibration applications, from the Acconeer
Python Exploration Tool.

generate.py calls generate() and writes apps.json. The frames are synthetic: reflectors with
a known motion, static clutter and Gaussian noise.
"""

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import breathing, phase_tracking, vibration
from acconeer.exptool.a121.algo.breathing._ref_app import get_sensor_config as breathing_sensor_config

from detectors import BASE_STEP_M, TEMPERATURE, iq_json, make_result, metadata_for

PERCEIVED_WAVELENGTH = 299792458 / 60.5e9 / 2


def clean(values):
    """Returns a list of floats with NaN as None, which JSON can hold."""
    return [None if v is None or np.isnan(v) else float(v) for v in np.asarray(values, dtype=float)]


def complex_json(values):
    """Returns complex values as a flat list [re, im, ...] with NaN as None."""
    values = np.asarray(values)
    return clean(np.stack([values.real, values.imag], axis=-1).flatten())


def sensor_json(config):
    """Returns the compared fields of a sensor config."""
    return {
        "sweeps_per_frame": config.sweeps_per_frame,
        "sweep_rate": config.sweep_rate,
        "frame_rate": config.frame_rate,
        "continuous_sweep_mode": config.continuous_sweep_mode,
        "double_buffering": config.double_buffering,
        "inter_frame_idle_state": config.inter_frame_idle_state.name,
        "inter_sweep_idle_state": config.inter_sweep_idle_state.name,
        "subsweeps": [
            {
                "start_point": s.start_point, "num_points": s.num_points,
                "step_length": s.step_length, "profile": s.profile.value, "hwaas": s.hwaas,
                "receiver_gain": s.receiver_gain, "enable_loopback": s.enable_loopback,
                "phase_enhancement": s.phase_enhancement, "prf_hz": s.prf.frequency,
            }
            for s in config.subsweeps
        ],
    }


def noise(rng, shape, std):
    """Returns complex Gaussian noise."""
    return rng.normal(0, std, shape) + 1j * rng.normal(0, std, shape)


PT_POINTS, PT_SPF, PT_SWEEP_RATE, PT_THRESHOLD = 12, 5, 3.0, 300.0


def phase_tracking_golden(rng):
    """Runs the phase tracking processor: a moving reflector that vanishes, comes back, and
    then loses to a stronger reflector 0.14 m away."""
    config = a121.SensorConfig(
        start_point=100, num_points=PT_POINTS, step_length=8, profile=a121.Profile.PROFILE_3,
        sweeps_per_frame=PT_SPF, sweep_rate=PT_SWEEP_RATE, continuous_sweep_mode=True,
        double_buffering=True, inter_frame_idle_state=a121.IdleState.READY,
        inter_sweep_idle_state=a121.IdleState.READY,
    )
    processor = phase_tracking.Processor(
        sensor_config=config, metadata=metadata_for(config),
        processor_config=phase_tracking.ProcessorConfig(threshold=PT_THRESHOLD),
    )
    points = np.arange(PT_POINTS)[None, :]
    frames = []
    for f in range(28):
        t = (f * PT_SPF + np.arange(PT_SPF)[:, None]) / 50.0
        z = noise(rng, (PT_SPF, PT_POINTS), 5.0)
        if not 10 <= f < 13:
            phase = 2 * np.pi * 0.002 * np.sin(2 * np.pi * 0.7 * t) / PERCEIVED_WAVELENGTH
            z += 600 * np.exp(-((points - 2) ** 2)) * np.exp(1j * (0.4 + phase))
        if f >= 20:
            z += 1500 * np.exp(-((points - 9) ** 2)) * np.exp(1j * (2.0 + 3.0 * t))
        z = np.round(z)
        r = processor.process(make_result(z, metadata_for(config), TEMPERATURE))
        frames.append({
            "iq": iq_json(z),
            "lp_abs_sweep": r.lp_abs_sweep.tolist(),
            "angle_sweep": r.angle_sweep.tolist(),
            "rel_time_stamps": r.rel_time_stamps.tolist(),
            "distance_history": r.distance_history.tolist(),
            "peak_loc_m": r.peak_loc_m,
            "iq_history": complex_json(r.iq_history),
        })
    return {
        "points": PT_POINTS, "start_point": 100, "step_length": 8, "sweep_rate": PT_SWEEP_RATE,
        "threshold": PT_THRESHOLD, "frames": frames,
        "sensor_config": sensor_json(phase_tracking._processor.get_sensor_config()),
    }


BR_POINTS, BR_SPF, BR_FRAME_RATE, BR_FRAMES = 6, 8, 10.0, 160
BR_BREATHING = dict(lowest_breathing_rate=6.0, highest_breathing_rate=60.0, time_series_length_s=8.0)
# Breathing rate of the synthetic person, in breaths per minute.
BR_RATE = 15.0


def breathing_processor_config(use_presence):
    """Returns a breathing processor config with a short time series."""
    config = breathing.ProcessorConfig()
    config.num_distances_to_analyze = 3
    config.distance_determination_duration = 2.0
    config.use_presence_processor = use_presence
    config.breathing_config = breathing.BreathingProcessorConfig(**BR_BREATHING)
    config.presence_config = breathing._processor.get_presence_config()
    return config


def breathing_frame(f, rng):
    """Returns a frame: noise, then a breathing person at point 2, then fast motion."""
    points = np.arange(BR_POINTS)[None, :]
    z = noise(rng, (BR_SPF, BR_POINTS), 10.0) + 200 * np.exp(-((points - 4) ** 2) / 0.5)
    if 10 <= f < 150:
        d = 0.004 * np.sin(2 * np.pi * BR_RATE / 60 * f / BR_FRAME_RATE)
        phase = 2 * np.pi * d / PERCEIVED_WAVELENGTH
        z += 600 * np.exp(-((points - 2) ** 2) / 0.8) * np.exp(1j * (1.0 + phase))
    if f >= 150:
        phase = rng.uniform(-np.pi, np.pi, (BR_SPF, 1))
        z += 2000 * np.exp(-((points - 2) ** 2) / 0.8) * np.exp(1j * phase)
    return np.round(z)


def breathing_json(result):
    """Returns the visible values of a breathing processor result."""
    out = {
        "app_state": result.app_state.name,
        "distances": list(result.distances_being_analyzed) if result.distances_being_analyzed else None,
        "intra_score": float(result.presence_result.intra_presence_score),
        "inter_score": float(result.presence_result.inter_presence_score),
        "detected": bool(result.presence_result.presence_detected),
        "breathing_rate": None,
    }
    if result.breathing_result is not None:
        out["breathing_rate"] = result.breathing_result.breathing_rate
    return out


def breathing_golden(rng):
    """Runs the breathing processor with and without the presence distance."""
    config = a121.SensorConfig(
        start_point=200, num_points=BR_POINTS, step_length=24, profile=a121.Profile.PROFILE_3,
        sweeps_per_frame=BR_SPF, frame_rate=BR_FRAME_RATE,
    )
    metadata = metadata_for(config)
    with_presence = breathing.Processor(
        sensor_config=config, processor_config=breathing_processor_config(True), metadata=metadata,
    )
    all_points = breathing.Processor(
        sensor_config=config, processor_config=breathing_processor_config(False), metadata=metadata,
    )
    frames = []
    for f in range(BR_FRAMES):
        z = breathing_frame(f, rng)
        result = make_result(z, metadata, TEMPERATURE)
        r = with_presence.process(result)
        r_all = all_points.process(result)
        frame = {"iq": iq_json(z), "presence": breathing_json(r), "all_points": breathing_json(r_all)}
        extra = r.breathing_result.extra_result if r.breathing_result is not None else None
        if extra is not None and f % 20 == 0:
            frame["psd"] = extra.psd.tolist()
            frame["breathing_motion"] = extra.breathing_motion.tolist()
        if extra is not None and f == 149:
            frame["breathing_rate_history"] = clean(extra.breathing_rate_history)
            frame["all_breathing_rate_history"] = clean(extra.all_breathing_rate_history)
        frames.append(frame)
    return {
        "points": BR_POINTS, "start_point": 200, "step_length": 24, "frame_rate": BR_FRAME_RATE,
        "breathing": BR_BREATHING, "frequencies": with_presence.breathing_processor.frequencies.tolist(),
        "frames": frames, "configs": breathing_configs(),
    }


BREATHING_APP_CONFIGS = [
    dict(),
    dict(start_m=0.25, end_m=2.0, profile=1, hwaas=8),
    dict(start_m=0.7, end_m=0.9, profile=2, sweeps_per_frame=32, frame_rate=10.0),
    dict(start_m=1.0, end_m=3.5, profile=5),
    dict(start_m=0.33, end_m=1.21, profile=4),
]


def breathing_configs():
    """Returns the sensor config of the breathing application for several app configs."""
    cases = []
    for fields in BREATHING_APP_CONFIGS:
        app = breathing.RefAppConfig(**fields)
        cases.append({"config": fields, "sensor": sensor_json(breathing_sensor_config(app))})
    for name, app in [("sitting", breathing.get_sitting_config()), ("infant", breathing.get_infant_config())]:
        cases.append({
            "preset": name, "intra_detection_threshold": app.presence_config.intra_detection_threshold,
            "sensor": sensor_json(breathing_sensor_config(app)),
        })
    return cases


VIBRATION_APP_CONFIGS = [
    dict(),
    dict(measured_point=300, profile=5, hwaas=40, sweep_rate=500, sweeps_per_frame=64),
    dict(measured_point=60, profile=1, low_frequency_enhancement=True),
    dict(measured_point=2000, profile=4, continuous_sweep_mode=False, double_buffering=False),
]


def vibration_configs():
    """Returns the sensor config of the vibration application for several app configs."""
    cases = []
    for fields in VIBRATION_APP_CONFIGS:
        sensor = vibration.ExampleApp._get_sensor_config(vibration.ExampleAppConfig(**fields))
        cases.append({"config": fields, "sensor": sensor_json(sensor)})
    for name, app in [("low_frequency", vibration.get_low_frequency_config()),
                      ("high_frequency", vibration.get_high_frequency_config())]:
        sensor = vibration.ExampleApp._get_sensor_config(app)
        cases.append({"preset": name, "lp_coeff": app.lp_coeff, "sensor": sensor_json(sensor)})
    return cases


def vibration_json(r):
    """Returns the visible values of a vibration processor result."""
    extra = r.extra_result
    return {
        "max_sweep_amplitude": r.max_sweep_amplitude,
        "lp_displacements": None if r.lp_displacements is None else r.lp_displacements.tolist(),
        "peak_displacements": r.peak_displacements.tolist(),
        "peak_frequencies": r.peak_frequencies.tolist(),
        "time_series_std": r.time_series_std,
        "zm_time_series": None if extra.zm_time_series is None else extra.zm_time_series.tolist(),
        "threshold": None if extra.lp_displacements_threshold is None
        else extra.lp_displacements_threshold.tolist(),
    }


VIBRATION_SCENARIOS = [
    {
        # Continuous sweep mode: the frames add to one time series. Double-buffering outliers
        # in some sweeps. Frame 6 is too weak and resets the low-pass filter.
        "name": "continuous",
        "sensor": dict(spf=32, sweep_rate=1000.0, continuous=True, lfe=False),
        "tones_hz": (37.0, 90.0),
        "processor": dict(time_series_length=128, lp_coeff=0.8, threshold_margin=5.0),
        "frames": 10,
        "weak_frames": [6],
    },
    {
        # Frame mode with a loopback subsweep that carries a phase drift.
        "name": "frame_lfe",
        "sensor": dict(spf=128, sweep_rate=2000.0, continuous=False, lfe=True),
        "tones_hz": (300.0, 700.0),
        "processor": dict(
            time_series_length=128, lp_coeff=0.5, low_frequency_enhancement=True,
            reported_displacement_mode=vibration.ReportedDisplacement.PEAK2PEAK,
        ),
        "frames": 4,
        "weak_frames": [],
    },
]


def vibration_sensor_config(s):
    """Returns the sensor config of a vibration scenario."""
    measure = a121.SubsweepConfig(start_point=80, num_points=1, profile=a121.Profile.PROFILE_3)
    subsweeps = [measure]
    if s["lfe"]:
        loopback = a121.SubsweepConfig(
            start_point=0, num_points=1, profile=a121.Profile.PROFILE_5, enable_loopback=True,
        )
        subsweeps = [loopback, measure]
    return a121.SensorConfig(
        subsweeps=subsweeps, sweeps_per_frame=s["spf"], sweep_rate=s["sweep_rate"],
        continuous_sweep_mode=s["continuous"], double_buffering=s["continuous"],
        inter_frame_idle_state=a121.IdleState.READY, inter_sweep_idle_state=a121.IdleState.READY,
    )


def vibration_frame(scenario, f, weak, rng):
    """Returns a frame of a point that vibrates with two tones."""
    s, (f1, f2) = scenario["sensor"], scenario["tones_hz"]
    spf, rate = s["spf"], s["sweep_rate"]
    t = (f * spf + np.arange(spf)) / rate
    d = 150e-6 * np.sin(2 * np.pi * f1 * t) + 40e-6 * np.sin(2 * np.pi * f2 * t + 0.3)
    drift = 0.8 * t if s["lfe"] else 0.0
    amplitude = 50.0 if weak else 1200.0
    z = amplitude * np.exp(1j * (0.5 + 2 * np.pi * d / PERCEIVED_WAVELENGTH + drift))
    z += noise(rng, spf, 4.0)
    if s["continuous"] and not weak:
        for sweep in rng.choice(np.arange(3, spf - 3), 2, replace=False):
            z[sweep] *= 1.6 * np.exp(0.7j)
    columns = [z]
    if s["lfe"]:
        columns = [3000 * np.exp(1j * (0.2 + drift)) + noise(rng, spf, 4.0), z]
    return np.round(np.stack(columns, axis=1))


def vibration_golden(rng):
    """Runs the vibration processor on the scenarios."""
    out = {"configs": vibration_configs(), "scenarios": []}
    for s in VIBRATION_SCENARIOS:
        config = vibration_sensor_config(s["sensor"])
        metadata = metadata_for(config)
        processor = vibration.Processor(
            sensor_config=config, metadata=metadata,
            processor_config=vibration.ProcessorConfig(**s["processor"]),
        )
        processor_fields = dict(s["processor"])
        if "reported_displacement_mode" in processor_fields:
            processor_fields["reported_displacement_mode"] = "peak2peak"
        frames = []
        for f in range(s["frames"]):
            z = vibration_frame(s, f, f in s["weak_frames"], rng)
            r = processor.process(make_result(z, metadata, TEMPERATURE))
            frames.append({"iq": iq_json(z), **vibration_json(r)})
        out["scenarios"].append({
            "name": s["name"], "sensor": s["sensor"], "processor": processor_fields,
            "frequencies": processor.freq.tolist(), "frames": frames,
        })
    return out


def generate():
    """Returns all application golden data."""
    rng = np.random.default_rng(2468)
    return {
        "phase_tracking": phase_tracking_golden(rng),
        "breathing": breathing_golden(rng),
        "vibration": vibration_golden(rng),
    }
