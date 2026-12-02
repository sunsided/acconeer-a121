"""Golden data of the distance and speed detectors, from the Acconeer Python Exploration Tool.

generate.py calls generate() and writes detectors.json. The frames are synthetic: a direct
leakage at 0 m, a loopback, static reflectors and Gaussian noise.
"""

import itertools

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121._core.entities.containers import ResultContext
from acconeer.exptool.a121.algo import ENVELOPE_FWHM_M, PeakSortingMethod, ReflectorShape
from acconeer.exptool.a121.algo import speed
from acconeer.exptool.a121.algo.distance import _context, _detector, _translation
from acconeer.exptool.a121.algo.distance._aggregator import Aggregator, AggregatorConfig
from acconeer.exptool.a121.algo.distance._processors import ThresholdMethod

SENSOR_ID = 1
BASE_STEP_M = 0.0025
TEMPERATURE = 30
# Temperatures of the measurement frames; they differ from the calibration to test the
# temperature compensation of the recorded threshold.
MEASUREMENT_TEMPERATURES = [30, 41]
RECORDED_FRAMES = 3
NOISE_STD = 8.0

THRESHOLDS = {
    "cfar": ThresholdMethod.CFAR,
    "fixed_amplitude": ThresholdMethod.FIXED,
    "fixed_strength": ThresholdMethod.FIXED_STRENGTH,
    "recorded": ThresholdMethod.RECORDED,
}
SORT_METHODS = {"closest": PeakSortingMethod.CLOSEST, "strongest": PeakSortingMethod.STRONGEST}
SHAPES = {"generic": ReflectorShape.GENERIC, "planar": ReflectorShape.PLANAR}

# Detector scenarios: config fields and the reflectors (distance in m, amplitude).
SCENARIOS = [
    {
        "config": dict(start_m=0.25, end_m=3.0),
        "targets": [(0.8, 900.0), (1.9, 400.0), (2.0, 300.0)],
    },
    {
        "config": dict(
            start_m=0.03, end_m=0.6, close_range_leakage_cancellation=True,
            threshold_method="fixed_strength", fixed_strength_threshold_value=-20.0,
            peaksorting_method="closest", num_frames_in_recorded_threshold=RECORDED_FRAMES,
        ),
        "targets": [(0.07, 1500.0), (0.4, 800.0)],
    },
    {
        "config": dict(
            start_m=0.3, end_m=1.5, max_profile=3, threshold_method="recorded",
            reflector_shape="planar", threshold_sensitivity=0.7,
            num_frames_in_recorded_threshold=RECORDED_FRAMES,
        ),
        "targets": [(0.9, 700.0)],
    },
    {
        "config": dict(
            start_m=0.2, end_m=1.0, max_step_length=2, threshold_method="fixed_amplitude",
            fixed_threshold_value=150.0, peaksorting_method="closest",
        ),
        "targets": [(0.35, 600.0), (0.7, 900.0)],
    },
]

# Translation-only configs: (start_m, end_m, max_profile, threshold, close_range, max_step).
TRANSLATION_STARTS = [0.0, 0.05, 0.13, 0.3, 0.7, 1.5]
TRANSLATION_ENDS = [0.1, 0.5, 1.2, 4.0, 12.0, 20.0]


def detector_config(fields):
    """Returns a DetectorConfig from JSON-friendly fields."""
    fields = dict(fields)
    if "threshold_method" in fields:
        fields["threshold_method"] = THRESHOLDS[fields["threshold_method"]]
    if "peaksorting_method" in fields:
        fields["peaksorting_method"] = SORT_METHODS[fields["peaksorting_method"]]
    if "reflector_shape" in fields:
        fields["reflector_shape"] = SHAPES[fields["reflector_shape"]]
    if "max_profile" in fields:
        fields["max_profile"] = a121.Profile(fields["max_profile"])
    return _detector.DetectorConfig(**fields)


def session_json(session):
    """Returns the groups of a session as lists of sensor configs."""
    groups = []
    for group in session.groups:
        config = group[SENSOR_ID]
        groups.append({
            "sweeps_per_frame": config.sweeps_per_frame,
            "subsweeps": [
                {
                    "start_point": s.start_point, "num_points": s.num_points,
                    "step_length": s.step_length, "profile": s.profile.value, "hwaas": s.hwaas,
                    "receiver_gain": s.receiver_gain, "enable_tx": s.enable_tx,
                    "enable_loopback": s.enable_loopback,
                    "phase_enhancement": s.phase_enhancement,
                    "iq_imbalance_compensation": s.iq_imbalance_compensation,
                    "prf_hz": s.prf.frequency,
                }
                for s in config.subsweeps
            ],
        })
    return {"groups": groups, "update_rate": session.update_rate}


def specs_json(specs):
    """Returns processor specs as JSON."""
    inverse = {v: k for k, v in THRESHOLDS.items()}
    return [
        {
            "group_index": spec.group_index,
            "subsweep_indexes": list(spec.subsweep_indexes),
            "threshold_method": inverse[spec.processor_config.threshold_method],
            "close_range": spec.processor_config.measurement_type.name == "CLOSE_RANGE",
        }
        for spec in specs
    ]


def translation_cases():
    """Returns the session config and specs for a grid of detector configs."""
    cases = []
    combos = itertools.product(TRANSLATION_STARTS, TRANSLATION_ENDS)
    variants = itertools.cycle([
        dict(),
        dict(max_profile=2, threshold_method="fixed_amplitude"),
        dict(close_range_leakage_cancellation=True, max_step_length=3),
        dict(max_profile=4, threshold_method="recorded", signal_quality=30.0),
        dict(max_profile=1, reflector_shape="planar", max_step_length=48),
        dict(max_profile=3, close_range_leakage_cancellation=True, signal_quality=-5.0),
    ])
    for (start, end), variant in zip(combos, variants):
        if end < start:
            continue
        fields = dict(start_m=start, end_m=end, **variant)
        config = detector_config(fields)
        session = _translation.detector_config_to_session_config(config, [SENSOR_ID])
        num_far = _translation.get_num_far_subsweeps(session, config)
        specs = _translation.detector_config_to_processor_specs(config, [SENSOR_ID], num_far)
        cases.append({"config": fields, "session": session_json(session), "specs": specs_json(specs)})
    return cases


def metadata_for(config):
    """Returns the metadata that a sensor config gives."""
    lengths = [s.num_points for s in config.subsweeps]
    offsets = np.cumsum([0] + lengths[:-1])
    sweep = sum(lengths)
    return a121.Metadata(
        frame_data_length=sweep * config.sweeps_per_frame, sweep_data_length=sweep,
        subsweep_data_offset=np.array(offsets), subsweep_data_length=np.array(lengths),
        calibration_temperature=25, tick_period=0, base_step_length_m=BASE_STEP_M,
        max_sweep_rate=1000.0, high_speed_mode=False,
    )


def make_result(z, metadata, temperature):
    """Wraps a complex frame into a Result."""
    frame = np.empty(z.shape, dtype=[("real", "i2"), ("imag", "i2")])
    frame["real"], frame["imag"] = z.real, z.imag
    return a121.Result(
        data_saturated=False, frame_delayed=False, calibration_needed=False,
        temperature=temperature, tick=0, frame=frame,
        context=ResultContext(metadata=metadata, ticks_per_second=1000),
    )


def envelope(distance_m, center_m, profile):
    """Returns a Gaussian pulse envelope with the FWHM of the profile."""
    fwhm = ENVELOPE_FWHM_M[profile]
    return np.exp(-4 * np.log(2) * ((distance_m - center_m) / fwhm) ** 2)


def make_frame(config, targets, rng):
    """Returns a synthetic frame (sweeps x points) for a sensor config."""
    spf = config.sweeps_per_frame
    jitter = rng.normal(0, 0.03, (spf, 1))
    columns = []
    for s in config.subsweeps:
        if s.enable_loopback:
            column = 2500 * np.exp(1j * (0.3 + jitter)) * np.ones((spf, s.num_points))
        else:
            d = (s.start_point + np.arange(s.num_points) * s.step_length) * BASE_STEP_M
            column = np.zeros((spf, s.num_points), dtype=complex)
            if s.enable_tx:
                column += 4000 * envelope(d, 0.0, s.profile) * np.exp(1j * (1.0 + jitter))
                for distance, amplitude in targets:
                    column += amplitude * envelope(d, distance, s.profile) * np.exp(1j * 7 * distance)
        noise = rng.normal(0, NOISE_STD, column.shape) + 1j * rng.normal(0, NOISE_STD, column.shape)
        columns.append(column + noise)
    return np.round(np.concatenate(columns, axis=1))


def make_offset_frame(rng):
    """Returns a loopback frame of the offset calibration with its peak near 0.02 m."""
    d = (-30 + np.arange(50)) * BASE_STEP_M
    z = 3000 * envelope(d, 0.021, a121.Profile.PROFILE_1) * np.exp(0.5j)
    noise = rng.normal(0, NOISE_STD, 50) + 1j * rng.normal(0, NOISE_STD, 50)
    return np.round(z + noise)[None, :]


def iq_json(z):
    """Returns a frame as a flat list [re, im, re, im, ...]."""
    return np.stack([z.real, z.imag], axis=-1).astype(int).flatten().tolist()


def measure(session, targets, rng, temperature):
    """Returns one extended result of a session and the frames as JSON."""
    results, frames = [], []
    for group in session.groups:
        config = group[SENSOR_ID]
        z = make_frame(config, targets, rng)
        results.append({SENSOR_ID: make_result(z, metadata_for(config), temperature)})
        frames.append({"iq": iq_json(z), "temperature": temperature})
    return results, frames


def processor_json(result):
    """Returns the visible values of a distance processor result."""
    extra = result.extra_result
    return {
        "abs_sweep": extra.abs_sweep.tolist(),
        "threshold": [None if np.isnan(v) else v for v in extra.used_threshold.tolist()],
        "distances": list(result.estimated_distances),
        "strengths": list(result.estimated_strengths),
        "near_edge": bool(result.near_edge_status),
    }


def scenario(case, rng):
    """Runs the calibrations and measurements of one detector scenario."""
    config = detector_config(case["config"])
    targets = case["targets"]
    session = _translation.detector_config_to_session_config(config, [SENSOR_ID])
    num_far = _translation.get_num_far_subsweeps(session, config)
    specs = _translation.detector_config_to_processor_specs(config, [SENSOR_ID], num_far)
    metadata = [{SENSOR_ID: metadata_for(g[SENSOR_ID])} for g in session.groups]
    out = {"config": case["config"]}

    offset_config = _context.get_calibrate_offset_sensor_config()
    offset_z = make_offset_frame(rng)
    offset_result = make_result(offset_z, metadata_for(offset_config), TEMPERATURE)
    context = _context.DetectorContext(sensor_ids=[SENSOR_ID])
    context.offset_calibration = _context.OffsetCalibration(results=[{SENSOR_ID: offset_result}])
    out["offset_iq"] = iq_json(offset_z)

    noise_session = _context.get_calibrate_noise_session_config(session, [SENSOR_ID])
    noise_results, out["noise_frames"] = measure(noise_session, [], rng, TEMPERATURE)
    context.noise_calibration = _context.NoiseCalibration(results=noise_results)

    if _detector.Detector._has_close_range_measurement(config):
        results, out["close_range_frames"] = measure(session, [], rng, TEMPERATURE)
        context.close_range_calibration = _context.CloseRangeCalibration(
            extended_metadata=metadata, results=results, sensor_calibrations={},
        )

    if _detector.Detector._has_close_range_measurement(config) or _detector.Detector._has_recorded_threshold_mode(config, [SENSOR_ID]):
        recorded = [measure(session, [], rng, TEMPERATURE) for _ in range(RECORDED_FRAMES)]
        out["recorded_frames"] = [frames for _, frames in recorded]
        context.recorded_threshold_calibration = _context.RecordedThresholdCalibration(
            extended_metadata=metadata, results=[results for results, _ in recorded],
        )

    detector = object.__new__(_detector.Detector)
    detector.context = context
    detector.processor_specs = specs
    detector.session_config = session
    specs_with_context = detector._add_context_to_processor_spec()[SENSOR_ID]
    out["context"] = context_json(specs_with_context, context, specs, session)

    aggregator = Aggregator(
        session_config=session, extended_metadata=metadata,
        config=AggregatorConfig(peak_sorting_method=config.peaksorting_method),
        specs=specs_with_context, sensor_id=SENSOR_ID,
    )
    out["measurements"] = []
    for temperature in MEASUREMENT_TEMPERATURES:
        results, frames = measure(session, targets, rng, temperature)
        r = aggregator.process(results)
        out["measurements"].append({
            "frames": frames,
            "distances": r.estimated_distances.tolist(),
            "strengths": r.estimated_strengths.tolist(),
            "near_edge": bool(r.near_edge_status),
            "processors": [processor_json(p) for p in r.processor_results],
        })
    return out


def context_json(specs, context, raw_specs, session):
    """Returns the calibration values that the Rust context holds."""
    first = specs[0].processor_context
    out = {
        "loopback_peak_location_m": context.offset_calibration.loopback_peak_location_m(SENSOR_ID),
        "bg_noise_std": [list(map(float, s.processor_context.bg_noise_std)) for s in specs],
    }
    if first.direct_leakage is not None:
        out["direct_leakage"] = np.stack(
            [first.direct_leakage.real, first.direct_leakage.imag], axis=-1
        ).flatten().tolist()
        out["phase_jitter_comp_ref"] = np.asarray(first.phase_jitter_comp_ref).flatten().tolist()
    if first.recorded_threshold_mean_sweep is not None:
        out["recorded_threshold_mean_sweep"] = [
            s.processor_context.recorded_threshold_mean_sweep.tolist() for s in specs
        ]
        out["recorded_threshold_noise_std"] = [
            list(map(float, s.processor_context.recorded_threshold_noise_std)) for s in specs
        ]
        out["reference_temperature"] = int(first.reference_temperature)
    return out


SPEED_SPF, SPEED_POINTS, SPEED_SWEEP_RATE = 64, 3, 2000.0


SPEED_CONFIGS = [
    dict(),
    dict(start_point=300, num_points=3, max_speed=5.0, num_bins=32),
    dict(start_point=400, profile=5, sweep_rate=3000, frame_rate=10.0, threshold=20.0, max_speed=3.0),
    dict(start_point=120, num_points=2, step_length=24, hwaas=40, max_speed=2.0),
]


def speed_configs():
    """Returns the sensor config of the speed detector for several detector configs."""
    cases = []
    for fields in SPEED_CONFIGS:
        config = speed.DetectorConfig(**fields)
        sensor = speed._detector.Detector._get_sensor_config(config)
        s = sensor.subsweep
        cases.append({
            "config": fields,
            "sweeps_per_frame": sensor.sweeps_per_frame, "sweep_rate": sensor.sweep_rate,
            "start_point": s.start_point, "num_points": s.num_points,
            "step_length": s.step_length, "profile": s.profile.value, "hwaas": s.hwaas,
            "prf_hz": s.prf.frequency,
        })
    return cases


def speed_golden(rng):
    """Runs the speed processor on frames with a moving reflector at each point."""
    config = a121.SensorConfig(
        start_point=200, num_points=SPEED_POINTS, step_length=48, profile=a121.Profile.PROFILE_4,
        sweeps_per_frame=SPEED_SPF, sweep_rate=SPEED_SWEEP_RATE, continuous_sweep_mode=False,
    )
    processor = speed._processors.Processor(
        sensor_config=config, metadata=metadata_for(config),
        processor_config=speed._processors.ProcessorConfig(threshold=10.0, num_segments=4),
    )
    out = {"spf": SPEED_SPF, "points": SPEED_POINTS, "sweep_rate": SPEED_SWEEP_RATE,
           "threshold": 10.0, "num_segments": 4, "frames": [], "configs": speed_configs()}
    speeds = [(1.2, -0.7, 0.0), (-2.3, 0.4, 3.1), (0.0, 0.0, 0.0)]
    for frame_speeds in speeds:
        sweeps = np.arange(SPEED_SPF)[:, None]
        v = np.array(frame_speeds)[None, :]
        phase = 4 * np.pi * v * sweeps / SPEED_SWEEP_RATE / (299792458 / 60.5e9)
        amplitude = np.where(v != 0, 500.0, 0.0)
        noise = rng.normal(0, 20, (SPEED_SPF, SPEED_POINTS)) + 1j * rng.normal(0, 20, (SPEED_SPF, SPEED_POINTS))
        z = np.round(300 + amplitude * np.exp(1j * phase) + noise)
        r = processor.process(make_result(z, metadata_for(config), TEMPERATURE))
        out["frames"].append({
            "iq": iq_json(z),
            "speed_per_depth": r.speed_per_depth.tolist(),
            "max_speed": float(r.max_speed),
            "psd": r.extra_result.psd.flatten().tolist(),
            "velocities": r.extra_result.velocities.tolist(),
            "thresholds": r.extra_result.actual_thresholds.tolist(),
        })
    return out


def generate():
    """Returns all detector golden data."""
    rng = np.random.default_rng(4321)
    return {
        "translation": translation_cases(),
        "scenarios": [scenario(case, rng) for case in SCENARIOS],
        "speed": speed_golden(rng),
    }
