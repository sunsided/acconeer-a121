"""Golden data of the compensation techniques, from the Acconeer Python Exploration Tool.

generate.py calls generate() and writes compensation.json. The data is synthetic: a
direct leakage frame with its loopback phases, a later frame with the same leakage under
other loopback phases plus a reflector, a loopback point per sweep for the low frequency
enhancement of the vibration processor, and an offset calibration loopback frame.
"""

import numpy as np
from acconeer.exptool import a121
from acconeer.exptool.a121.algo import (
    calculate_loopback_peak_location,
    get_distance_offset,
    get_temperature_adjustment_factors,
)
from acconeer.exptool.a121.algo.distance._processors import Processor, ProcessorContext

from detectors import iq_json, make_offset_frame, make_result, metadata_for

SWEEPS, POINTS = 4, 10
PROFILES = list(a121.Profile)


def cjson(z):
    """Returns a complex array as a flat list [re, im, re, im, ...] of floats."""
    z = np.asarray(z).flatten()
    return np.stack([z.real, z.imag], axis=-1).flatten().tolist()


def temperature():
    """Temperature adjustment factors over a grid of temperatures and all profiles."""
    cases = []
    for profile in PROFILES:
        for reference, current in [(25, 25), (25, -40), (25, 85), (-10, 60), (40, 0)]:
            signal, deviation = get_temperature_adjustment_factors(reference, current, profile)
            cases.append({
                "profile": profile.value, "reference": reference, "current": current,
                "signal": float(signal), "deviation": float(deviation),
            })
    return cases


def offsets():
    """Distance offsets over peak locations, profiles and temperature bands."""
    cases = []
    for profile in PROFILES:
        for location in [None, 0.0, 0.021]:
            for temp in [None, -40, -25, 0, 44, 45, 79, 80, 100]:
                cases.append({
                    "profile": profile.value, "location": location, "temperature": temp,
                    "offset": float(get_distance_offset(location, profile, temp)),
                })
    return cases


def loopback_peak(rng):
    """Loopback peak location of an offset calibration frame."""
    z = make_offset_frame(rng)
    config = a121.SensorConfig(
        start_point=-30, num_points=50, step_length=1, profile=a121.Profile.PROFILE_1,
        hwaas=64, sweeps_per_frame=1, enable_loopback=True, phase_enhancement=True,
    )
    result = make_result(z, metadata_for(config), 25)
    return {"iq": iq_json(z), "location": float(calculate_loopback_peak_location(result, config))}


def leakage(rng):
    """Phase jitter compensation of the distance processor on a recorded leakage."""
    leak = rng.normal(0, 300, (SWEEPS, POINTS)) + 1j * rng.normal(0, 300, (SWEEPS, POINTS))
    reference = rng.uniform(-np.pi, np.pi, (SWEEPS, 1))
    angles = rng.uniform(-np.pi, np.pi, (SWEEPS, 1))
    target = 50 * np.exp(-((np.arange(POINTS) - 6) ** 2) / 2.0) * np.exp(0.7j)
    frame = leak * np.exp(1j * (angles - reference)) + target[None, :]
    context = ProcessorContext(direct_leakage=leak, phase_jitter_comp_ref=reference)
    compensated = Processor._apply_phase_jitter_compensation(context, frame, angles)
    return {
        "sweeps": SWEEPS, "leakage": cjson(leak), "reference": reference.flatten().tolist(),
        "angles": angles.flatten().tolist(), "frame": cjson(frame),
        "compensated": cjson(compensated),
    }


def loopback_alignment(rng):
    """Loopback phase correction of the vibration processor's low frequency enhancement."""
    shape = (SWEEPS * 4, 1)
    measured = rng.normal(0, 500, shape) + 1j * rng.normal(0, 500, shape)
    loopback = rng.normal(0, 500, shape) + 1j * rng.normal(0, 500, shape)
    # Line of acconeer.exptool.a121.algo.vibration._processor.Processor.process.
    aligned = measured * np.exp(-1j * np.angle(loopback))
    return {"measured": cjson(measured), "loopback": cjson(loopback), "aligned": cjson(aligned)}


def generate():
    rng = np.random.default_rng(2026_12_02)
    return {
        "temperature": temperature(),
        "offsets": offsets(),
        "loopback_peak": loopback_peak(rng),
        "leakage": leakage(rng),
        "alignment": loopback_alignment(rng),
    }
