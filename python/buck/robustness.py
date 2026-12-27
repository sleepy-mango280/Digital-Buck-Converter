from types import SimpleNamespace

import numpy as np
from scipy.stats import beta

from . import closed_loop
from . import compensator as co

VARIED = ("l_out", "c_out", "r_esr", "r_dcr", "r_on")


def samples(p, count, seed=1):
    rng = np.random.default_rng(seed)
    units = []
    for _ in range(count):
        values = {n: getattr(p, n) * (1 + getattr(p, f"tol_{n}") * rng.uniform(-1, 1))
                  for n in VARIED}
        units.append(SimpleNamespace(
            plant=SimpleNamespace(**(vars(p) | values)), values=values,
            vin=rng.uniform(p.vin_min, p.vin_max), iload=rng.uniform(p.load_min, p.iout_max),
            position=rng.uniform(), rising=bool(rng.integers(2))))
    return units


def loop(plant, b, a, z):
    trace = np.trace(plant.phi)
    first = plant.c @ plant.gamma
    second = plant.c @ (plant.phi - trace * np.eye(2)) @ plant.gamma
    transfer = (first * z + second) / (z * z - trace * z + np.linalg.det(plant.phi)) / z
    return transfer * co.digital_response(b, a, z)


def margins(p, unit, b, a, freq, z):
    plant = co.sampled_plant(unit.plant, unit.vin, unit.iload)
    return co.margins(freq, loop(plant, b, a, z))


def load_step(p, unit, b, a):
    loads = (p.i_low, p.i_high) if unit.rising else (p.i_high, p.i_low)
    metrics = closed_loop.load_step(unit.plant, b, a, unit.vin, unit.position, *loads,
                                    settle_periods=10, periods=60)[-1]
    return metrics["deviation"], metrics["rebound"], metrics["settling_time"]


def calibrated(p, values):
    plant = SimpleNamespace(**(vars(p) | values))
    ratio = np.sqrt(p.l_out * p.c_out / (plant.l_out * plant.c_out))
    return co.design(plant, f_zero=p.f_zero * ratio)


def yield_interval(passed, count, confidence=0.95):
    tail = (1 - confidence) / 2
    low = beta.ppf(tail, passed, count - passed + 1) if passed else 0.0
    high = beta.ppf(1 - tail, passed + 1, count - passed) if passed < count else 1.0
    return passed / count, low, high
