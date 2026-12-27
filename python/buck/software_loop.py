from dataclasses import dataclass, field

import numpy as np

from . import embedded
from .embedded import Fault, State
from .plant import Plant


@dataclass(frozen=True)
class Scenario:
    periods: int
    vin: list
    load: list
    enable: list = field(default_factory=lambda: [(0.0, True)])
    initial: tuple = (0.0, 0.0)
    comparator: bool = True
    noise: float = 0.0
    seed: int = 1
    sensor: object = None


@dataclass(frozen=True)
class StuckReading:
    start: int
    code: int

    def __call__(self, k, code):
        return self.code if k >= self.start else code


def quantize(p, value, gain, offset=0.0):
    full_scale = 2**p.adc_bits
    code = round((value * gain + offset) * full_scale / p.adc_vref)
    return min(max(code, 0), full_scale - 1)


def run(p, scenario, fixed_point=True, controller=None):
    plant = Plant(p, scenario.vin, scenario.load, scenario.initial, scenario.comparator)
    controller = controller or embedded.Controller(fixed_point)
    rng = np.random.default_rng(scenario.seed)
    applied = (0.0, False)
    rows = []
    for k in range(scenario.periods):
        vout, vin, il = plant.sample()
        if scenario.noise:
            vout += scenario.noise * rng.standard_normal()
        code = quantize(p, vout, p.vout_gain)
        if scenario.sensor:
            code = scenario.sensor(k, code)
        enable = plant.value(scenario.enable, k / p.fsw)[0]
        if not enable:
            plant.tripped = False
        compare, gates, state, fault = controller.step(
            code, quantize(p, vin, p.vin_gain), quantize(p, il, p.il_gain, p.il_offset),
            enable, plant.tripped)
        rows.append((code, applied[0], applied[1], state, fault))
        plant.period(*applied)
        applied = compare / p.pwm_ticks, gates
    code, duty, gates, state, fault = map(np.array, zip(*rows))
    return plant.waveforms() | dict(code=code, duty=duty, gates=gates, state=state,
                                    fault=fault, edges=plant.edges)


def first_fault(result):
    faulted = np.nonzero(result["state"] == State.FAULT)[0]
    return (int(faulted[0]), Fault(result["fault"][faulted[0]])) if len(faulted) else None


SETTLE = 400


def steady(p, vin, load, periods=300, position=0.05, **options):
    event = (SETTLE + position) / p.fsw

    def profile(rows):
        return [(0.0, *rows[0])] + [(event, *row) for row in rows[1:]]

    return Scenario(SETTLE + periods, profile([(v,) for v in vin]), profile(load),
                    initial=(0.0, p.vout_ref), **options)


def startup(p, vin, conductance, initial=0.0, periods=700, **options):
    return Scenario(periods, [(0.0, vin)], [(0.0, 0.0, conductance)],
                    initial=(0.0, initial), **options)


def fault_scenarios(p):
    rated, shorted = p.iout_max / p.vout_ref, 50.0
    constant = [(0.0, rated)]
    short = [(0.0, rated), (0.0, shorted)]
    nominal = [p.vin_nom]
    return {
        "Output short, comparator": (steady(p, [p.vin_max], short, 60), Fault.HARDWARE_TRIP),
        "Output short, software only": (
            steady(p, [p.vin_max], short, 60, comparator=False), Fault.OVERCURRENT),
        "Overload, 1 ohm": (steady(p, nominal, [(0.0, rated), (0.0, 1.0)], 60),
                            Fault.OVERCURRENT),
        "Start into a short": (Scenario(100, [(0.0, p.vin_nom)], [(0.0, 0.0, shorted)]),
                               Fault.OVERCURRENT),
        "Input drops to 8 V": (steady(p, [p.vin_nom, 8.0], constant, 60),
                               Fault.INPUT_UNDERVOLTAGE),
        "Input rises to 16 V": (steady(p, [p.vin_nom, 16.0], constant, 60),
                                Fault.INPUT_OVERVOLTAGE),
        "Output sensor reads 0 V": (
            steady(p, [p.vin_max], [(0.0, 0.02)], 60, sensor=StuckReading(SETTLE, 0)),
            Fault.OUTPUT_UNDERVOLTAGE),
        "Start with sensor at 0 V": (
            startup(p, p.vin_nom, rated, periods=200, sensor=StuckReading(0, 0)),
            Fault.OUTPUT_UNDERVOLTAGE),
    }
