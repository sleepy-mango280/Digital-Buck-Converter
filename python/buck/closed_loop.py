import numpy as np

from .compensator import DifferenceEquation
from .power_stage import operating_point
from .spice import period_average
from .switching import simulate


def controller(p, b, a, duty0):
    return DifferenceEquation(b, a, p.vout_ref, duty0, p.duty_min, p.duty_max)


def load_step(p, b, a, vin, *args, **kwargs):
    return load_step_with(p, lambda op: controller(p, b, a, op.duty), vin, *args, **kwargs)


def load_step_with(p, make_law, vin, position=0.05, i_before=None, i_after=None,
                   settle_periods=60, periods=100):
    i_before = p.i_low if i_before is None else i_before
    i_after = p.i_high if i_after is None else i_after
    op = operating_point(p, vin, i_before)
    t_step = (settle_periods + position) / p.fsw
    wave = simulate(p, make_law(op), settle_periods + periods,
                    [op.i_valley, op.vout], op.duty, [(0.0, vin)],
                    [(0.0, i_before), (t_step, i_after)])
    t = np.arange(-100, (periods - 2) * 20) / (20 * p.fsw)
    average = period_average(wave["time"], wave["vout"], 1 / p.fsw, t + t_step)
    outside = np.abs(average - p.vout_ref) > p.settle_band * p.vout_ref
    metrics = dict(deviation=np.max(np.abs(average - p.vout_ref)),
                   rebound=np.max(np.sign(i_after - i_before) * (average - p.vout_ref)),
                   settling_time=t[outside][-1] if outside.any() else 0.0,
                   final_error=average[-1] - p.vout_ref,
                   duty_range=(wave["duty"].min(), wave["duty"].max()))
    return op, wave, t_step, t, average, metrics


def measured_loop_gain(p, b, a, vin, iload, cycles, periods=400, settle=300, amplitude=2e-3):
    op = operating_point(p, vin, iload)
    law = controller(p, b, a, op.duty)
    own, total = [], []

    def perturbed(vout):
        c = law(vout)
        u = c + amplitude * np.sin(2 * np.pi * cycles * len(own) / periods)
        own.append(c)
        total.append(u)
        return u

    simulate(p, perturbed, settle + periods, [op.i_valley, op.vout], op.duty,
             [(0.0, vin)], [(0.0, iload)], points=2)
    basis = np.exp(-2j * np.pi * cycles * np.arange(settle, settle + periods) / periods)
    return -(basis @ np.array(own[settle:])) / (basis @ np.array(total[settle:]))
