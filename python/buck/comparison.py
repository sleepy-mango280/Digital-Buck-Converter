import numpy as np
from scipy.integrate import solve_ivp

from . import averaged, closed_loop, spice, switching
from . import compensator as co
from . import software_loop as sl
from .power_stage import operating_point

PERIODS = 100
POSITION = 0.05


def step_time(p):
    return (sl.SETTLE + POSITION) / p.fsw


def compensator_law(p, duty0, correction=None):
    law = closed_loop.controller(p, *co.design(p).discretize(1 / p.fsw), duty0)
    if correction is None:
        return law
    offsets = iter(correction)
    return lambda vout: law(vout + next(offsets))


def averaged_step(p):
    x, u = averaged.equilibrium(p, p.vin_nom, p.i_low)
    law, duty = compensator_law(p, u[0]), u[0]
    t_step, times, outputs = step_time(p), [], []
    for k in range(sl.SETTLE + PERIODS):
        start, stop = k / p.fsw, (k + 1) / p.fsw
        load = p.i_low if start < t_step else p.i_high
        next_duty = law(averaged.output_voltage(p, x, load))
        cuts = [start, t_step, stop] if start < t_step < stop else [start, stop]
        for a, b in zip(cuts, cuts[1:]):
            inputs = duty, p.vin_nom, p.i_low if a < t_step else p.i_high
            t = np.linspace(a, b, 21)
            path = solve_ivp(lambda _, y: averaged.derivative(p, y, inputs), (a, b), x,
                             t_eval=t, rtol=1e-9, atol=1e-10).y
            times.append(t)
            outputs.append(averaged.output_voltage(p, path, inputs[2]))
            x = path[:, -1]
        duty = next_duty
    return dict(time=np.concatenate(times), vout=np.concatenate(outputs))


def spice_step(p, tolerance=2e-4, attempts=5):
    op = operating_point(p, p.vin_nom, p.i_low)
    count = sl.SETTLE + PERIODS
    starts = np.arange(count) / p.fsw
    correction = np.zeros(count)
    for attempt in range(1, attempts + 1):
        samples = []

        def law(vout, inner=compensator_law(p, op.duty, correction)):
            samples.append(vout)
            return inner(vout)

        model = switching.simulate(p, law, count, [op.i_valley, op.vout], op.duty,
                                   [(0.0, op.vin)], [(0.0, p.i_low), (step_time(p), p.i_high)])
        wave = spice.replay_load_step(p, op, model["duty"], step_time(p))
        measured = np.interp(starts, wave["time"], wave["v(out)"])
        controller = compensator_law(p, op.duty)
        required = np.array([op.duty] + [controller(v) for v in measured[:-1]])
        mismatch = np.abs(required - model["duty"]).max()
        if mismatch < tolerance:
            return dict(time=wave["time"], vout=wave["v(out)"], duty=model["duty"],
                        duty_mismatch=mismatch, runs=attempt)
        correction = measured - np.array(samples)
    raise RuntimeError(f"ngspice and the compensator disagree by {mismatch:.1e} in duty")


def software_step(p):
    return sl.run(p, sl.steady(p, [p.vin_nom], [(p.i_low, 0.0), (p.i_high, 0.0)],
                               PERIODS, POSITION))


def load_step_responses(p):
    waves = dict(spice=spice_step(p), averaged=averaged_step(p), software=software_step(p))
    t = np.arange(-100, (PERIODS - 2) * 20) / (20 * p.fsw)
    averages = {name: spice.period_average(w["time"], w["vout"], 1 / p.fsw, t + step_time(p))
                for name, w in waves.items()}
    return t, averages, waves


def metrics(p, t, average):
    error = average - p.vout_ref
    outside = np.abs(error) > p.settle_band * p.vout_ref
    return dict(deviation=np.abs(error).max(),
                settling_time=t[outside][-1] if outside.any() else 0.0, final_error=error[-1])
