import json
import sys
from dataclasses import asdict
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from buck import closed_loop, params, plotting, spice
from buck import compensator as co
from buck import state_feedback as sf
from buck.power_stage import operating_point
from buck.switching import simulate

OUT = params.ROOT / "results"
C = plotting.SERIES
POSITIONS = (0.05, 0.3, 0.55, 0.8)
SETTLE, PERIODS = 60, 400
TIGHT_BAND = 5e-3
COMPARED_POLE = 33e3


def run(p, make_law, vin, position=0.05, loads=None):
    laws = []

    def recorded(op):
        laws.append(make_law(op))
        return laws[-1]

    result = closed_loop.load_step_with(p, recorded, vin, position,
                                        *(loads or (p.i_low, p.i_high)),
                                        settle_periods=SETTLE, periods=PERIODS)
    return result, laws[0]


def worst_load_step(p, make_law, vin):
    rows = []
    for position in POSITIONS:
        for loads in ((p.i_low, p.i_high), (p.i_high, p.i_low)):
            (_, _, _, t, average, metrics), _ = run(p, make_law, vin, position, loads)
            error = np.abs(average - average[-1])
            rows.append((metrics["deviation"], metrics["rebound"], metrics["settling_time"],
                         t[error > TIGHT_BAND][-1], error[t >= 0].sum() * (t[1] - t[0]),
                         abs(metrics["final_error"])))
    names = ("deviation", "rebound", "settling_time", "settling_time_5mv",
             "absolute_error_area", "final_error")
    return dict(zip(names, np.max(rows, axis=0)))


def supply_step(p, make_law, v_before, v_after):
    op = operating_point(p, v_before, p.iout_max)
    t_step = SETTLE / p.fsw
    wave = simulate(p, make_law(op), SETTLE + 2 * PERIODS, [op.i_valley, op.vout], op.duty,
                    [(0.0, v_before), (t_step, v_after)], [(0.0, p.iout_max)])
    t = np.arange(0, (2 * PERIODS - 2) * 20) / (20 * p.fsw)
    average = spice.period_average(wave["time"], wave["vout"], 1 / p.fsw, t + t_step)
    error = np.abs(average - p.vout_ref)
    outside = error > p.settle_band * p.vout_ref
    return dict(deviation=error.max(), settling_time=t[outside][-1] if outside.any() else 0.0)


def duty_noise(p, plant, response, grid):
    z = np.exp(1j * grid)
    c = response(z)
    return p.std_adc * np.sqrt(np.mean(np.abs(c / (1 + c * plant.response(z)))**2))


def component_corners(p, f, response):
    z = np.exp(2j * np.pi * f / p.fsw)
    c = response(z)
    rows = []
    for vin in (p.vin_min, p.vin_max):
        for kl in (0.8, 1.2):
            for kc in (0.8, 1.2):
                q = params.load(l_out=p.l_out * kl, c_out=p.c_out * kc)
                rows.append(co.margins(f, c * co.sampled_plant(q, vin, p.iout_max).response(z)))
    return dict(phase=min(m.phase for m in rows), gain_db=min(m.gain_db for m in rows))


def current_estimate(p, law, make_law, vin):
    (_, wave, _, _, _, _), record = run(p, make_law, vin)
    true = np.interp(np.arange(SETTLE + PERIODS) / p.fsw, wave["time"], wave["il"])
    error = np.array(record.current) - true
    return dict(error_before=error[SETTLE - 1], error_after=error[-1],
                largest_transient_change=np.max(np.abs(error[SETTLE:] - error[SETTLE - 1])))


def plot(p, f, laws, loops):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    (vout, current), (gain, duty) = axes
    spice_difference = None
    for color, (name, make_law) in zip(C, laws.items()):
        (op, wave, t_step, t, average, _), record = run(p, make_law, p.vin_nom)
        vout.plot(t * 1e6, average, color=color, label=name)
        k = np.arange(SETTLE + PERIODS)
        duty.step((k / p.fsw - t_step) * 1e6, wave["duty"], where="post", color=color, label=name)
        gain.semilogx(f, 20 * np.log10(np.abs(loops[name])), color=color, label=name)
        if hasattr(record, "current"):
            current.plot((wave["time"] - t_step) * 1e6, wave["il"], color=plotting.LIGHT, lw=0.9,
                         label="Switching waveform")
            current.plot((k / p.fsw - t_step) * 1e6, record.current, "o-", color=color, ms=4,
                         lw=1.2, label="Estimate at the sampling instant")
            replay = spice.replay_load_step(p, op, wave["duty"], t_step)
            check = spice.period_average(replay["time"], replay["v(out)"], 1 / p.fsw, t + t_step)
            spice_difference = float(np.max(np.abs(check - average)))
    band = p.settle_band * p.vout_ref
    vout.axhspan(p.vout_ref - band, p.vout_ref + band, color="#f0f0f0", zorder=0,
                 label="±1 % band")
    gain.axhline(0, color=plotting.MUTED, lw=1)
    vout.set(xlim=(-50, 800), title="Output voltage, one-period average", ylabel="Voltage (V)",
             xlabel="Time after load step (µs)")
    current.set(xlim=(-50, 300), title="Inductor current", ylabel="Current (A)",
                xlabel="Time after load step (µs)")
    gain.set(title="Loop gain", ylabel="Magnitude (dB)", xlabel="Frequency (Hz)")
    duty.set(xlim=(-50, 300), title="Duty ratio", ylabel="Duty",
             xlabel="Time after load step (µs)")
    for ax in axes.flat:
        ax.legend()
    plotting.save(fig, OUT / "state_feedback.png")
    return spice_difference


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    f = co.frequency_grid(p, 6000)
    z = np.exp(2j * np.pi * f / p.fsw)
    b, a = co.design(p, p.f_cross, f_pole=COMPARED_POLE).discretize(1 / p.fsw)
    law = sf.design(p)
    make = {"Compensator": lambda op: closed_loop.controller(p, b, a, op.duty),
            "LQR with Kalman filter": lambda op: sf.Controller(p, law, op.duty)}
    respond = {"Compensator": lambda x: co.digital_response(b, a, x),
               "LQR with Kalman filter": law.response}
    vins = (p.vin_min, p.vin_nom, p.vin_max)
    plant = co.sampled_plant(p, p.vin_nom, p.iout_max)
    a_reg, b_reg = sf.regulator_model(plant)
    a_two = np.eye(4)
    a_two[:3, :3] = law.a_est
    a_two[:3, 3] = law.b_est
    grid = np.pi * (np.arange(20000) + 0.5) / 20000
    comparison = {}
    for name, response in respond.items():
        comparison[name] = dict(
            margins={f"{v:g} V": asdict(co.margins(
                f, response(z) * co.sampled_plant(p, v, p.iout_max).response(z))) for v in vins},
            component_corners=component_corners(p, f, response),
            duty_noise=duty_noise(p, plant, response, grid),
            load_step={f"{v:g} V": worst_load_step(p, make[name], v) for v in vins},
            supply_step={f"{u:g} V to {v:g} V": supply_step(p, make[name], u, v)
                         for u, v in ((12.0, 14.0), (12.0, 10.0))})
    supply_error = 0.01 * p.vout_ref / p.vin_nom
    summary = dict(
        source="calculated and simulated; no hardware measurement",
        feedback_gain=law.k, estimator_gain=law.m,
        regulator_poles=np.abs(np.linalg.eigvals(a_reg - np.outer(b_reg, law.k))),
        estimator_poles=np.abs(np.linalg.eigvals(
            law.a_est @ (np.eye(3) - np.outer(law.m, law.c_est)))),
        singular_values=dict(
            controllability=np.linalg.svd(sf.controllability(a_reg, b_reg), compute_uv=False),
            observability_load=sf.scaled_singular_values(
                sf.observability(law.a_est, law.c_est)),
            observability_load_and_supply=sf.scaled_singular_values(
                sf.observability(a_two, np.append(law.c_est, 0.0)))),
        current_estimate={f"{v:g} V": current_estimate(
            p, law, make["LQR with Kalman filter"], v) for v in vins},
        current_error_per_percent_supply_error=sf.steady_estimate(law, supply_error)[0],
        comparison=comparison,
        ngspice_replay_max_difference=plot(
            p, f, make, {n: r(z) * plant.response(z) for n, r in respond.items()}))
    text = json.dumps(summary, indent=2, default=lambda x: x.tolist())
    (OUT / "state_feedback.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
