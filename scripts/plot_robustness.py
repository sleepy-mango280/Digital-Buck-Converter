import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np
from scipy.stats import spearmanr

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from buck import compensator as co
from buck import embedded, params, plotting, spice
from buck import identification as idn
from buck import power_stage as ps
from buck import robustness as rb
from buck import software_loop as sl

OUT = params.ROOT / "results"
C = plotting.SERIES
P = params.load()
T_SW = 1 / P.fsw
F = co.frequency_grid(P, 3000)
Z = np.exp(2j * np.pi * F * T_SW)
UNITS = rb.samples(P, 2000)
LIMITS = ps.load_step_limits(P)
PRESENT, PLAIN = "Present design", "Without feedforward"
FASTER, CALIBRATED = "5 kHz, no feedforward", "Calibrated per unit"
DESIGNS = (PRESENT, PLAIN, FASTER, CALIBRATED)
EXAMPLES = {"nominal": {}, "small": dict(l_out=38e-6, c_out=180e-6, r_esr=45e-3),
            "large": dict(l_out=56e-6, c_out=260e-6, r_esr=16e-3)}


def coefficients(name, vin, values=None):
    if name == FASTER:
        return co.design(P, P.f_cross, f_pole=33e3).discretize(T_SW)
    design = rb.calibrated(P, values) if name == CALIBRATED else co.design(P)
    b, a = design.discretize(T_SW)
    return (b if name == PLAIN else co.feedforward(P, b, vin)), a


def evaluate(job):
    name, index = job
    unit = UNITS[index]
    b, a = coefficients(name, unit.vin, unit.values)
    m = rb.margins(P, unit, b, a, F, Z)
    radius = np.max(np.abs(co.closed_loop_poles(
        co.sampled_plant(unit.plant, unit.vin, unit.iload), b, a)))
    return (m.phase, m.gain_db, *rb.load_step(P, unit, b, a), m.f_cross, radius)


def statistics(data):
    phase, gain, deviation, rebound, settling, crossover, radius = data.T
    checks = dict(phase=phase >= P.pm_min, gain=gain >= P.gm_min,
                  deviation=deviation <= LIMITS.deviation,
                  settling=settling <= LIMITS.settling_time)
    checks["all"] = np.logical_and.reduce(list(checks.values()))
    return dict(
        passing={k: rb.yield_interval(int(v.sum()), len(v)) for k, v in checks.items()},
        phase=np.percentile(phase, [0, 5, 50, 95]), gain_db=np.percentile(gain, [0, 5, 50, 95]),
        deviation=np.percentile(deviation, [50, 95, 100]),
        rebound=np.percentile(rebound, [50, 95, 100]),
        settling=np.percentile(settling, [50, 95, 100]),
        crossover=[crossover.min(), crossover.max()], largest_pole_radius=radius.max())


def sensitivities(data):
    inputs = np.array([[*u.values.values(), u.vin, u.iload] for u in UNITS])
    names = (*rb.VARIED, "vin", "iload")
    return {label: {n: spearmanr(inputs[:, k], data[:, column])[0]
                    for k, n in enumerate(names)}
            for label, column in (("phase", 0), ("gain_db", 1), ("deviation", 2), ("rebound", 3))}


def controller_check(index):
    unit = UNITS[index]
    loads = (P.i_low, P.i_high) if unit.rising else (P.i_high, P.i_low)
    scenario = sl.steady(P, [unit.vin], [(i, 0.0) for i in loads], 60, unit.position)
    result = sl.run(unit.plant, scenario)
    t = np.arange(-20, 58 * 20) / 20 * T_SW + (sl.SETTLE + unit.position) * T_SW
    average = spice.period_average(result["time"], result["vout"], T_SW, t)
    return (np.max(np.abs(average - P.vout_ref)), evaluate((PRESENT, index))[2],
            sl.first_fault(result) is not None)


def identified_values(values, seed):
    plant = params.load(**values)
    record = idn.excite(P, plant, P.vin_nom, P.iout_max, seed)
    voltage, current = idn.identify(P, record)
    found = idn.component_values(P, voltage, current, P.vin_nom, record.duty_mean)
    return plant, record, voltage, found


def calibration_check(index):
    unit = UNITS[index]
    _, _, _, found = identified_values(unit.values, index + 1)
    values = {k: found[k] for k in ("l_out", "c_out", "r_esr")}
    values |= dict(r_on=P.r_on, r_dcr=found["r_series"] - P.r_on)
    rows = []
    for source in (values, unit.values):
        b, a = rb.calibrated(P, source).discretize(T_SW)
        m = rb.margins(P, unit, co.feedforward(P, b, unit.vin), a, F, Z)
        rows.append((m.phase, m.gain_db))
    errors = [found[k] / unit.values[k] - 1 for k in ("l_out", "c_out", "r_esr")]
    errors.append(found["r_series"] / (unit.values["r_dcr"] + unit.values["r_on"]) - 1)
    return *errors, *np.subtract(*rows)


def example(item):
    name, values = item
    plant, record, voltage, found = identified_values(values, 1)
    exact = co.sampled_plant(plant, P.vin_nom, P.iout_max)
    theta = idn.transfer_coefficients(exact.phi, exact.gamma, exact.c)
    return name, dict(
        true=dict(l_out=plant.l_out, c_out=plant.c_out, r_esr=plant.r_esr,
                  r_series=plant.r_on + plant.r_dcr), identified=found,
        resonance=dict(true=idn.resonance(P, theta), refined=idn.resonance(P, voltage.theta),
                       least_squares=idn.resonance(P, voltage.least_squares)),
        output_peak_to_peak=np.ptp(record.vout))


def plot_identification():
    plant, _, voltage, _ = identified_values(EXAMPLES["small"], 1)
    exact = co.sampled_plant(plant, P.vin_nom, P.iout_max)
    theta = idn.transfer_coefficients(exact.phi, exact.gamma, exact.c)
    fig, (gain, damping) = plt.subplots(1, 2, figsize=(12, 4.4))
    keep = F > 100
    for values, color, style, name in (
            (theta, plotting.INK, "-", "True"),
            (voltage.least_squares, C[1], "-", "Ordinary least squares"),
            (voltage.theta, C[0], "--", "Refined instrumental variable")):
        response = np.polyval(values[2:], Z) / np.polyval([1, *values[:2]], Z)
        gain.semilogx(F[keep], 20 * np.log10(np.abs(response[keep])), style, color=color,
                      label=name)
    k = np.arange(100, len(voltage.history), 20)
    for history, color, name in ((voltage.least_squares_history, C[1], "Ordinary least squares"),
                                 (voltage.history, C[0], "Refined instrumental variable")):
        damping.semilogy(k * T_SW * 1e3, [idn.resonance(P, history[n])[1] for n in k],
                         color=color, label=name)
    damping.axhline(idn.resonance(P, theta)[1], color=plotting.INK, ls=":", lw=1.5, label="True")
    gain.set(title="Duty-to-output response from noisy samples", xlabel="Frequency (Hz)",
             ylabel="Magnitude (dB)")
    damping.set(title="Estimated damping ratio", xlabel="Data used (ms)", ylabel="Damping ratio")
    gain.legend(loc="lower left")
    damping.legend(loc="center right")
    plotting.save(fig, OUT / "identification.png")


def plot_monte_carlo(results, summary):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    panels = ((axes[0, 0], 0, 1, P.pm_min, "Phase margin (degrees)"),
              (axes[0, 1], 1, 1, P.gm_min, "Gain margin (dB)"),
              (axes[1, 0], 2, 1e3, LIMITS.deviation, "Load-step deviation (mV)"))
    for ax, column, scale, limit, label in panels:
        values = np.concatenate([results[n][:, column] for n in (PRESENT, FASTER)]) * scale
        bins = np.linspace(values.min(), values.max(), 45)
        for name, color in zip((PRESENT, FASTER), C):
            ax.hist(results[name][:, column] * scale, bins, histtype="step", lw=2, color=color,
                    label=name)
        ax.axvline(limit * scale, color=plotting.MUTED, ls=":", lw=1.5, label="Target")
        ax.set(xlabel=label, ylabel="Units", title=label.split(" (")[0])
    axes[0, 0].set_ylim(top=185)
    axes[0, 0].legend(loc="upper right", fontsize=8)
    ax = axes[1, 1]
    passing = np.array([summary[n]["passing"]["all"] for n in DESIGNS]) * 100
    rows = np.arange(len(DESIGNS))[::-1]
    ax.errorbar(passing[:, 0], rows, xerr=[passing[:, 0] - passing[:, 1],
                                           passing[:, 2] - passing[:, 0]],
                fmt="o", color=C[0], ms=8, capsize=4)
    for x, y in zip(passing[:, 0], rows):
        ax.text(x, y + 0.18, f"{x:.1f} %", ha="center")
    ax.set(yticks=rows, yticklabels=DESIGNS, xlim=(70, 100), ylim=(-0.5, 3.6),
           xlabel="Units (%)", title="Units meeting every target, 95 % interval")
    plotting.save(fig, OUT / "monte_carlo.png")


def main():
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    embedded.build()
    with ProcessPoolExecutor(5) as pool:
        jobs = [(name, k) for name in DESIGNS for k in range(len(UNITS))]
        data = np.array(list(pool.map(evaluate, jobs, chunksize=100)))
        results = dict(zip(DESIGNS, np.split(data, len(DESIGNS))))
        worst = np.argsort(results[PRESENT][:, 2])[-8:].tolist()
        checks = np.array(list(pool.map(controller_check, worst)))
        calibration = np.array(list(pool.map(calibration_check, range(40), chunksize=4)))
        examples = dict(pool.map(example, EXAMPLES.items()))
    summary = {n: statistics(d) for n, d in results.items()}
    plot_identification()
    plot_monte_carlo(results, summary)
    nominal = {}
    for name in (PRESENT, PLAIN, FASTER):
        nominal[name] = {f"{v:g} V": (lambda m: [m.f_cross, m.phase, m.gain_db])(
            co.margins(F, co.digital_loop(P, v, P.iout_max, *coefficients(name, v), F)))
            for v in (P.vin_min, P.vin_nom, P.vin_max)}
    text = json.dumps(dict(
        source="calculated and simulated; no hardware measurement", units=len(UNITS),
        designs=summary, rank_correlation=sensitivities(results[PRESENT]), nominal=nominal,
        worst_units_with_c_controller=dict(
            largest_deviation=checks[:, 0].max(),
            largest_relative_difference=np.max(np.abs(checks[:, 0] / checks[:, 1] - 1)),
            any_fault=bool(checks[:, 2].any())),
        identification=examples,
        identified_calibration=dict(
            units=len(calibration),
            largest_error=dict(zip(("l_out", "c_out", "r_esr", "r_series"),
                                   np.abs(calibration[:, :4]).max(axis=0))),
            largest_phase_difference=np.abs(calibration[:, 4]).max(),
            largest_gain_difference_db=np.abs(calibration[:, 5]).max())),
        indent=2, default=lambda x: x.tolist())
    (OUT / "robustness.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
