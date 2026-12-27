import json
import sys
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from buck import embedded, params, plotting, spice
from buck import software_loop as sl

OUT = params.ROOT / "results"
C = plotting.SERIES
P = params.load()
RATED = P.iout_max / P.vout_ref
VINS = (P.vin_min, P.vin_nom, P.vin_max)
POSITIONS = (0.05, 0.3, 0.55, 0.8)


class ReferenceController:
    def __init__(self, clamp_history, feedforward=True):
        self.clamp_history, self.feedforward = clamp_history, feedforward
        self.b, self.a = embedded.count_coefficients(P)
        self.target = int(embedded.counts(P, P.vout_ref, P.vout_gain))
        self.nominal = int(embedded.counts(P, P.vin_nom, P.vin_gain))
        self.ramp = self.target / (P.soft_start_time * P.fsw)
        self.u, self.e, self.reference = None, [0, 0], 0

    def step(self, vout, vin, il, enable, trip):
        ratio = self.nominal / vin if self.feedforward else 1.0
        if self.u is None:
            start = vout * P.vin_gain / P.vout_gain / vin / ratio
            self.u = [min(max(start, P.duty_min / ratio), P.duty_max / ratio)] * 2
            self.reference = vout
        self.reference = min(self.target, self.reference + self.ramp)
        error = round(self.reference) - vout
        u = self.b @ np.array([error, *self.e]) - self.a[1:] @ np.array(self.u)
        duty = min(max(u * ratio, P.duty_min), P.duty_max)
        self.e = [error, self.e[0]]
        self.u = [duty / ratio if self.clamp_history else u, self.u[0]]
        return round(duty * P.pwm_ticks), True, sl.State.RUN, sl.Fault.NONE


def step_metrics(scenario):
    result = sl.run(P, scenario)
    t_sw, start = 1 / P.fsw, sl.SETTLE / P.fsw
    t = np.arange(0, (scenario.periods - sl.SETTLE - 2) * 20) / (20 * P.fsw)
    average = spice.period_average(result["time"], result["vout"], t_sw, t + start)
    error = np.abs(average - P.vout_ref)
    outside = error > P.settle_band * P.vout_ref
    after = result["time"] >= start
    duty = result["duty"][sl.SETTLE:]
    return dict(deviation=error.max(), settling_time=t[outside][-1] if outside.any() else 0.0,
                vout_min=result["vout"][after].min(), vout_max=result["vout"][after].max(),
                il_peak=result["il"][after].max(), duty_min=duty.min(), duty_max=duty.max(),
                fault=sl.first_fault(result) is not None)


def worst(rows):
    low = ("vout_min", "duty_min")
    return {k: (min if k in low else max)(r[k] for r in rows) for k in rows[0]}


def step_table(pool):
    cases = {}
    for v in VINS:
        cases[f"load 1 A <-> 2 A, {v:g} V"] = [
            sl.steady(P, [v], [(a, 0.0), (b, 0.0)], position=q)
            for a, b in ((P.i_low, P.i_high), (P.i_high, P.i_low)) for q in POSITIONS]
        cases[f"load 0 A <-> 2 A, {v:g} V"] = [
            sl.steady(P, [v], [(a, 0.0), (b, 0.0)], position=q)
            for a, b in ((0.0, P.iout_max), (P.iout_max, 0.0)) for q in POSITIONS]
    for a, b in ((P.vin_min, P.vin_max), (P.vin_max, P.vin_min)):
        cases[f"input {a:g} V -> {b:g} V"] = [
            sl.steady(P, [a, b], [(i, 0.0)], position=q)
            for i in (0.0, P.i_low, P.iout_max) for q in (0.05, 0.55)]
    rows = iter(pool.map(step_metrics, [s for group in cases.values() for s in group],
                         chunksize=4))
    return {name: worst([next(rows) for _ in group]) for name, group in cases.items()}


def startup_metrics(result, reference_error):
    return dict(vout_max=result["vout"].max(), il_peak=result["il"].max(),
                largest_shortfall=reference_error)


def plot_regulation():
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    (start, load), (supply, duty) = axes
    summary = {}
    for color, clamp, name in ((C[0], True, "History clamped"), (C[1], False, "No anti-windup")):
        controller = ReferenceController(clamp)
        result = sl.run(P, sl.startup(P, P.vin_max, 0.0), controller=controller)
        k = np.arange(1, len(result["code"]) + 1)
        reference = np.minimum(controller.target, k * controller.ramp)
        volts = embedded.volts_per_count(P, P.vout_gain)
        summary[f"startup, {name.lower()}"] = startup_metrics(
            result, (reference - result["code"]).max() * volts)
        start.plot(result["time"] * 1e3, result["vout"], color=color, label=name)
    start.plot(k / P.fsw * 1e3, reference * volts, ":", color=plotting.MUTED, lw=1.5,
               label="Reference")
    start.set(title="Startup at 14 V without load", ylabel="Output voltage (V)",
              xlabel="Time (ms)")
    for name, scenario in (("startup in C, 14 V, no load", sl.startup(P, P.vin_max, 0.0)),
                           ("startup in C, 14 V, rated load", sl.startup(P, P.vin_max, RATED)),
                           ("startup in C, 10 V, rated load", sl.startup(P, P.vin_min, RATED)),
                           ("startup in C from 3 V", sl.startup(P, P.vin_nom, 0.0, 3.0))):
        result = sl.run(P, scenario)
        summary[name] = dict(vout_min=result["vout"].min(), vout_max=result["vout"].max(),
                             il_peak=result["il"].max(), final_state=result["state"][-1].item(),
                             run_time=np.argmax(result["state"] == sl.State.RUN) / P.fsw)
    zero = sl.SETTLE / P.fsw
    for color, (a, b) in zip(C, ((0.0, P.iout_max), (P.iout_max, 0.0))):
        result = sl.run(P, sl.steady(P, [P.vin_max], [(a, 0.0), (b, 0.0)]))
        label = f"{a:g} A to {b:g} A"
        load.plot((result["time"] - zero) * 1e6, result["vout"], color=color, lw=1.2, label=label)
        duty.step((np.arange(len(result["duty"])) / P.fsw - zero) * 1e6, result["duty"],
                  where="post", color=color, label=label)
    for limit in (P.duty_min, P.duty_max):
        duty.axhline(limit, color=plotting.MUTED, ls=":", lw=1.5)
    for color, (a, b) in zip(C, ((P.vin_min, P.vin_max), (P.vin_max, P.vin_min))):
        result = sl.run(P, sl.steady(P, [a, b], [(P.iout_max, 0.0)]))
        supply.plot((result["time"] - zero) * 1e6, result["vout"], color=color, lw=1.2,
                    label=f"{a:g} V to {b:g} V")
    supply.axhline(P.vout_over, color=plotting.MUTED, ls=":", lw=1.5, label="Overvoltage limit")
    load.set(title="Full load step at 14 V", ylabel="Output voltage (V)", xlim=(-50, 600),
             xlabel="Time after step (µs)")
    duty.set(title="Duty during the load step, with its limits", ylabel="Duty", xlim=(-50, 600),
             xlabel="Time after step (µs)")
    supply.set(title="Input step at 2 A", ylabel="Output voltage (V)", xlim=(-50, 1500),
               xlabel="Time after step (µs)")
    for ax in axes.flat:
        ax.legend()
    plotting.save(fig, OUT / "software_loop_regulation.png")
    return summary


def fault_metrics(item):
    name, (scenario, expected) = item
    result = sl.run(P, scenario)
    sample, fault = sl.first_fault(result)
    begins = sl.SETTLE if scenario.periods > sl.SETTLE else 0
    after = result["time"] >= begins / P.fsw
    return name, dict(fault=fault.name, expected=expected.name,
                      periods_to_gates_off=int(np.nonzero(result["gates"])[0][-1]) + 1 - begins,
                      il_peak=result["il"][after].max(), vout_max=result["vout"][after].max())


def plot_faults():
    fig, (short, frozen) = plt.subplots(1, 2, figsize=(12, 4.4))
    cases = sl.fault_scenarios(P)
    zero = sl.SETTLE / P.fsw
    for color, key, label in ((C[1], "Output short, software only", "Software check only"),
                              (C[0], "Output short, comparator", "With hardware comparator")):
        result = sl.run(P, cases[key][0])
        short.plot((result["time"] - zero) * 1e6, result["il"], color=color, label=label)
    short.axhline(P.il_trip, color=plotting.MUTED, ls=":", lw=1.5, label="Comparator threshold")
    short.set(title="Output short at 14 V", xlabel="Time after short (µs)",
              ylabel="Inductor current (A)", xlim=(-30, 150))
    code = int(embedded.counts(P, P.vout_ref, P.vout_gain)) - 10
    outcome = {}
    for color, comparator, name in ((C[1], False, "Software checks only"),
                                    (C[0], True, "With overvoltage comparator")):
        result = sl.run(P, sl.steady(P, [P.vin_nom], [(0.0, RATED)], 4000, comparator=comparator,
                                     sensor=sl.StuckReading(sl.SETTLE, code)))
        frozen.plot((result["time"] - zero) * 1e3, result["vout"], color=color, lw=1.2,
                    label=name)
        sample, fault = sl.first_fault(result)
        outcome[name] = dict(vout_max=result["vout"].max(), fault=fault.name,
                             delay=(sample - sl.SETTLE) / P.fsw)
    frozen.axhline(P.vout_trip, color=plotting.MUTED, ls=":", lw=1.5, label="Comparator threshold")
    frozen.set(xlim=(-1, 35), title="Sensor frozen 16 mV below the reference",
               xlabel="Time after freezing (ms)", ylabel="Output voltage (V)")
    short.legend()
    frozen.legend(loc="center", bbox_to_anchor=(0.6, 0.25))
    plotting.save(fig, OUT / "software_loop_faults.png")
    return outcome


def without_feedforward():
    codes = []
    for vins in ((P.vin_min, P.vin_max), (P.vin_max, P.vin_min)):
        for iload in (0.0, P.i_low, P.iout_max):
            result = sl.run(P, sl.steady(P, vins, [(iload, 0.0)], 100),
                            controller=ReferenceController(True, feedforward=False))
            codes.append(result["code"][sl.SETTLE:])
    volts = np.concatenate(codes) * embedded.volts_per_count(P, P.vout_gain)
    return dict(highest_sample=volts.max(), lowest_sample=volts.min())


def noise_metrics():
    result = sl.run(P, sl.steady(P, [P.vin_nom], [(P.iout_max, 0.0)], 2000, noise=P.std_adc))
    tail = result["time"] >= sl.SETTLE / P.fsw
    t = np.arange(sl.SETTLE, sl.SETTLE + 1998) / P.fsw
    average = spice.period_average(result["time"], result["vout"], 1 / P.fsw, t)
    return dict(duty_std=result["duty"][sl.SETTLE:].std(), vout_average_std=average.std(),
                vout_min=result["vout"][tail].min(), vout_max=result["vout"][tail].max())


def spice_check(item):
    name, scenario = item
    result = sl.run(P, scenario)
    wave = spice.replay_scenario(P, scenario, result["edges"], name)
    t = np.arange(4, (scenario.periods - 2) * 4) / 4 / P.fsw
    compare = lambda a, b: np.max(np.abs(
        spice.period_average(result["time"], result[a], 1 / P.fsw, t)
        - spice.period_average(wave["time"], wave[b], 1 / P.fsw, t)))
    return name, dict(vout=compare("vout", "v(out)"), il=compare("il", "i(lout)"))


def main():
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    embedded.build()
    faults = sl.fault_scenarios(P)
    replays = {"startup": sl.startup(P, P.vin_max, RATED),
               "short": faults["Output short, comparator"][0],
               "sensor_open": faults["Output sensor reads 0 V"][0],
               "input_step": sl.steady(P, [P.vin_min, P.vin_max], [(P.iout_max, 0.0)], 200)}
    with ProcessPoolExecutor(3) as pool, ThreadPoolExecutor(3) as threads:
        checks = threads.map(spice_check, replays.items())
        summary = dict(
            source="C controller with a simulated converter; no hardware measurement",
            steps=step_table(pool), faults=dict(pool.map(fault_metrics, faults.items())),
            noise=noise_metrics(),
            input_step_without_feedforward=without_feedforward(),
            startup=plot_regulation(), frozen_sensor=plot_faults(),
            ngspice_max_difference=dict(checks))
    text = json.dumps(summary, indent=2, default=lambda x: x.item())
    (OUT / "software_loop.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
