"""Simulate the open-loop power stage and plot it against the hand equations.

Writes figures and a numeric summary to results/.
"""

import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from buck import params, plotting, spice  # noqa: E402
from buck import power_stage as ps  # noqa: E402

OUT = params.ROOT / "results"
VINS = (10.0, 12.0, 14.0)
LOADS = (0.1, 0.2, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0)
C = plotting.SERIES


def plot_waveforms(p, op, wave):
    t_sw = 1 / p.fsw
    t = wave["time"]
    start = t_sw * np.ceil(t[0] / t_sw)
    keep = (t >= start) & (t <= start + 3 * t_sw)
    us = (t[keep] - start) * 1e6
    i_l, v_out = wave["i(lout)"][keep], wave["v(out)"][keep]
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 6.5), sharex=True)
    axes[0].plot(us, wave["v(sw)"][keep], color=C[0])
    axes[0].set_ylabel("Switch node (V)")
    axes[1].plot(us, i_l, color=C[0])
    axes[1].set_ylabel("Inductor current (A)")
    axes[2].plot(us, (v_out - spice.mean(t, wave["v(out)"])) * 1e3, color=C[0])
    axes[2].set_ylabel("Output ripple (mV)")
    axes[2].set_xlabel("Time (µs)")
    for ax, half in ((axes[1], op.ripple_i / 2), (axes[2], op.ripple_v * 500)):
        centre = op.iout if ax is axes[1] else (ax.lines[0].get_ydata().max()
                                                + ax.lines[0].get_ydata().min()) / 2
        for sign in (-1, 1):
            ax.axhline(centre + sign * half, color=plotting.MUTED, ls="--", lw=1,
                       label="Predicted peak-to-peak" if sign > 0 else None)
        ax.margins(y=0.25)
        ax.legend(loc="upper right")
    fig.suptitle(f"Steady state at {op.vin:g} V in, {op.iout:g} A (ngspice)")
    plotting.save(fig, OUT / "steady_state_waveforms.png")


def plot_efficiency(p, ops, sims):
    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 4.4))
    for color, vin in zip(C, VINS):
        # Two segments: the dead-time formula has no branch near zero valley current.
        for grid in (np.linspace(0.1, 0.24, 20), np.linspace(0.38, 2, 60)):
            left.plot(grid, [100 * ps.operating_point(p, vin, i).efficiency for i in grid],
                      color=color, label=f"{vin:g} V input" if grid[0] > 0.3 else None)
        left.plot(LOADS, [100 * sims[vin, i]["efficiency"] for i in LOADS], "o",
                  color=color, mec="white", ms=7)
    left.plot([], [], "o", color=plotting.MUTED, label="ngspice (lines: equations)")
    left.set(xlabel="Load current (A)", ylabel="Efficiency (%)",
             title="Efficiency without switching-transition losses")
    left.legend()

    op, sim = ops[p.vin_nom, p.iout_max], sims[p.vin_nom, p.iout_max]
    names = list(op.losses)
    y = np.arange(len(names))
    for offset, color, label, losses in ((-0.19, C[0], "Equations", op.losses),
                                         (0.19, C[1], "ngspice", sim["losses"])):
        values = [losses[n] * 1e3 for n in names]
        bars = right.barh(y + offset, values, 0.34, color=color, label=label)
        right.bar_label(bars, fmt="%.1f", padding=3, color=plotting.MUTED, fontsize=8)
    right.set_yticks(y, [n[0].upper() + n[1:] for n in names])
    right.invert_yaxis()
    right.margins(x=0.12)
    right.grid(axis="y", visible=False)
    right.set(xlabel="Loss (mW)", title="Loss breakdown at 12 V in, 2 A")
    right.legend(loc="lower right")
    plotting.save(fig, OUT / "efficiency.png")


def plot_load_step(p, op, wave):
    t_sw = 1 / p.fsw
    t = np.linspace(-0.3e-3, 4.5e-3, 4000)
    average = spice.period_average(wave["time"], wave["v(out)"], t_sw, t)
    model = op.vout + ps.open_loop_load_step(p, t, p.i_high - p.i_low)
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    ax.plot(wave["time"] * 1e3, wave["v(out)"], color=plotting.LIGHT, lw=0.6,
            label="ngspice, switching waveform")
    ax.plot(t * 1e3, average, color=C[0], label="ngspice, one-period average")
    ax.plot(t * 1e3, model, color=C[1], ls="--", label="Averaged-model equation")
    ax.set(xlim=(-0.3, 4.5), xlabel="Time after load step (ms)", ylabel="Output voltage (V)",
           title="Open-loop response to a 1 A to 2 A load step (fixed duty)")
    ax.legend(loc="lower right")
    plotting.save(fig, OUT / "open_loop_load_step.png")
    return dict(simulated_min=float(average.min()), predicted_min=float(model.min()))


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    points = [(v, i) for v in VINS for i in LOADS]
    results = dict(zip(points, spice.steady_states(p, points)))
    ops = {k: r[0] for k, r in results.items()}
    sims = {k: spice.measure(p, r[1]) for k, r in results.items()}
    plot_waveforms(p, *results[p.vin_nom, p.iout_max])
    plot_efficiency(p, ops, sims)
    step = plot_load_step(p, *spice.load_step(p))

    rows = [dict(vin=v, iout=i, duty=ops[v, i].duty, vout_simulated=sims[v, i]["vout"],
                 ripple_i=[ops[v, i].ripple_i, sims[v, i]["ripple_i"]],
                 ripple_v=[ops[v, i].ripple_v, sims[v, i]["ripple_v"]],
                 loss=[ops[v, i].loss, sims[v, i]["loss"]],
                 efficiency=[ops[v, i].efficiency, sims[v, i]["efficiency"]])
            for v, i in points]
    summary = dict(source="ngspice simulation; pairs are [equation, simulated]",
                   operating_points=rows, open_loop_load_step=step,
                   load_step_limits=vars(ps.load_step_limits(p)))
    text = json.dumps(summary, indent=2, default=float)
    (OUT / "power_stage.json").write_text(text + "\n")
    for r in rows:
        if r["iout"] in (0.1, 1.0, 2.0):
            print("{vin:4g} V {iout:4g} A  D={duty:.4f} Vout={vout_simulated:.4f}".format(**r),
                  " ".join(f"{k}={r[k][0]:.5f}/{r[k][1]:.5f}"
                           for k in ("ripple_i", "ripple_v", "loss", "efficiency")))
    print(step, summary["load_step_limits"])


if __name__ == "__main__":
    main()
