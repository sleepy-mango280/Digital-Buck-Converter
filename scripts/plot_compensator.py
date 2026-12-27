"""Analyze the voltage loop and simulate its load-step response.

Writes figures and a numeric summary to results/.
"""

import json
import sys
from dataclasses import asdict
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from buck import closed_loop, params, plotting, spice  # noqa: E402
from buck import compensator as co  # noqa: E402
from buck import power_stage as ps  # noqa: E402

OUT = params.ROOT / "results"
C = plotting.SERIES
POSITIONS = (0.05, 0.3, 0.55, 0.8)


def plot_loop(p, f, loops, b, a):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    (mag, nyquist), (phase, sens) = axes
    for color, (vin, loop) in zip(C, loops.items()):
        label = f"{vin:g} V input"
        mag.semilogx(f, 20 * np.log10(np.abs(loop)), color=color, label=label)
        angle = np.degrees(np.unwrap(np.angle(loop)))
        phase.semilogx(f, angle - 360 * np.round((angle[0] + 90) / 360), color=color)
        nyquist.plot(loop.real, loop.imag, color=color, label=label)
    cycles = np.array([8, 12, 20, 32, 60, 100])
    gains = np.array([closed_loop.measured_loop_gain(p, b, a, p.vin_nom, p.iout_max, n)
                      for n in cycles])
    fm = cycles * p.fsw / 400
    style = dict(color=plotting.INK, mec="white", ms=7, zorder=5)
    mag.semilogx(fm, 20 * np.log10(np.abs(gains)), "o", label="Switching simulation, 12 V", **style)
    phase.semilogx(fm, np.degrees(np.unwrap(np.angle(gains))), "o", **style)
    mag.axhline(0, color=plotting.MUTED, lw=1)
    phase.axhline(-180, color=plotting.MUTED, lw=1)
    mag.set(title="Loop gain", ylabel="Magnitude (dB)")
    phase.set(ylabel="Phase (degrees)", xlabel="Frequency (Hz)")
    mag.legend()

    nominal = loops[p.vin_nom]
    peak = np.max(np.abs(1 / (1 + nominal)))
    angle = np.linspace(0, 2 * np.pi, 200)
    nyquist.plot(-1 + np.cos(angle) / peak, np.sin(angle) / peak, "--", color=plotting.MUTED, lw=1,
                 label=f"1/Ms circle, Ms = {peak:.2f}")
    nyquist.plot(-1, 0, "+", color=plotting.INK, ms=10, mew=2)
    nyquist.set(xlim=(-2.5, 1), ylim=(-2.2, 1), aspect="equal", title="Nyquist",
                xlabel="Real", ylabel="Imaginary")
    nyquist.legend(loc="lower right", fontsize=8)

    sens.semilogx(f, 20 * np.log10(np.abs(1 / (1 + nominal))), color=C[0], label="Sensitivity S")
    sens.semilogx(f, 20 * np.log10(np.abs(nominal / (1 + nominal))), color=C[1],
                  label="Complementary sensitivity T")
    sens.set(ylim=(-50, 10), title="Sensitivity functions at 12 V", xlabel="Frequency (Hz)",
             ylabel="Magnitude (dB)")
    sens.legend(loc="lower center")
    plotting.save(fig, OUT / "voltage_loop.png")


def plot_poles(p, b, a):
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    angle = np.linspace(0, 2 * np.pi, 300)
    ax.plot(np.cos(angle), np.sin(angle), color=plotting.MUTED, lw=1)
    radii = {}
    for color, vin in zip(C, (p.vin_min, p.vin_nom, p.vin_max)):
        poles = co.closed_loop_poles(co.sampled_plant(p, vin, p.iout_max),
                                      co.feedforward(p, b, vin), a)
        ax.plot(poles.real, poles.imag, "x", color=color, ms=8, mew=2, label=f"{vin:g} V input")
        radii[f"{vin:g} V"] = float(np.max(np.abs(poles)))
    ax.set(aspect="equal", title="Closed-loop poles in the z-plane", xlabel="Real",
           ylabel="Imaginary")
    ax.legend(loc="center left", bbox_to_anchor=(0.08, 0.5))
    plotting.save(fig, OUT / "closed_loop_poles.png")
    return radii


def plot_load_step(p, b, a, limits):
    op, wave, t_step, t, average, _ = closed_loop.load_step(p, b, a, p.vin_nom)
    replay = spice.replay_load_step(p, op, wave["duty"], t_step)
    check = spice.period_average(replay["time"], replay["v(out)"], 1 / p.fsw, t + t_step)
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    ax.plot((replay["time"] - t_step) * 1e6, replay["v(out)"], color=plotting.LIGHT, lw=0.8,
            label="ngspice, switching waveform")
    ax.plot(t * 1e6, average, color=C[0], label="Switching simulation, one-period average")
    ax.plot(t * 1e6, check, "--", color=C[1], label="ngspice with the same duty sequence")
    ax.axhline(p.vout_ref - limits.deviation, color=plotting.MUTED, ls=":", lw=1.5,
               label="Deviation limit")
    band = p.settle_band * p.vout_ref
    ax.axhspan(p.vout_ref - band, p.vout_ref + band, color="#f0f0f0", zorder=0, label="±1 % band")
    ax.axvline(limits.settling_time * 1e6, color=plotting.MUTED, ls="-.", lw=1,
               label="Settling limit")
    ax.set(xlim=(-50, 600), ylim=(4.8, 5.1), xlabel="Time after load step (µs)",
           ylabel="Output voltage (V)", title="Closed-loop response, 1 A to 2 A at 12 V input")
    ax.legend(loc="center right", bbox_to_anchor=(1, 0.32), fontsize=8)
    plotting.save(fig, OUT / "closed_loop_load_step.png")
    return float(np.max(np.abs(check - average)))


def worst_load_step(p, b, a, vin):
    b = co.feedforward(p, b, vin)
    runs = [closed_loop.load_step(p, b, a, vin, q, *pair)[-1] for q in POSITIONS
            for pair in ((p.i_low, p.i_high), (p.i_high, p.i_low))]
    return dict(deviation=max(r["deviation"] for r in runs),
                rebound=max(r["rebound"] for r in runs),
                settling_time=max(r["settling_time"] for r in runs),
                final_error=max((r["final_error"] for r in runs), key=abs),
                duty_range=[min(r["duty_range"][0] for r in runs),
                            max(r["duty_range"][1] for r in runs)])


def alternatives(p, f):
    rows = []
    for f_cross, f_zero, zeta, f_pole in (
            (p.f_cross_design, p.f_zero, p.zeta_zero, p.f_pole),
            (p.f_cross_design, 1565, 0.7, p.f_pole), (p.f_cross_design, 1565, 0.3, p.f_pole),
            (p.f_cross_design, p.f_zero, p.zeta_zero, 24114),
            (p.f_cross_design, p.f_zero, p.zeta_zero, 33000),
            (p.f_cross, p.f_zero, p.zeta_zero, p.f_pole),
            (p.f_cross, p.f_zero, p.zeta_zero, 33000)):
        b, a = co.design(p, f_cross, f_zero, zeta, f_pole).discretize(1 / p.fsw)
        ms = [co.margins(f, co.digital_loop(p, v, p.iout_max, co.feedforward(p, b, v), a, f))
              for v in (p.vin_min, p.vin_nom, p.vin_max)]
        step = worst_load_step(p, b, a, p.vin_nom)
        rows.append(dict(f_cross=f_cross, f_zero=f_zero, zeta=zeta, f_pole=f_pole,
                         worst_phase=min(m.phase for m in ms),
                         worst_gain_db=min(m.gain_db for m in ms),
                         deviation=step["deviation"], settling_time=step["settling_time"]))
    return rows


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    comp, t_sw = co.design(p), 1 / p.fsw
    b, a = comp.discretize(t_sw)
    f = co.frequency_grid(p, 6000)
    vins = (p.vin_min, p.vin_nom, p.vin_max)
    loops = {v: co.digital_loop(p, v, p.iout_max, co.feedforward(p, b, v), a, f) for v in vins}
    warped = co.digital_loop(p, p.vin_nom, p.iout_max, *comp.discretize(t_sw, p.f_cross_design),
                             f)
    limits = ps.load_step_limits(p)
    plot_loop(p, f, loops, b, a)
    summary = dict(
        source="calculated and simulated; no hardware measurement",
        compensator=asdict(comp), b=b, a=a,
        margins={f"{v:g} V": asdict(co.margins(f, l)) for v, l in loops.items()},
        averaged_model=asdict(co.margins(f, co.averaged_loop(p, p.vin_nom, p.iout_max, comp, f))),
        with_prewarping=asdict(co.margins(f, warped)),
        pole_radius=plot_poles(p, b, a),
        load_step={f"{v:g} V": worst_load_step(p, b, a, v) for v in vins},
        load_step_limits=vars(limits),
        ngspice_replay_max_difference=plot_load_step(p, b, a, limits),
        alternatives=alternatives(p, f))
    text = json.dumps(summary, indent=2, default=lambda x: x.tolist())
    (OUT / "compensator.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
