"""Compare the linearized model with frequency responses of the switching circuit.

Writes figures and a numeric summary to results/.
"""

import json
import sys
from pathlib import Path

import control
import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from buck import averaged, params, plotting, spice  # noqa: E402
from buck import power_stage as ps  # noqa: E402

OUT = params.ROOT / "results"
FREQUENCIES = (500., 1000., 1500., 2000., 3000., 5000., 10000., 20000., 40000.)
TITLES = {"duty": "Duty to output (dB, V)", "vin": "Supply to output (dB, V/V)",
          "iload": "Output impedance (dB, Ω)"}
C = plotting.SERIES


def db(x):
    return 20 * np.log10(np.abs(x))


def plot_responses(p, model, measured):
    f = np.logspace(2, np.log10(p.fsw / 2), 600)
    fig, axes = plt.subplots(2, 3, figsize=(13, 6), sharex=True)
    for (mag, phase), source in zip(axes.T, averaged.INPUTS):
        sign = -1 if source == "iload" else 1
        line = sign * model.response(source, f)
        dots = sign * measured[source]
        mag.semilogx(f, db(line), color=C[0], label="Linearized model")
        mag.semilogx(FREQUENCIES, db(dots), "o", color=C[1], mec="white", ms=7,
                     label="ngspice switching circuit")
        phase.semilogx(f, np.degrees(np.unwrap(np.angle(line))), color=C[0])
        # Same branch as the model line, since a phasor's phase is modulo 360.
        near = sign * model.response(source, np.array(FREQUENCIES))
        base = np.interp(np.log(FREQUENCIES), np.log(f), np.degrees(np.unwrap(np.angle(line))))
        phase.semilogx(FREQUENCIES, base + np.degrees(np.angle(dots / near)), "o",
                       color=C[1], mec="white", ms=7)
        mag.set_title(TITLES[source])
        phase.set_xlabel("Frequency (Hz)")
    axes[0, 0].set_ylabel("Magnitude (dB)")
    axes[1, 0].set_ylabel("Phase (degrees)")
    axes[0, 0].legend(loc="lower left")
    fig.suptitle("Small-signal responses at 12 V in, 2 A")
    plotting.save(fig, OUT / "small_signal_responses.png")


def plot_large_step(p, op):
    duty_step, vin_step = -0.05, 2.0
    t = np.linspace(0, 4.5e-3, 2000)
    runs = spice.duty_line_steps(p, op, op.duty + duty_step, op.vin + vin_step, t)
    simulated = runs.mean(axis=0)
    model = averaged.linearize(p, op.vin, op.iout)
    change = np.array([duty_step, vin_step, 0])
    nonlinear = averaged.simulate(p, model.x0, model.u0 + change, t)
    linear = p.vout_ref + control.forced_response(
        model.system(), t, np.outer(change, np.ones_like(t))).outputs.ravel()
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    ax.fill_between(t * 1e3, runs.min(axis=0), runs.max(axis=0), color=plotting.LIGHT, lw=0,
                    label="ngspice, range over step position in the period")
    ax.plot(t * 1e3, simulated, color=C[0], label="ngspice, mean over positions")
    ax.plot(t * 1e3, nonlinear, color=C[1], ls="--", label="Nonlinear averaged model")
    ax.plot(t * 1e3, linear, color=C[2], label="Linearized model")
    ax.set(xlabel="Time after step (ms)", ylabel="Output voltage (V)",
           title="Open loop: duty -0.05 and supply 12 V to 14 V at once")
    ax.legend(loc="upper right")
    plotting.save(fig, OUT / "large_signal_step.png")
    late, inside = t > 3e-3, t > 1 / p.fsw
    single = (runs - nonlinear)[:, inside]
    return dict(nonlinear_max_error=float(np.max(np.abs(simulated - nonlinear)[inside])),
                single_position_error=[float(single.min()), float(single.max())],
                linear_final_error=float(np.mean((simulated - linear)[late])))


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    op = ps.operating_point(p, p.vin_nom, p.iout_max)
    model = averaged.linearize(p, op.vin, op.iout)
    jobs = [(s, f, model.response(s, f)[0]) for s in averaged.INPUTS for f in FREQUENCIES]
    gains = np.array(spice.frequency_responses(p, op, jobs)).reshape(len(averaged.INPUTS), -1)
    measured = dict(zip(averaged.INPUTS, gains))
    plot_responses(p, model, measured)
    step = plot_large_step(p, op)

    errors = {}
    for source in averaged.INPUTS:
        ratio = measured[source] / model.response(source, np.array(FREQUENCIES))
        errors[source] = dict(gain_percent=(100 * (np.abs(ratio) - 1)).tolist(),
                              phase_degrees=np.degrees(np.angle(ratio)).tolist())
    poles = np.linalg.eigvals(model.a)
    corners = {}
    for vin in (p.vin_min, p.vin_nom, p.vin_max):
        g = averaged.linearize(p, vin, p.iout_max).response("duty", p.f_cross)[0]
        corners[f"{vin:g} V"] = dict(gain_db=float(db(g)), phase=float(np.degrees(np.angle(g))))
    summary = dict(source="ngspice simulation compared with the linearized model",
                   frequencies=FREQUENCIES, errors=errors, large_step=step,
                   natural_frequency_hz=float(abs(poles[0]) / 2 / np.pi),
                   damping_ratio=float(-poles[0].real / abs(poles[0])),
                   esr_zero_hz=1 / (2 * np.pi * p.r_esr * p.c_out),
                   duty_response_at_target_crossover=corners)
    (OUT / "small_signal.json").write_text(json.dumps(summary, indent=2) + "\n")
    for source, e in errors.items():
        print(source, "gain %", np.round(e["gain_percent"], 2),
              "phase deg", np.round(e["phase_degrees"], 2))
    print({k: v for k, v in summary.items() if k not in ("errors", "frequencies")})


if __name__ == "__main__":
    main()
