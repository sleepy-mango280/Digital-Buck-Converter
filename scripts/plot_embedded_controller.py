import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from buck import compensator as co
from buck import embedded, params, plotting
from buck.power_stage import operating_point
from buck.switching import simulate

OUT = params.ROOT / "results"
C = plotting.SERIES
STANDARD_TIMER_TICKS = 1700
BITS = (12, 14, 16, 18, 20, 22, 24, 26, 28, 30)


def coefficient_study(p):
    f = co.frequency_grid(p, 6000)
    rows = []
    for bits in BITS:
        m, gain_error = embedded.quantized_margins(p, bits, p.vin_max, f)
        rows.append(dict(fraction_bits=bits, integral_gain_error=gain_error,
                         phase=m.phase, gain_db=m.gain_db))
    return rows


def plot(p, rows):
    fig, (duty, error) = plt.subplots(1, 2, figsize=(12, 4.4))
    settle, shown = 600, 60
    op = operating_point(p, p.vin_nom, p.iout_max)
    for color, ticks, name in ((C[0], p.pwm_ticks, "High-resolution timer"),
                               (C[1], STANDARD_TIMER_TICKS, "Standard timer")):
        law = embedded.SampledController(p, p.vin_nom, True, ticks)
        wave = simulate(p, law, settle + shown, [op.i_valley, op.vout], op.duty,
                        [(0.0, p.vin_nom)], [(0.0, p.iout_max)], points=2)
        duty.step(np.arange(shown) / p.fsw * 1e6, wave["duty"][settle:] * 100, where="post",
                  color=color, label=f"{name}, {ticks} ticks")
    duty.set(title="Steady-state duty, 12 V input and 2 A load", ylabel="Duty (%)",
             xlabel="Time (µs)")
    duty.margins(y=0.25)
    duty.legend(loc="upper right")
    error.semilogy([r["fraction_bits"] for r in rows],
                   [100 * abs(r["integral_gain_error"]) for r in rows], "o-", color=C[0])
    error.axhline(1, color=plotting.MUTED, ls=":", lw=1.5)
    error.text(BITS[-1], 1.3, "1 %", color=plotting.MUTED, ha="right")
    error.set(title="Integral gain error from coefficient rounding",
              ylabel="Error magnitude (%)", xlabel="Fraction bits")
    plotting.save(fig, OUT / "embedded_controller.png")


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    embedded.build()
    rows = coefficient_study(p)
    plot(p, rows)
    summary = dict(
        source="calculated and simulated; no hardware measurement",
        adc_step=embedded.volts_per_count(p, p.vout_gain),
        output_step_per_tick={str(n): p.vin_max / n
                              for n in (p.pwm_ticks, STANDARD_TIMER_TICKS)},
        accumulator_bounds=embedded.accumulator_bounds(p),
        coefficients=rows,
        steady_state=[dict(vin=v, iload=i, ticks=n, **embedded.steady_state(p, v, i, n))
                      for n in (p.pwm_ticks, STANDARD_TIMER_TICKS)
                      for v in (p.vin_min, p.vin_nom, p.vin_max)
                      for i in (0.5, p.i_low, p.iout_max)])
    text = json.dumps(summary, indent=2, default=lambda x: x.tolist())
    (OUT / "embedded_controller.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
