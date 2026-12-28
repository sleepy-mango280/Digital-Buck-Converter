import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from buck import comparison, embedded, params, plotting
from buck import power_stage as ps

OUT = params.ROOT / "results"
C = plotting.SERIES
STYLES = {"spice": ("ngspice", dict(color=C[0], lw=3.5, alpha=0.55)),
          "averaged": ("Averaged model", dict(color=C[1])),
          "software": ("C controller, switching model", dict(color=plotting.INK, ls="--", lw=1.3))}


def plot(p, t, averages, waves, limits):
    fig, (step, gap) = plt.subplots(2, 1, figsize=(9, 7), sharex=True, height_ratios=(2.4, 1))
    wave = waves["spice"]
    step.plot((wave["time"] - comparison.step_time(p)) * 1e6, wave["vout"],
              color=plotting.LIGHT, lw=0.8, label="ngspice, with ripple")
    for name, (label, style) in STYLES.items():
        step.plot(t * 1e6, averages[name], label=label, **style)
        if name != "spice":
            gap.plot(t * 1e6, (averages[name] - averages["spice"]) * 1e3, label=label, **style)
    band = p.settle_band * p.vout_ref
    step.axhspan(p.vout_ref - band, p.vout_ref + band, color="#f0f0f0", zorder=0,
                 label="±1 % band")
    step.axhline(p.vout_ref - limits.deviation, color=plotting.MUTED, ls=":", lw=1.5,
                 label="Deviation limit")
    step.axvline(limits.settling_time * 1e6, color=plotting.MUTED, ls="-.", lw=1,
                 label="Settling limit")
    step.set(xlim=(-50, 600), ylim=(4.81, 5.07), ylabel="Output voltage (V)",
             title="Simulated load step, 1 A to 2 A at 12 V, one-period averages")
    step.legend(loc="center right", bbox_to_anchor=(1, 0.35), fontsize=8)
    gap.axhline(0, color=plotting.MUTED, lw=1)
    gap.set(title="Difference from ngspice", xlabel="Time after load step (µs)",
            ylabel="Difference (mV)", ylim=(-12, 4))
    plotting.save(fig, OUT / "load_step_comparison.png")


def main():
    p = params.load()
    OUT.mkdir(exist_ok=True)
    plotting.use_style()
    embedded.build()
    t, averages, waves = comparison.load_step_responses(p)
    plot(p, t, averages, waves, ps.load_step_limits(p))
    summary = dict(source="simulated; no hardware measurement",
                   responses={name: comparison.metrics(p, t, v) for name, v in averages.items()},
                   largest_difference_from_ngspice={
                       name: np.abs(averages[name] - averages["spice"]).max()
                       for name in ("averaged", "software")},
                   half_output_ripple=ps.operating_point(p, p.vin_nom, p.iout_max).ripple_v / 2,
                   ngspice_duty_mismatch=waves["spice"]["duty_mismatch"],
                   ngspice_runs=waves["spice"]["runs"])
    text = json.dumps(summary, indent=2, default=lambda x: x.item())
    (OUT / "load_step_comparison.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
