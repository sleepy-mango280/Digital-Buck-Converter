import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from buck import embedded, firmware, params
from buck import software_loop as sl

OUT = params.ROOT / "results"
P = params.load()
RATED = P.iout_max / P.vout_ref


def compare(scenario):
    arm = firmware.Emulator()
    emulated, host = sl.run(P, scenario, controller=arm), sl.run(P, scenario)
    on = host["gates"]
    return dict(periods=scenario.periods,
                differing_periods=int(np.sum((emulated["gates"] != on)
                                             | on & (emulated["duty"] != host["duty"]))),
                vout_final=emulated["vout"][-1], longest_handler_cycles=arm.longest_cycles)


def main():
    embedded.build()
    firmware.build()
    sizes = firmware.tool("size", firmware.ELF).splitlines()[1].split()
    scenarios = {
        "startup": sl.startup(P, P.vin_nom, RATED),
        "load step": sl.steady(P, [P.vin_nom], [(P.i_low, 0.0), (P.i_high, 0.0)], 100),
        "output short": sl.fault_scenarios(P)["Output short, comparator"][0]}
    text = json.dumps(dict(
        source="compiled firmware, analyzed and emulated; no hardware measurement",
        bytes=dict(zip(("text", "data", "bss"), map(int, sizes))),
        timing=firmware.timing(P),
        emulated={name: compare(s) for name, s in scenarios.items()}), indent=2)
    (OUT / "firmware.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
