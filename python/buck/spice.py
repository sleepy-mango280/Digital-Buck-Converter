"""Run the ngspice testbenches and read their waveforms."""

import os
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from . import params
from .power_stage import operating_point

SPICE_DIR = params.ROOT / "spice"
RUN_DIR = params.ROOT / "build" / "spice"


def find_ngspice():
    local = params.ROOT / ".tools" / "ngspice" / "bin" / "ngspice"
    path = os.environ.get("NGSPICE") or (str(local) if local.exists() else shutil.which("ngspice"))
    if not path:
        raise RuntimeError("ngspice not found; install it or run tools/build_ngspice.sh")
    return path


def read_raw(path):
    """Parse a binary ngspice raw file holding one real-valued plot."""
    data = path.read_bytes()
    marker = b"Binary:\n"
    split = data.index(marker)
    header = data[:split].decode().splitlines()
    n_vars = next(int(h.split(":")[1]) for h in header if h.startswith("No. Variables"))
    n_points = next(int(h.split(":")[1]) for h in header if h.startswith("No. Points"))
    first = header.index("Variables:") + 1
    names = [header[first + k].split()[1].lower() for k in range(n_vars)]
    table = np.frombuffer(data, dtype=np.float64, offset=split + len(marker),
                          count=n_vars * n_points).reshape(n_points, n_vars)
    return {name: table[:, k] for k, name in enumerate(names)}


def run(p, testbench, name, **operating):
    """Simulate a testbench in its own directory, which can be rerun by hand."""
    folder = RUN_DIR / name
    folder.mkdir(parents=True, exist_ok=True)
    for source in (f"{testbench}.cir", "power_stage.inc"):
        shutil.copy(SPICE_DIR / source, folder)
    (folder / "parameters.inc").write_text(params.spice_include(vars(p)))
    (folder / "operating_point.inc").write_text(params.spice_include(operating))
    raw = folder / "waveforms.raw"
    raw.unlink(missing_ok=True)
    result = subprocess.run(
        [find_ngspice(), "-b", "-r", raw.name, "-o", "ngspice.log", f"{testbench}.cir"],
        cwd=folder, capture_output=True, text=True, timeout=120)
    if result.returncode or not raw.exists():
        log = folder / "ngspice.log"
        tail = log.read_text()[-2000:] if log.exists() else ""
        raise RuntimeError(f"ngspice failed in {folder}\n{result.stderr[-1000:]}\n{tail}")
    return read_raw(raw)


def initial_state(op):
    # The period starts at the current valley, where the capacitor voltage is
    # within a millivolt of its mean; the remaining transient dies out.
    return dict(vin=op.vin, duty=op.duty, il_init=op.i_valley, vc_init=op.vout)


def steady_state(p, vin, iout, periods=20):
    op = operating_point(p, vin, iout)
    # Over eight LC decay times (2L/R = 1.2 ms). Stopping sooner leaves a residual
    # ring whose drift across the recorded periods would be counted as ripple.
    t_stop = 10e-3
    wave = run(p, "steady_state", f"steady_{vin:g}V_{iout:g}A", iload=iout,
               t_stop=t_stop, t_record=t_stop - periods / p.fsw, **initial_state(op))
    return op, wave


def steady_states(p, points, workers=4):
    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(lambda vi: steady_state(p, *vi), points))


def load_step(p, t_step=4e-3, t_after=5e-3):
    """Fixed-duty load step; the returned time axis is zero at the step."""
    op = operating_point(p, p.vin_nom, p.i_low)
    wave = run(p, "load_step", "load_step", t_step=t_step, t_stop=t_step + t_after,
               t_record=t_step - 0.5e-3, **initial_state(op))
    return op, wave | {"time": wave["time"] - t_step}


def mean(t, y):
    """Time average on ngspice's nonuniform grid."""
    return np.trapezoid(y, t) / (t[-1] - t[0])


def period_average(t, y, t_sw, at):
    """Average of y over one switching period centred on each instant in `at`."""
    area = np.concatenate([[0], np.cumsum(np.diff(t) * (y[1:] + y[:-1]) / 2)])
    return (np.interp(at + t_sw / 2, t, area) - np.interp(at - t_sw / 2, t, area)) / t_sw


def period_ripple(t, y, t_sw):
    """Mean peak-to-peak value within single periods, so slow drift is excluded."""
    count = round((t[-1] - t[0]) / t_sw)
    edges = np.searchsorted(t, t[0] + t_sw * np.arange(count + 1))
    return np.mean([np.ptp(y[a:b + 1]) for a, b in zip(edges, edges[1:])])


def measure(p, wave):
    """Ripple, element losses, and efficiency over the recorded periods."""
    t, i_l = wave["time"], wave["i(lout)"]
    v_in, v_out, v_sw = wave["v(in)"], wave["v(out)"], wave["v(sw)"]
    i_c = (v_out - wave["v(cx)"]) / p.r_esr
    losses = {
        "high-side channel": mean(t, (v_in - v_sw) * wave["i(vhs)"]),
        "low-side channel": mean(t, v_sw * wave["i(vls)"]),
        "inductor DCR": mean(t, p.r_dcr * i_l**2),
        "capacitor ESR": mean(t, p.r_esr * i_c**2),
        "body diodes": mean(t, (v_sw - v_in) * wave["i(vdh)"] - v_sw * wave["i(vdl)"]),
    }
    p_in = mean(t, -v_in * wave["i(vin)"])
    p_out = mean(t, v_out * (i_l - i_c))
    # The LC ring never settles to exactly zero. At light load, the energy it moves
    # is comparable to the losses, so it must not be booked as loss.
    stored = (p.l_out * i_l**2 + p.c_out * wave["v(cx)"]**2) / 2
    p_stored = (stored[-1] - stored[0]) / (t[-1] - t[0])
    t_sw = 1 / p.fsw
    return dict(vout=mean(t, v_out), ripple_i=period_ripple(t, i_l, t_sw),
                ripple_v=period_ripple(t, v_out, t_sw), losses=losses,
                loss=p_in - p_stored - p_out, efficiency=p_out / (p_in - p_stored))
