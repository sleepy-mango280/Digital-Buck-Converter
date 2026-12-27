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
        raise RuntimeError("ngspice not found")
    return path


def read_raw(path):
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

#testbench sim
def run(p, testbench, name, gates=None, **operating):
    folder = RUN_DIR / name
    folder.mkdir(parents=True, exist_ok=True)
    for source in (SPICE_DIR / f"{testbench}.cir", *SPICE_DIR.glob("*.inc")):
        shutil.copy(source, folder)
    if gates is not None:
        (folder / "gate_waveforms.inc").write_text(gates)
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


def modulated_gates(p, duty, t_stop):
    t_sw, half_edge = 1 / p.fsw, 1e-9
    start = np.arange(int(np.ceil(t_stop * p.fsw)) + 1) * t_sw
    fall = start + duty(start) * t_sw
    for _ in range(50):
        fall = start + duty(fall) * t_sw

    def source(name, node, on, off):
        times = np.column_stack([on - half_edge, on + half_edge,
                                 off - half_edge, off + half_edge]).ravel()
        levels = np.tile([0, 1, 1, 0], len(on))
        pairs = "\n".join(f"+ {t:.13e} {v}" for t, v in zip(times, levels))
        return f"{name} {node} 0 PWL(0 0\n{pairs})\n"

    return (source("Vgh", "gh", start + p.t_dead, fall)
            + source("Vgl", "gl", fall + p.t_dead, start + t_sw))


def initial_state(op):
    return dict(vin=op.vin, duty=op.duty, il_init=op.i_valley, vc_init=op.vout)


def steady_state(p, vin, iout, periods=20):
    op = operating_point(p, vin, iout)
    t_stop = 10e-3
    wave = run(p, "steady_state", f"steady_{vin:g}V_{iout:g}A", iload=iout,
               t_stop=t_stop, t_record=t_stop - periods / p.fsw, **initial_state(op))
    return op, wave


def steady_states(p, points, workers=4):
    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(lambda vi: steady_state(p, *vi), points))


def load_step(p, t_step=4e-3, t_after=5e-3):
    op = operating_point(p, p.vin_nom, p.i_low)
    wave = run(p, "load_step", "load_step", t_step=t_step, t_stop=t_step + t_after,
               t_record=t_step - 0.5e-3, **initial_state(op))
    return op, wave | {"time": wave["time"] - t_step}


def mean(t, y):
    return np.trapezoid(y, t) / (t[-1] - t[0])


def period_average(t, y, t_sw, at):
    area = np.concatenate([[0], np.cumsum(np.diff(t) * (y[1:] + y[:-1]) / 2)])
    return (np.interp(at + t_sw / 2, t, area) - np.interp(at - t_sw / 2, t, area)) / t_sw


def period_ripple(t, y, t_sw):
    count = round((t[-1] - t[0]) / t_sw)
    edges = np.searchsorted(t, t[0] + t_sw * np.arange(count + 1))
    return np.mean([np.ptp(y[a:b + 1]) for a, b in zip(edges, edges[1:])])


def measure(p, wave):
    t, i_l = wave["time"], wave["i(lout)"]
    v_in, v_out, v_sw = wave["v(in)"], wave["v(out)"], wave["v(sw)"]
    i_c = (v_out - wave["v(cx)"]) / p.r_esr
    losses = {
        "highside channel": mean(t, (v_in - v_sw) * wave["i(vhs)"]),
        "lowside channel": mean(t, v_sw * wave["i(vls)"]),
        "inductor DCR": mean(t, p.r_dcr * i_l**2),
        "capacitor ESR": mean(t, p.r_esr * i_c**2),
        "body diodes": mean(t, (v_sw - v_in) * wave["i(vdh)"] - v_sw * wave["i(vdl)"]),
    }
    p_in = mean(t, -v_in * wave["i(vin)"])
    p_out = mean(t, v_out * (i_l - i_c))
    stored = (p.l_out * i_l**2 + p.c_out * wave["v(cx)"]**2) / 2
    p_stored = (stored[-1] - stored[0]) / (t[-1] - t[0])
    t_sw = 1 / p.fsw
    return dict(vout=mean(t, v_out), ripple_i=period_ripple(t, i_l, t_sw),
                ripple_v=period_ripple(t, v_out, t_sw), losses=losses,
                loss=p_in - p_stored - p_out, efficiency=p_out / (p_in - p_stored))


RESPONSE_WINDOW = 2e-3 


def frequency_response(p, op, source, freq, expected_gain, settle=5e-3):
    cycles = freq * RESPONSE_WINDOW
    if abs(cycles - round(cycles)) > 1e-9:
        raise ValueError("frequency must fit whole number of cycles in window")
    amplitude = min({"duty": 0.02, "vin": 1.0, "iload": 0.2}[source], 0.02 / abs(expected_gain))
    w = 2 * np.pi * freq
    duty_ac = amplitude if source == "duty" else 0.0
    t_stop = settle + RESPONSE_WINDOW
    gates = modulated_gates(p, lambda t: op.duty + duty_ac * np.sin(w * t), t_stop)
    wave = run(p, "frequency_response", f"response_{source}_{freq:g}Hz", gates=gates,
               iload=op.iout, f_ac=freq, t_stop=t_stop, t_record=settle,
               vin_ac=amplitude if source == "vin" else 0.0,
               iload_ac=amplitude if source == "iload" else 0.0, **initial_state(op))
    t, v = wave["time"], wave["v(out)"]
    phasor = 2 * mean(t, (v - mean(t, v)) * np.exp(-1j * w * t))
    return phasor / (-1j * amplitude)


def frequency_responses(p, op, jobs, workers=4):
    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(lambda job: frequency_response(p, op, *job), jobs))


def duty_line_step(p, op, duty_after, vin_after, position=0.0, t_step=8e-3, t_after=5e-3):
    t_step += position / p.fsw
    t_stop = t_step + t_after
    gates = modulated_gates(p, lambda t: np.where(t < t_step, op.duty, duty_after), t_stop)
    wave = run(p, "duty_line_step", f"duty_line_step_{position:g}", gates=gates, iload=op.iout,
               vin_after=vin_after, t_step=t_step, t_stop=t_stop,
               t_record=t_step - 0.5e-3, **initial_state(op))
    return wave | {"time": wave["time"] - t_step}


def duty_line_steps(p, op, duty_after, vin_after, t, count=8, workers=4):
    positions = (np.arange(count) + 0.5) / count

    def one(position):
        wave = duty_line_step(p, op, duty_after, vin_after, position)
        return period_average(wave["time"], wave["v(out)"], 1 / p.fsw, t)
    with ThreadPoolExecutor(workers) as pool:
        return np.array(list(pool.map(one, positions)))


def replay_load_step(p, op, duties, t_step):
    """Drive the circuit with a recorded duty sequence, one value per period."""
    duties = np.asarray(duties)

    def latched(t):
        # Rounding must not move an edge computed at a period boundary back a period.
        k = np.floor(t * p.fsw + 1e-9).astype(int)
        return duties[np.minimum(k, len(duties) - 1)]

    t_stop = len(duties) / p.fsw
    return run(p, "load_step_replay", "load_step_replay", t_step=t_step, t_stop=t_stop,
               gates=modulated_gates(p, latched, t_stop), **initial_state(op))


def edge_source(name, node, intervals, half_edge=1e-9):
    pairs = "\n".join(f"+ {t:.13e} {v}" for on, off in intervals
                      for t, v in ((on - half_edge, 0), (on + half_edge, 1),
                                   (off - half_edge, 1), (off + half_edge, 0)))
    return f"{name} {node} 0 PWL(0 0\n{pairs})\n"


def step_source(name, node, profile, t_edge):
    pairs = [f"0 {profile[0][1]}"]
    for (_, before), (t, after) in zip(profile, profile[1:]):
        pairs += [f"{t:.13e} {before}", f"{t + t_edge:.13e} {after}"]
    return f"{name} {node} 0 PWL({' '.join(pairs)})\n"


def replay_scenario(p, scenario, edges, name):
    current = [(t, i) for t, i, _ in scenario.load]
    conductance = [(t, g) for t, _, g in scenario.load]
    sources = (edge_source("Vgh", "gh", edges["gh"]) + edge_source("Vgl", "gl", edges["gl"])
               + step_source("Vin", "in", scenario.vin, 1e-9)
               + step_source("Viset", "iset", current, 1e-9)
               + step_source("Vgset", "gset", conductance, 1e-9))
    return run(p, "scenario_replay", f"scenario_{name}", gates=sources,
               t_stop=scenario.periods / p.fsw, il_init=scenario.initial[0],
               vc_init=scenario.initial[1])
