import numpy as np
from .power_stage import diode_drop


class _Circuit:
    def __init__(self, p, r_series):
        self.p = p
        self.a = np.array([[-(r_series + p.r_esr) / p.l_out, -1 / p.l_out],
                           [1 / p.c_out, 0.0]])
        self.a_inv = np.linalg.inv(self.a)
        self.poles, self.vectors = np.linalg.eig(self.a)
        self.vectors_inv = np.linalg.inv(self.vectors)
    def advance(self, x, v_source, iload, t):
        b = np.array([(v_source + self.p.r_esr * iload) / self.p.l_out,
                      -iload / self.p.c_out])
        settled = -self.a_inv @ b
        modes = self.vectors_inv @ (x - settled)
        return settled + ((np.exp(np.outer(t, self.poles)) * modes) @ self.vectors.T).real

def simulate(p, controller, periods, x0, duty0, vin, iload, points=6):
    t_sw = 1 / p.fsw
    channel, diode = _Circuit(p, p.r_on + p.r_dcr), _Circuit(p, p.r_dcr)
    changes = np.array(sorted({t for t, _ in vin + iload}))

    def value(profile, t):
        return [v for start, v in profile if start <= t + 1e-15][-1]

    x, duty = np.array(x0, float), duty0
    times, states, loads, duties = [], [], [], []
    for k in range(periods):
        start = k * t_sw
        sample = x[1] + p.r_esr * (x[0] - value(iload, start))
        next_duty = controller(sample)
        edges = np.array([0, p.t_dead, duty * t_sw, duty * t_sw + p.t_dead, t_sw]) + start
        for kind, (t0, t1) in enumerate(zip(edges, edges[1:])):
            inner = changes[(changes > t0 + 1e-15) & (changes < t1 - 1e-15)]
            cuts = np.concatenate([[t0], inner, [t1]])
            for a, b in zip(cuts, cuts[1:]):
                supply, load = value(vin, a), value(iload, a)
                if kind in (0, 2):
                    drop = diode_drop(p, abs(x[0]))
                    v = -drop if x[0] > 0 else supply + drop
                    circuit = diode
                else:
                    v, circuit = (supply if kind == 1 else 0.0), channel
                t = np.linspace(0, b - a, points)
                path = circuit.advance(x, v, load, t)
                x = path[-1]
                times.append(a + t)
                states.append(path)
                loads.append(np.full(points, load))
        duties.append(duty)
        duty = next_duty
    states, loads = np.concatenate(states), np.concatenate(loads)
    vout = states[:, 1] + p.r_esr * (states[:, 0] - loads)
    return dict(time=np.concatenate(times), vout=vout, il=states[:, 0],
                duty=np.array(duties))
