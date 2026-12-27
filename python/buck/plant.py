from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import brentq

from .power_stage import diode_drop

OFF_CHUNK = 0.5e-6


class Network:
    def __init__(self, p, r_series, current, conductance):
        g = 1 / (1 + p.r_esr * conductance)
        self.l_out = p.l_out
        self.a = np.array([[-(r_series + p.r_esr * g) / p.l_out, -g / p.l_out],
                           [g / p.c_out, -conductance * g / p.c_out]])
        self.b = np.array([p.r_esr * g * current / p.l_out, -g * current / p.c_out])
        self.a_inv = np.linalg.inv(self.a)
        self.poles, self.vectors = np.linalg.eig(self.a)
        self.vectors_inv = np.linalg.inv(self.vectors)
        self.v_gain = g
        self.current, self.r_esr = current, p.r_esr
        self.decay = self.a[1, 1]

    def path(self, x, v_source, t):
        settled = -self.a_inv @ (self.b + np.array([v_source / self.l_out, 0.0]))
        modes = self.vectors_inv @ (x - settled)
        return settled + ((np.exp(np.outer(t, self.poles)) * modes) @ self.vectors.T).real

    def idle_path(self, x, t):
        if self.decay == 0:
            v = x[1] + self.b[1] * t
        else:
            settled = -self.b[1] / self.decay
            v = settled + (x[1] - settled) * np.exp(self.decay * t)
        return np.column_stack([np.zeros_like(t), v])

    def output(self, states):
        return self.v_gain * (states[:, 1] + self.r_esr * (states[:, 0] - self.current))


@dataclass
class Plant:
    p: object
    vin: list
    load: list
    x: np.ndarray = field(default_factory=lambda: np.zeros(2))
    comparator: bool = True
    points: int = 5

    def __post_init__(self):
        self.x = np.array(self.x, float)
        self.k = 0
        self.tripped = False
        self.changes = np.array(sorted({row[0] for row in self.vin + self.load}))
        self.networks = {}
        self.times, self.vout, self.il = [], [], []
        self.edges = {"gh": [], "gl": []}

    @staticmethod
    def value(profile, t):
        return [row[1:] for row in profile if row[0] <= t + 1e-15][-1]

    def network(self, r_series, t):
        key = (r_series, *self.value(self.load, t))
        if key not in self.networks:
            self.networks[key] = Network(self.p, *key)
        return self.networks[key]

    def sample(self):
        t = self.k / self.p.fsw
        network = self.network(self.p.r_on + self.p.r_dcr, t)
        return network.output(self.x[None])[0], self.value(self.vin, t)[0], self.x[0]

    def record(self, start, t, states, network):
        self.x = states[-1]
        self.times.append(start + t)
        self.il.append(states[:, 0])
        self.vout.append(network.output(states))

    def conduct(self, start, stop, high):
        network = self.network(self.p.r_on + self.p.r_dcr, start)
        source = self.value(self.vin, start)[0] if high else 0.0
        t = np.linspace(0, stop - start, self.points)
        states = network.path(self.x, source, t)
        if high and self.comparator and not self.tripped and states[-1, 0] > self.p.il_trip:
            crossing = 0.0
            if self.x[0] < self.p.il_trip:
                crossing = brentq(lambda s: network.path(self.x, source, np.array([s]))[0, 0]
                                  - self.p.il_trip, 0, t[-1])
            self.tripped = True
            end = min(crossing + self.p.trip_delay, t[-1])
            t = np.linspace(0, end, self.points)
            states = network.path(self.x, source, t)
        self.record(start, t, states, network)
        if self.comparator and self.vout[-1].max() > self.p.vout_trip:
            self.tripped = True
        return start + t[-1]

    def freewheel(self, start, stop):
        while stop - start > 1e-15:
            network = self.network(self.p.r_dcr, start)
            span = min(OFF_CHUNK, stop - start)
            current = self.x[0]
            if current == 0:
                t = np.linspace(0, span, self.points)
                self.record(start, t, network.idle_path(self.x, t), network)
                start += span
                continue
            drop = diode_drop(self.p, abs(current))
            source = -drop if current > 0 else self.value(self.vin, start)[0] + drop
            t = np.linspace(0, span, self.points)
            states = network.path(self.x, source, t)
            if states[-1, 0] * current <= 0:
                span = brentq(lambda s: network.path(self.x, source, np.array([s]))[0, 0],
                              0, span)
                t = np.linspace(0, span, self.points)
                states = network.path(self.x, source, t)
                states[-1, 0] = 0.0
            self.record(start, t, states, network)
            start += span

    def split(self, start, stop):
        inner = self.changes[(self.changes > start + 1e-15) & (self.changes < stop - 1e-15)]
        cuts = np.concatenate([[start], inner, [stop]])
        return zip(cuts, cuts[1:])

    def switch(self, gate, start, stop):
        for a, b in self.split(start, stop):
            end = self.conduct(a, b, gate == "gh")
            if self.tripped:
                self.edges[gate].append((start, end))
                return end
        self.edges[gate].append((start, stop))
        return stop

    def off(self, start, stop):
        for a, b in self.split(start, stop):
            self.freewheel(a, b)

    def period(self, duty, gates_on):
        p, t_sw = self.p, 1 / self.p.fsw
        start, stop = self.k * t_sw, (self.k + 1) * t_sw
        self.k += 1
        if not gates_on or self.tripped:
            self.off(start, stop)
            return
        self.off(start, start + p.t_dead)
        end = self.switch("gh", start + p.t_dead, start + duty * t_sw)
        if self.tripped:
            self.off(end, stop)
            return
        self.off(end, end + p.t_dead)
        self.switch("gl", end + p.t_dead, stop)

    def waveforms(self):
        return dict(time=np.concatenate(self.times), vout=np.concatenate(self.vout),
                    il=np.concatenate(self.il))
