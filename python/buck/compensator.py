from dataclasses import dataclass
import numpy as np
from scipy.linalg import expm
from .averaged import linearize

@dataclass(frozen=True)
class Compensator:
    gain: float
    f_zero: float
    zeta: float
    f_pole: float

    def response(self, s):
        wz, wp = 2 * np.pi * self.f_zero, 2 * np.pi * self.f_pole
        return (self.gain * (1 + 2 * self.zeta * s / wz + (s / wz)**2)
                / (s * (1 + s / wp)))

    def discretize(self, t_sw, prewarp=None):
        wz, wp = 2 * np.pi * self.f_zero, 2 * np.pi * self.f_pole
        k = 2 / t_sw
        if prewarp:
            w = 2 * np.pi * prewarp
            k = w / np.tan(w * t_sw / 2)
        up, down = np.array([1.0, -1.0]), np.array([1.0, 1.0])
        second, mixed, zeroth = (np.convolve(up, up) * k**2, np.convolve(up, down) * k,
                                 np.convolve(down, down))
        b = self.gain * (second / wz**2 + 2 * self.zeta / wz * mixed + zeroth)
        a = second / wp + mixed
        return b / a[0], a / a[0]

def digital_response(b, a, z):
    return np.polyval(b, z) / np.polyval(a, z)

@dataclass(frozen=True)
class SampledPlant:
    phi: np.ndarray
    gamma: np.ndarray
    c: np.ndarray

    def response(self, z):
        eye = np.eye(2)
        g = [self.c @ np.linalg.solve(zk * eye - self.phi, self.gamma)
             for zk in np.atleast_1d(z)]
        return np.array(g) / z

def sampled_plant(p, vin, iload):
    m = linearize(p, vin, iload)
    t_sw = 1 / p.fsw
    gamma = expm(m.a * (1 - m.u0[0]) * t_sw) @ m.b[:, 0] * t_sw
    return SampledPlant(expm(m.a * t_sw), gamma, m.c[0])

def averaged_loop(p, vin, iload, comp, freq, delay=1.5):
    s = 2j * np.pi * freq
    return (linearize(p, vin, iload).response("duty", freq) * comp.response(s)
            * np.exp(-s * delay / p.fsw))

def design(p, f_cross=None, f_zero=None, zeta=None, f_pole=None):
    f_cross, f_zero = f_cross or p.f_cross_design, f_zero or p.f_zero
    zeta, f_pole = zeta or p.zeta_zero, f_pole or p.f_pole
    unit = Compensator(1.0, f_zero, zeta, f_pole)
    level = abs(averaged_loop(p, p.vin_nom, p.iout_max, unit, np.array([f_cross]))[0])
    return Compensator(1 / level, f_zero, zeta, f_pole)

@dataclass(frozen=True)
class Margins:
    f_cross: float
    phase: float
    gain_db: float
    f_phase_cross: float
    peak_sensitivity: float
    peak_complementary: float

def frequency_grid(p, count=20000):
    return np.logspace(1, np.log10(p.fsw / 2 * 0.99999), count)

def margins(freq, loop):
    mag = np.log(np.abs(loop))
    phase = np.unwrap(np.angle(loop))
    phase -= 2 * np.pi * np.round((phase[0] + np.pi / 2) / (2 * np.pi))
    def crossings(y):
        k = np.nonzero(np.diff(np.sign(y)))[0]
        w = y[k] / (y[k] - y[k + 1])
        return k, w
    def at(y, k, w):
        return y[k] + w * (y[k + 1] - y[k])
    k, w = crossings(mag)
    pm = np.degrees(at(phase, k, w)) + 180
    worst = np.argmin(np.abs(pm))
    kp, wp = crossings(phase + np.pi)
    if len(kp):
        gm = -20 / np.log(10) * at(mag, kp, wp)
        g = np.argmin(np.abs(gm))
        gain_db, f_pc = gm[g], at(freq, kp, wp)[g]
    else:
        gain_db, f_pc = np.inf, np.nan
    return Margins(at(freq, k, w)[worst], pm[worst], gain_db, f_pc,
                   np.max(np.abs(1 / (1 + loop))), np.max(np.abs(loop / (1 + loop))))

def closed_loop_poles(plant, b, a):
    den = np.poly(plant.phi)
    num = np.poly(plant.phi - np.outer(plant.gamma, plant.c)) - den
    return np.roots(np.polyadd(np.polymul(np.append(den, 0), a), np.polymul(num, b)))

def feedforward(p, b, vin):
    return b * p.vin_nom / vin

def digital_loop(p, vin, iload, b, a, freq):
    z = np.exp(2j * np.pi * freq / p.fsw)
    return sampled_plant(p, vin, iload).response(z) * digital_response(b, a, z)


class DifferenceEquation:
    def __init__(self, b, a, reference, duty0, d_min=0.0, d_max=1.0):
        self.b, self.a = b, a
        self.reference, self.limits = reference, (d_min, d_max)
        self.e = [0.0, 0.0]
        self.u = [duty0, duty0]
    def __call__(self, vout):
        e = self.reference - vout
        u = (self.b[0] * e + self.b[1] * self.e[0] + self.b[2] * self.e[1]
             - self.a[1] * self.u[0] - self.a[2] * self.u[1])
        u = min(max(u, self.limits[0]), self.limits[1])
        self.e = [e, self.e[0]]
        self.u = [u, self.u[0]]
        return u
