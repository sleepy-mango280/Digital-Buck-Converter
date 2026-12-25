from dataclasses import dataclass

import control
import numpy as np
from scipy.integrate import solve_ivp

from .power_stage import THERMAL_VOLTAGE, diode_drop

INPUTS = ("duty", "vin", "iload")


def output_voltage(p, x, iload):
    return x[1] + p.r_esr * (x[0] - iload)


def derivative(p, x, u):
    i, _ = x
    duty, vin, iload = u
    delta = p.t_dead * p.fsw
    v_switch = ((duty - delta) * (vin - p.r_on * i)
                - (1 - duty - delta) * p.r_on * i
                - 2 * delta * diode_drop(p, i))
    v_out = output_voltage(p, x, iload)
    return np.array([(v_switch - p.r_dcr * i - v_out) / p.l_out,
                     (i - iload) / p.c_out])
def equilibrium(p, vin, iload, vout=None):
    vout = p.vout_ref if vout is None else vout
    delta = p.t_dead * p.fsw
    drop = (iload * (p.r_dcr + (1 - 2 * delta) * p.r_on)
            + 2 * delta * diode_drop(p, iload))
    return np.array([iload, vout]), np.array([delta + (vout + drop) / vin, vin, iload])


@dataclass(frozen=True)
class SmallSignal:
    a: np.ndarray
    b: np.ndarray
    c: np.ndarray
    d: np.ndarray
    r_series: float  
    x0: np.ndarray
    u0: np.ndarray

    def system(self, name=None):
        k = slice(None) if name is None else [INPUTS.index(name)]
        return control.ss(self.a, self.b[:, k], self.c, self.d[:, k])

    def response(self, name, freq):
        k = INPUTS.index(name)
        s = 2j * np.pi * np.atleast_1d(freq)
        return np.array([(self.c @ np.linalg.solve(sk * np.eye(2) - self.a, self.b[:, k])
                          + self.d[:, k])[0] for sk in s])


def linearize(p, vin, iload, vout=None):
    x0, u0 = equilibrium(p, vin, iload, vout)
    duty = u0[0]
    delta = p.t_dead * p.fsw
    r_diode = p.d_n * THERMAL_VOLTAGE / (iload + p.d_is) + p.d_rs
    r_series = p.r_dcr + (1 - 2 * delta) * p.r_on + 2 * delta * r_diode
    a = np.array([[-(r_series + p.r_esr) / p.l_out, -1 / p.l_out],
                  [1 / p.c_out, 0.0]])
    b = np.array([[vin / p.l_out, (duty - delta) / p.l_out, p.r_esr / p.l_out],
                  [0.0, 0.0, -1 / p.c_out]])
    c = np.array([[p.r_esr, 1.0]])
    d = np.array([[0.0, 0.0, -p.r_esr]])
    return SmallSignal(a, b, c, d, r_series, x0, u0)

def transfer_functions(p, model):
    s = control.tf("s")
    zero = 1 + s * p.r_esr * p.c_out
    den = (1 + s * (model.r_series + p.r_esr) * p.c_out + s**2 * p.l_out * p.c_out)
    duty, vin, _ = model.u0
    return dict(duty=vin * zero / den,
                vin=(duty - p.t_dead * p.fsw) * zero / den,
                iload=-(model.r_series + s * p.l_out) * zero / den)


def simulate(p, x0, inputs, t):
    def reversal(_, x):
        return x[0]
    reversal.terminal = True
    with np.errstate(invalid="ignore"):
        sol = solve_ivp(lambda _, x: derivative(p, x, inputs), (t[0], t[-1]), x0,
                        t_eval=t, rtol=1e-9, atol=1e-10, events=reversal,
                        max_step=1 / p.fsw)
    if sol.status != 0:
        raise ValueError("inductor current reversed; the dead-time model does not apply")
    return output_voltage(p, sol.y, inputs[2])
