"""Hand-derived steady-state, loss, and open-loop transient equations.

Derivations and validity limits are in docs/power_stage.md. Nothing here uses
simulation output, so these results are an independent check on the netlists.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq

THERMAL_VOLTAGE = 1.380649e-23 * 300.15 / 1.602176634e-19  # SPICE default, 27 C


def diode_drop(p, current):
    return p.d_n * THERMAL_VOLTAGE * np.log1p(current / p.d_is) + current * p.d_rs


@dataclass(frozen=True)
class OperatingPoint:
    vin: float
    iout: float
    vout: float
    duty: float
    ripple_i: float
    i_valley: float
    i_peak: float
    ripple_v: float
    losses: dict

    @property
    def loss(self):
        return sum(self.losses.values())

    @property
    def efficiency(self):
        pout = self.vout * self.iout
        return pout / (pout + self.loss)


def output_ripple(p, ripple_i, t_on, t_off):
    """Exact peak-to-peak ripple of a series R-C fed by a triangular current.

    The capacitor voltage is equal at the valley and the peak of the current, so
    if the ESR term is steep enough to keep v(t) monotonic between those points
    the ripple is ESR * ripple_i. Otherwise a parabola bulges past the end point.
    """
    tau = p.r_esr * p.c_out

    def overshoot(t):
        # Extremum of the parabola beyond the edge value, zero if monotonic.
        excess = max(t / 2 - tau, 0.0)
        return ripple_i * excess**2 / (2 * p.c_out * t)

    return ripple_i * p.r_esr + overshoot(t_on) + overshoot(t_off)


def operating_point(p, vin, iout, vout=None):
    """Solve volt-second balance for the duty that yields vout, then the losses."""
    vout = p.vout_ref if vout is None else vout
    t_sw = 1 / p.fsw
    delta = p.t_dead * p.fsw

    def waveform(duty):
        # With the valley current negative, the high-side body diode already
        # holds the switch node up during the rising-edge dead time.
        ideal_ripple = vout * (1 - vout / vin) * t_sw / p.l_out
        reversed_valley = iout < ideal_ripple / 2
        d_hs, d_ls = duty - delta, 1 - duty - delta
        t_up = duty * t_sw if reversed_valley else d_hs * t_sw
        ripple = (vin - iout * (p.r_on + p.r_dcr) - vout) * t_up / p.l_out
        valley, peak = iout - ripple / 2, iout + ripple / 2
        v_rise = (vin + diode_drop(p, abs(valley)) if reversed_valley
                  else -diode_drop(p, abs(valley)))
        v_fall = -diode_drop(p, peak)
        v_sw = (d_hs * (vin - iout * p.r_on) - d_ls * iout * p.r_on
                + delta * (v_rise + v_fall))
        return v_sw, ripple, valley, peak, d_hs, d_ls, t_up

    duty = brentq(lambda d: waveform(d)[0] - iout * p.r_dcr - vout,
                  2 * delta, 1 - 2 * delta, xtol=1e-14)
    _, ripple, valley, peak, d_hs, d_ls, t_up = waveform(duty)
    i_sq = iout**2 + ripple**2 / 12
    losses = {
        "high-side channel": p.r_on * d_hs * i_sq,
        "low-side channel": p.r_on * d_ls * i_sq,
        "inductor DCR": p.r_dcr * i_sq,
        "capacitor ESR": p.r_esr * ripple**2 / 12,
        "body diodes": delta * (diode_drop(p, abs(valley)) * abs(valley)
                                + diode_drop(p, peak) * peak),
    }
    return OperatingPoint(vin, iout, vout, duty, ripple, valley, peak,
                          output_ripple(p, ripple, t_up, t_sw - t_up), losses)


def open_loop_load_step(p, t, delta_i):
    """Output deviation of the averaged converter after a load step at t = 0."""
    r_series = p.r_on + p.r_dcr
    r_loop = r_series + p.r_esr
    alpha = r_loop / (2 * p.l_out)
    w_d = np.sqrt(1 / (p.l_out * p.c_out) - alpha**2)
    # Error current e = i_L - delta_i, from e(0) = -delta_i, e'(0) = ESR*delta_i/L.
    a = -delta_i
    b = (p.r_esr * delta_i / p.l_out + alpha * a) / w_d
    decay = np.exp(-alpha * np.maximum(t, 0))
    cos, sin = np.cos(w_d * t), np.sin(w_d * t)
    e = decay * (a * cos + b * sin)
    de = decay * ((b * w_d - alpha * a) * cos - (a * w_d + alpha * b) * sin)
    v = -r_series * delta_i - p.l_out * de - r_series * e
    return np.where(t < 0, 0.0, v)


@dataclass(frozen=True)
class LoadStepLimits:
    deviation: float
    settling_time: float
    band: float
    physical_floor: float


def load_step_limits(p, vin=None):
    """Regulation limits for the load step implied by the target crossover."""
    vin = p.vin_min if vin is None else vin
    delta_i = p.i_high - p.i_low
    w_c = 2 * np.pi * p.f_cross
    w_0 = 1 / np.sqrt(p.l_out * p.c_out)
    deviation = delta_i * (1 / (w_c * p.c_out) + p.r_esr)
    band = p.settle_band * p.vout_ref
    # Closed-loop poles settle near the compensator zeros, a pair at w_0.
    x = brentq(lambda x: (1 + x) * np.exp(-x) - band / deviation, 1e-9, 50)
    # One and a half periods of sampling, computation, and PWM delay.
    settling = x / w_0 + 1.5 / p.fsw

    # No controller can beat full duty: the deficit falls at (vin - vout)/L.
    slope = (vin - p.vout_ref) / p.l_out
    t = np.linspace(0, delta_i / slope, 2001)
    floor = np.max(p.r_esr * (delta_i - slope * t)
                   + (delta_i * t - slope * t**2 / 2) / p.c_out)
    return LoadStepLimits(deviation, settling, band, floor)
