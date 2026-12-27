from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm
from scipy.optimize import least_squares
from scipy.signal import lfilter, max_len_seq

from .compensator import sampled_plant
from .plant import Plant
from .power_stage import operating_point
from .software_loop import quantize


@dataclass(frozen=True)
class Record:
    duty: np.ndarray
    vout: np.ndarray
    il: np.ndarray
    vin: float
    duty_mean: float


@dataclass(frozen=True)
class Fit:
    theta: np.ndarray
    least_squares: np.ndarray
    history: np.ndarray
    least_squares_history: np.ndarray


def excite(p, plant_values, vin, iload, seed=1, noise=True):
    rng = np.random.default_rng(seed)
    op = operating_point(p, vin, iload)
    bits = max_len_seq(p.prbs_bits)[0] * 2.0 - 1
    signal = np.repeat(bits, p.prbs_hold)
    signal = np.concatenate([signal[-p.id_settle:], signal])
    duty = np.round((op.duty + p.prbs_amplitude * signal) * p.pwm_ticks) / p.pwm_ticks
    plant = Plant(plant_values, [(0.0, vin)], [(0.0, iload, 0.0)], (op.i_valley, op.vout))
    volts, amps = [], []
    for d in duty:
        v, _, i = plant.sample()
        if noise:
            v += p.std_adc * rng.standard_normal()
            i += p.std_il_adc * rng.standard_normal()
            v = quantize(p, v, p.vout_gain) * p.adc_vref / 2**p.adc_bits / p.vout_gain
            i = (quantize(p, i, p.il_gain, p.il_offset) * p.adc_vref / 2**p.adc_bits
                 - p.il_offset) / p.il_gain
        volts.append(v)
        amps.append(i)
        plant.period(d, True)
    return Record(duty, np.array(volts), np.array(amps), vin, op.duty)


def recursive_least_squares(regressors, output, instruments=None, initial=1e8):
    instruments = regressors if instruments is None else instruments
    count = regressors.shape[1]
    theta, covariance = np.zeros(count), initial * np.eye(count)
    history = np.empty_like(regressors)
    for k, (phi, z, y) in enumerate(zip(regressors, instruments, output)):
        pz = covariance @ z
        gain = pz / (1 + phi @ pz)
        theta = theta + gain * (y - phi @ theta)
        covariance = covariance - np.outer(gain, phi @ covariance)
        history[k] = theta
    return theta, history


def delayed(x, n):
    return np.concatenate([np.zeros(n), x[:-n]])


def regressors(y, u):
    return np.column_stack([-delayed(y, 1), -delayed(y, 2), delayed(u, 1), delayed(u, 2)])


def stable(a):
    roots = np.roots(a)
    return np.poly(roots / np.maximum(1, 1.01 * np.abs(roots))).real


def fit_transfer_function(y, u, skip, iterations=5):
    y, u = y - y[skip:].mean(), u - u[skip:].mean()
    y_scale, u_scale = y.std(), u.std()
    y, u = y / y_scale, u / u_scale
    unscale = np.array([1, 1, y_scale / u_scale, y_scale / u_scale])
    theta, history = recursive_least_squares(regressors(y, u)[skip:], y[skip:])
    plain, plain_history = theta * unscale, history * unscale
    for _ in range(iterations):
        a = stable([1, theta[0], theta[1]])
        model = lfilter([0, theta[2], theta[3]], a, u)
        y_f, u_f, model_f = (lfilter([1], a, s) for s in (y, u, model))
        theta, history = recursive_least_squares(
            regressors(y_f, u_f)[skip:], y_f[skip:], regressors(model_f, u_f)[skip:])
    return Fit(theta * unscale, plain, history * unscale, plain_history)


def resonance(p, theta):
    pole = np.log(np.roots([1, theta[0], theta[1]]).astype(complex)[0]) * p.fsw
    return abs(pole) / (2 * np.pi), -pole.real / abs(pole)


def transfer_coefficients(phi, gamma, c):
    trace = np.trace(phi)
    return np.array([-trace, np.linalg.det(phi), c @ gamma,
                     c @ (phi - trace * np.eye(2)) @ gamma])


def identify(p, record):
    voltage = fit_transfer_function(record.vout, record.duty, p.id_settle)
    current = fit_transfer_function(record.il, record.duty, p.id_settle)
    return voltage, current


def features(theta):
    root = np.log(np.roots([1, theta[0], theta[1]]).astype(complex)[0])
    return np.array([np.log(abs(root)), -root.real / abs(root), np.log(abs(theta[2])),
                     theta[3] / theta[2]])


def component_values(p, voltage, current, vin, duty):
    t_sw = 1 / p.fsw

    def coefficients(log_ratio):
        l_out, c_out, r_esr, r_series = np.exp(log_ratio) * start
        a = np.array([[-(r_series + r_esr) / l_out, -1 / l_out], [1 / c_out, 0.0]])
        gamma = expm(a * (1 - duty) * t_sw) @ np.array([vin * t_sw / l_out, 0.0])
        phi = expm(a * t_sw)
        return (transfer_coefficients(phi, gamma, np.array([r_esr, 1.0])),
                transfer_coefficients(phi, gamma, np.array([1.0, 0.0])))

    def residual(log_ratio):
        v, i = coefficients(log_ratio)
        return np.concatenate([(features(v) - target_v), (features(i) - target_i)])

    start = np.array([p.l_out, p.c_out, p.r_esr, p.r_on + p.r_dcr])
    target_v, target_i = features(voltage.theta), features(current.theta)
    solution = least_squares(residual, np.zeros(4), x_scale=0.1)
    return dict(zip(("l_out", "c_out", "r_esr", "r_series"), np.exp(solution.x) * start))
