from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from .averaged import linearize
from .compensator import sampled_plant
from .power_stage import operating_point


def load_input(p, vin, iload):
    m = linearize(p, vin, iload)
    block = np.zeros((3, 3))
    block[:2] = np.column_stack([m.a, m.b[:, 2]])
    return expm(block / p.fsw)[:2, 2]


def regulator_model(plant):
    a = np.zeros((4, 4))
    a[:2, :2] = plant.phi
    a[:2, 2] = plant.gamma
    a[3, :2] = plant.c
    a[3, 3] = 1
    return a, np.array([0.0, 0.0, 1.0, 0.0])


def estimator_model(p, plant, load):
    a = np.eye(3)
    a[:2, :2] = plant.phi
    a[:2, 2] = load
    return a, np.append(plant.gamma, 0.0), np.append(plant.c, -p.r_esr)


def controllability(a, b):
    return np.column_stack([np.linalg.matrix_power(a, k) @ b for k in range(len(a))])


def observability(a, c):
    return controllability(a.T, c).T


def scaled_singular_values(m):
    scale = np.linalg.norm(m, axis=0)
    return np.linalg.svd(m / np.where(scale > 0, scale, 1), compute_uv=False)


@dataclass(frozen=True)
class StateFeedback:
    k: np.ndarray
    m: np.ndarray
    a_est: np.ndarray
    b_est: np.ndarray
    c_est: np.ndarray
    regulator_cost: np.ndarray
    covariance: np.ndarray

    def realization(self):
        correct = np.eye(3) - np.outer(self.m, self.c_est)
        k = np.append(self.k[:2], 0.0)
        c = np.concatenate([-k @ correct, -self.k[2:]])
        d = -k @ self.m
        a = np.zeros((5, 5))
        a[:3, :3] = self.a_est @ correct
        a[:3, 3] = self.b_est
        a[3] = c
        a[4, 4] = 1
        b = np.concatenate([self.a_est @ self.m, [d, 1.0]])
        return a, b, c, d

    def response(self, z):
        a, b, c, d = self.realization()
        return -d - np.array([c @ np.linalg.solve(zk * np.eye(5) - a, b)
                              for zk in np.atleast_1d(z)])


def regulator_weights(p, plant):
    c = np.append(plant.c, [0.0, 0.0])
    return (np.outer(c, c) / p.dev_vout**2
            + np.diag([1 / p.dev_il**2, 0.0, 0.0, 1 / p.dev_integral**2]))


def process_noise(p, b_est):
    return p.std_duty**2 * np.outer(b_est, b_est) + np.diag([0.0, 0.0, p.std_load**2])


def design(p):
    plant = sampled_plant(p, p.vin_nom, p.iout_max)
    a, b = regulator_model(plant)
    s = solve_discrete_are(a, b[:, None], regulator_weights(p, plant), np.eye(1))
    k = b @ s @ a / (1 + b @ s @ b)
    a_est, b_est, c_est = estimator_model(p, plant, load_input(p, p.vin_nom, p.iout_max))
    r = p.std_adc**2
    x = solve_discrete_are(a_est.T, c_est[:, None], process_noise(p, b_est), np.array([[r]]))
    m = x @ c_est / (c_est @ x @ c_est + r)
    return StateFeedback(k, m, a_est, b_est, c_est, s, x)


def closed_loop_matrix(p, vin, iload, law):
    plant = sampled_plant(p, vin, iload)
    a, b, c, d = law.realization()
    full = np.zeros((7, 7))
    full[:2, :2] = plant.phi
    full[:2, 5] = plant.gamma
    full[2:, :2] = np.outer(b, plant.c)
    full[2:, 2:] = a
    return full


def digital_loop(p, vin, iload, law, freq):
    z = np.exp(2j * np.pi * freq / p.fsw)
    return sampled_plant(p, vin, iload).response(z) * law.response(z)


def steady_estimate(law, duty_change):
    lhs = np.vstack([law.a_est[:2] - np.diag([1.0, 1.0, 0.0])[:2], law.c_est])
    return np.linalg.solve(lhs, -np.append(law.b_est[:2] * duty_change, 0.0))


class Controller:
    def __init__(self, p, law, duty0):
        self.law, self.reference = law, p.vout_ref
        self.limits = p.duty_min, p.duty_max
        nominal = operating_point(p, p.vin_nom, p.iout_max)
        self.duty_nom, self.i_nom = nominal.duty, nominal.i_valley
        self.u = duty0 - self.duty_nom
        self.x = steady_estimate(law, self.u)
        self.q = -(self.u * (1 + law.k[2]) + law.k[:2] @ self.x[:2]) / law.k[3]
        self.current = []
        self.load = []

    def __call__(self, vout):
        law, y = self.law, vout - self.reference
        x = self.x + law.m * (y - law.c_est @ self.x)
        self.current.append(self.i_nom + x[0])
        self.load.append(x[2])
        u = -law.k[:2] @ x[:2] - law.k[2] * self.u - law.k[3] * self.q
        duty = min(max(self.duty_nom + u, self.limits[0]), self.limits[1])
        if duty == self.duty_nom + u:
            self.q += y
        self.x = law.a_est @ x + law.b_est * self.u
        self.u = duty - self.duty_nom
        return duty
