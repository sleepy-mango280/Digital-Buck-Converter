import control
import numpy as np
import pytest

from buck import closed_loop, params, spice
from buck import compensator as co
from buck import power_stage as ps
from buck import state_feedback as sf

P = params.load()
VINS = (P.vin_min, P.vin_nom, P.vin_max)
LAW = sf.design(P)
F = co.frequency_grid(P, 6000)
PLANT = co.sampled_plant(P, P.vin_nom, P.iout_max)
A, B = sf.regulator_model(PLANT)
Q = sf.regulator_weights(P, PLANT)


def make_law(op):
    return sf.Controller(P, LAW, op.duty)


def test_load_input_against_control_library():
    m = co.linearize(P, P.vin_nom, P.iout_max)
    sampled = control.sample_system(m.system("iload"), 1 / P.fsw, method="zoh")
    assert np.allclose(sf.load_input(P, P.vin_nom, P.iout_max), sampled.B[:, 0], rtol=1e-9)


def test_controllable_and_observable():
    assert np.linalg.matrix_rank(sf.controllability(A, B)) == 4
    assert sf.scaled_singular_values(sf.observability(LAW.a_est, LAW.c_est))[-1] > 1e-4


def test_load_and_supply_error_cannot_be_separated():
    a = np.eye(4)
    a[:3, :3], a[:3, 3] = LAW.a_est, LAW.b_est
    values = sf.scaled_singular_values(sf.observability(a, np.append(LAW.c_est, 0.0)))
    assert values[-1] < 1e-12


def test_regulator_gain_against_control_library():
    k = control.dlqr(A, B[:, None], Q, np.eye(1))[0][0]
    assert np.allclose(LAW.k, k, rtol=1e-6)


def test_riccati_solution_predicts_simulated_cost():
    x0 = np.array([0.5, 0.05, 0.02, 0.1])
    x, cost = x0, 0.0
    for _ in range(400):
        u = -LAW.k @ x
        cost += x @ Q @ x + u * u
        x = A @ x + B * u
    assert cost == pytest.approx(x0 @ LAW.regulator_cost @ x0, rel=1e-6)


def test_estimator_covariance_against_noisy_simulation():
    rng = np.random.default_rng(1)
    runs, periods = 4000, 800
    error = np.zeros((runs, 3))
    for _ in range(periods):
        noise = P.std_adc * rng.standard_normal(runs)
        error = error - np.outer(error @ LAW.c_est + noise, LAW.m)
        load = np.outer(rng.standard_normal(runs), [0, 0, P.std_load])
        duty = np.outer(P.std_duty * rng.standard_normal(runs), LAW.b_est)
        error = error @ LAW.a_est.T + load + duty
    measured = np.diag(error.T @ error / runs)
    assert np.allclose(measured, np.diag(LAW.covariance), rtol=0.1)


def test_separation_of_regulator_and_estimator_poles():
    closed = np.poly(np.linalg.eigvals(sf.closed_loop_matrix(P, P.vin_nom, P.iout_max, LAW)))
    regulator = np.poly(A - np.outer(B, LAW.k))
    estimator = np.poly(LAW.a_est @ (np.eye(3) - np.outer(LAW.m, LAW.c_est)))
    assert np.allclose(closed, np.polymul(regulator, estimator), atol=1e-9)


@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("iload", [0.5, P.iout_max])
def test_margins_and_stability(vin, iload):
    m = co.margins(F, sf.digital_loop(P, vin, iload, LAW, F))
    assert m.phase >= P.pm_min
    assert m.gain_db >= P.gm_min
    assert np.max(np.abs(np.linalg.eigvals(sf.closed_loop_matrix(P, vin, iload, LAW)))) < 1


def test_difference_equations_match_frequency_response():
    duty0 = ps.operating_point(P, P.vin_nom, P.iout_max).duty
    w = 2 * np.pi / 40
    k = np.arange(6000)
    law = sf.Controller(P, LAW, duty0)
    u = np.array([law(P.vout_ref + 1e-3 * np.sin(w * n)) for n in k])[-2000:]
    basis = np.exp(-1j * w * k[-2000:])
    gain = -(basis @ (u - u.mean())) / (basis @ (1e-3 * np.sin(w * k[-2000:])))
    assert gain == pytest.approx(LAW.response(np.exp(1j * w))[0], rel=1e-3)


@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("position", [0.05, 0.3, 0.55, 0.8])
@pytest.mark.parametrize("loads", [(P.i_low, P.i_high), (P.i_high, P.i_low)])
def test_load_step_limits(vin, position, loads):
    limits = ps.load_step_limits(P)
    metrics = closed_loop.load_step_with(P, make_law, vin, position, *loads)[-1]
    assert metrics["deviation"] < limits.deviation
    assert metrics["settling_time"] < limits.settling_time
    assert abs(metrics["final_error"]) < P.sse_max * P.vout_ref


def test_duty_replayed_in_ngspice():
    op, wave, t_step, t, average, metrics = closed_loop.load_step_with(P, make_law, P.vin_nom)
    replay = spice.replay_load_step(P, op, wave["duty"], t_step)
    v = spice.period_average(replay["time"], replay["v(out)"], 1 / P.fsw, t + t_step)
    assert np.max(np.abs(v - average)) < 0.02 * metrics["deviation"]
