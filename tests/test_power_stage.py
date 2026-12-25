"""Hand-derived equations checked by exact numerics and by switching simulation.

Tolerances come from the size of the neglected terms, see docs/power_stage.md.
"""

import control
import numpy as np
import pytest

from buck import params, spice
from buck import power_stage as ps

P = params.load()
# Chosen away from about 0.31 A, where the valley current crosses zero inside the
# dead time and neither branch of the dead-time formula applies.
POINTS = [(12.0, 0.1), (12.0, 1.0), (12.0, 2.0),
          (10.0, 1.0), (10.0, 2.0), (14.0, 1.0), (14.0, 2.0)]


@pytest.fixture(scope="module")
def simulated():
    results = spice.steady_states(P, POINTS)
    return {pt: (op, spice.measure(P, w)) for pt, (op, w) in zip(POINTS, results)}


@pytest.fixture(scope="module")
def stepped():
    return spice.load_step(P)


@pytest.mark.parametrize("esr", [0.0, 5e-3, 10e-3, 30e-3])
def test_ripple_formula_against_numerical_integration(esr):
    p = params.load(r_esr=esr)
    t_on, t_off, di = 4.2e-6, 5.8e-6, 0.62
    t = np.linspace(0, t_on + t_off, 200_001)
    i = np.interp(t, [0, t_on, t_on + t_off], [-di / 2, di / 2, -di / 2])
    q = np.concatenate([[0], np.cumsum((i[1:] + i[:-1]) / 2 * np.diff(t))])
    v = p.r_esr * i + q / p.c_out
    assert ps.output_ripple(p, di, t_on, t_off) == pytest.approx(np.ptp(v), rel=1e-6)


def test_load_step_formula_against_state_space():
    r_loop = P.r_on + P.r_dcr + P.r_esr
    a = [[-r_loop / P.l_out, -1 / P.l_out], [1 / P.c_out, 0]]
    b = [[P.r_esr / P.l_out], [-1 / P.c_out]]
    system = control.ss(a, b, [[P.r_esr, 1]], [[-P.r_esr]])
    t = np.linspace(0, 5e-3, 5001)
    expected = control.step_response(system, t).outputs
    assert np.max(np.abs(ps.open_loop_load_step(P, t, 1.0) - expected)) < 1e-9


@pytest.mark.parametrize("point", POINTS)
def test_output_voltage(simulated, point):
    # Timing resolved to a tenth of the 2 ns gate edge is 0.24 mV per edge at 12 V;
    # 2 mV covers all four edges with a margin of two.
    _, sim = simulated[point]
    assert sim["vout"] == pytest.approx(P.vout_ref, abs=2e-3)


@pytest.mark.parametrize("point", POINTS)
def test_ripple(simulated, point):
    # Neglected: exponential curvature, of order R*T/(2L) = 0.5 %.
    op, sim = simulated[point]
    assert sim["ripple_i"] == pytest.approx(op.ripple_i, rel=0.01)
    assert sim["ripple_v"] == pytest.approx(op.ripple_v, rel=0.01)


@pytest.mark.parametrize("point", POINTS)
def test_losses(simulated, point):
    # The dead-time formula freezes the current at its edge value while it moves
    # by up to t_dead/t_off = 2 %, more at light load, so 0.2 mW absolute as well.
    op, sim = simulated[point]
    for name, expected in op.losses.items():
        assert sim["losses"][name] == pytest.approx(expected, rel=0.02, abs=2e-4), name


@pytest.mark.parametrize("point", POINTS)
def test_simulated_energy_balance(simulated, point):
    # Terminal power, less the change in stored energy, must equal the separately
    # measured element losses.
    _, sim = simulated[point]
    total = sum(sim["losses"].values())
    assert sim["loss"] == pytest.approx(total, rel=0.01, abs=1e-4)


def test_open_loop_load_step(stepped):
    op, wave = stepped
    t_sw = 1 / P.fsw
    t = np.linspace(-0.2e-3, 4.5e-3, 2000)
    simulated_v = spice.period_average(wave["time"], wave["v(out)"], t_sw, t)
    fine = np.linspace(-0.4e-3, 4.9e-3, 200_001)
    model = op.vout + ps.open_loop_load_step(P, fine, P.i_high - P.i_low)
    model_v = spice.period_average(fine, model, t_sw, t)
    # Diode dynamic resistance shifts the damping by 0.2 %; 2 % of peak leaves
    # room for the load edge falling at one particular point of the period.
    peak = np.max(op.vout - model_v)
    assert np.max(np.abs(simulated_v - model_v)) < 0.02 * peak


def test_load_step_limit_is_physically_reachable():
    limits = ps.load_step_limits(P)
    assert limits.physical_floor < limits.deviation
    assert limits.band < limits.deviation
