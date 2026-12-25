import control
import numpy as np
import pytest

from buck import averaged, params, spice
from buck import power_stage as ps

P = params.load()
MODEL = averaged.linearize(P, P.vin_nom, P.iout_max)
FREQUENCIES = (500.0, 1500.0, 5000.0, 30000.0)
JOBS = [(source, f, MODEL.response(source, f)[0])
        for source in averaged.INPUTS for f in FREQUENCIES]


@pytest.fixture(scope="module")
def measured():
    op = ps.operating_point(P, P.vin_nom, P.iout_max)
    return dict(zip([j[:2] for j in JOBS], spice.frequency_responses(P, op, JOBS)))


@pytest.mark.parametrize("vin", [10.0, 12.0, 14.0])
@pytest.mark.parametrize("iload", [0.5, 1.0, 2.0])
def test_equilibrium(vin, iload):
    x0, u0 = averaged.equilibrium(P, vin, iload)
    assert np.allclose(averaged.derivative(P, x0, u0), 0, atol=1e-6)
    assert u0[0] == pytest.approx(ps.operating_point(P, vin, iload).duty, abs=1e-4)


@pytest.mark.parametrize("vin", [10.0, 12.0, 14.0])
@pytest.mark.parametrize("iload", [0.5, 2.0])
def test_jacobians_against_complex_step(vin, iload):
    m = averaged.linearize(P, vin, iload)
    h = 1e-30

    def column(k, wrt_state):
        x, u = m.x0.astype(complex), m.u0.astype(complex)
        (x if wrt_state else u)[k] += 1j * h
        return averaged.derivative(P, x, u).imag / h, averaged.output_voltage(P, x, u[2]).imag / h

    for k in range(2):
        dx, dy = column(k, True)
        assert np.allclose(dx, m.a[:, k], rtol=1e-10)
        assert dy == pytest.approx(m.c[0, k], rel=1e-10)
    for k in range(3):
        dx, dy = column(k, False)
        assert np.allclose(dx, m.b[:, k], rtol=1e-10)
        assert dy == pytest.approx(m.d[0, k], rel=1e-10)


@pytest.mark.parametrize("source", averaged.INPUTS)
def test_transfer_functions_against_state_space(source):
    f = np.logspace(0, 5, 200)
    closed_form = averaged.transfer_functions(P, MODEL)[source](2j * np.pi * f)
    assert np.allclose(closed_form, MODEL.response(source, f), rtol=1e-9)
    via_control = MODEL.system(source)(2j * np.pi * f)
    assert np.allclose(via_control, MODEL.response(source, f), rtol=1e-9)


@pytest.mark.parametrize("source", averaged.INPUTS)
@pytest.mark.parametrize("freq", FREQUENCIES)
def test_frequency_response_against_switching_circuit(measured, source, freq):
    ratio = measured[source, freq] / MODEL.response(source, freq)[0]
    assert abs(ratio) == pytest.approx(1, abs=0.02)
    assert np.degrees(np.angle(ratio)) == pytest.approx(0, abs=1.5)


def test_current_reversal_is_rejected():
    x0, u0 = averaged.equilibrium(P, P.vin_nom, 1.0)
    with pytest.raises(ValueError, match="reversed"):
        averaged.simulate(P, x0, u0 - [0.1, 0, 0], np.linspace(0, 1e-3, 10))


def test_large_step_needs_the_nonlinear_model():
    op = ps.operating_point(P, P.vin_nom, P.iout_max)
    duty_step, vin_step = -0.05, 2.0
    t = np.linspace(0, 4.5e-3, 1000)
    inside = t > 1 / P.fsw  
    v_sim = spice.duty_line_steps(P, op, op.duty + duty_step, op.vin + vin_step, t).mean(axis=0)
    x0, u0 = averaged.equilibrium(P, op.vin, op.iout)
    v_nonlinear = averaged.simulate(P, x0, u0 + [duty_step, vin_step, 0], t)
    v_linear = P.vout_ref + control.forced_response(
        MODEL.system(), t, np.outer([duty_step, vin_step, 0], np.ones_like(t))).outputs.ravel()
    swing = np.max(np.abs(v_sim - P.vout_ref))
    assert np.max(np.abs(v_sim - v_nonlinear)[inside]) < 0.02 * swing
    missing = np.mean((v_sim - v_linear)[t > 3e-3])
    assert missing == pytest.approx(duty_step * vin_step, rel=0.1)
