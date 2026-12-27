from types import SimpleNamespace

import numpy as np
import pytest

from buck import compensator as co
from buck import identification as idn
from buck import params
from buck import robustness as rb

P = params.load()
F = co.frequency_grid(P, 3000)
Z = np.exp(2j * np.pi * F / P.fsw)
B, A = co.design(P).discretize(1 / P.fsw)
PLANTS = ({}, dict(l_out=38e-6, c_out=180e-6, r_esr=45e-3),
          dict(l_out=56e-6, c_out=260e-6, r_esr=16e-3))


def true_coefficients(plant):
    exact = co.sampled_plant(plant, P.vin_nom, P.iout_max)
    return idn.transfer_coefficients(exact.phi, exact.gamma, exact.c)


def test_recursive_solution_matches_batch_least_squares():
    rng = np.random.default_rng(3)
    x = rng.standard_normal((500, 4))
    y = x @ [1.0, -2.0, 0.5, 3.0] + 0.1 * rng.standard_normal(500)
    theta, _ = idn.recursive_least_squares(x, y)
    assert np.allclose(theta, np.linalg.lstsq(x, y)[0], atol=1e-8)


@pytest.mark.parametrize("values", PLANTS)
def test_identification_from_noisy_samples(values):
    plant = params.load(**values)
    record = idn.excite(P, plant, P.vin_nom, P.iout_max, seed=5)
    voltage, current = idn.identify(P, record)
    found = idn.component_values(P, voltage, current, P.vin_nom, record.duty_mean)
    assert found["l_out"] == pytest.approx(plant.l_out, rel=0.01)
    assert found["c_out"] == pytest.approx(plant.c_out, rel=0.01)
    assert found["r_esr"] == pytest.approx(plant.r_esr, rel=0.05)
    assert found["r_series"] == pytest.approx(plant.r_on + plant.r_dcr, rel=0.02)

    true = true_coefficients(plant)
    c = co.digital_response(B, A, Z) / Z
    estimated, exact = (co.margins(F, c * np.polyval(t[2:], Z) / np.polyval([1, *t[:2]], Z))
                        for t in (voltage.theta, true))
    assert estimated.phase == pytest.approx(exact.phase, abs=0.5)
    assert estimated.gain_db == pytest.approx(exact.gain_db, abs=0.1)


def test_noise_biases_ordinary_least_squares():
    record = idn.excite(P, P, P.vin_nom, P.iout_max)
    voltage, _ = idn.identify(P, record)
    true = idn.resonance(P, true_coefficients(P))[1]
    assert idn.resonance(P, voltage.least_squares)[1] > 3 * true
    assert idn.resonance(P, voltage.theta)[1] == pytest.approx(true, rel=0.02)


def test_output_voltage_alone_cannot_give_component_values():
    k = 1.3
    a = np.array([[-(0.05 + P.r_esr) / P.l_out, -1 / P.l_out], [1 / P.c_out, 0]])
    scaled = np.array([[a[0, 0], a[0, 1] / k], [a[1, 0] * k, 0]])
    results = []
    for matrix, l_out, r_esr in ((a, P.l_out, P.r_esr), (scaled, P.l_out * k, P.r_esr * k)):
        phi = idn.expm(matrix / P.fsw)
        gamma = idn.expm(0.6 * matrix / P.fsw) @ [P.vin_nom / P.fsw / l_out, 0]
        results.append([idn.transfer_coefficients(phi, gamma, np.array(c))
                        for c in ([r_esr, 1.0], [1.0, 0.0])])
    assert np.allclose(results[0][0], results[1][0], rtol=1e-9)
    assert results[0][1][2] == pytest.approx(k * results[1][1][2], rel=1e-9)


def test_fast_loop_gain_matches_the_reference_model():
    plant = co.sampled_plant(P, P.vin_nom, P.iout_max)
    f = np.logspace(1, 4.6, 40)
    z = np.exp(2j * np.pi * f / P.fsw)
    expected = co.digital_loop(P, P.vin_nom, P.iout_max, B, A, f)
    assert np.allclose(rb.loop(plant, B, A, z), expected, rtol=1e-9)


def test_samples_are_reproducible_and_within_tolerance():
    first, second = rb.samples(P, 200, seed=4), rb.samples(P, 200, seed=4)
    assert [u.values for u in first] == [u.values for u in second]
    for unit in first:
        for name, value in unit.values.items():
            assert abs(value / getattr(P, name) - 1) <= getattr(P, f"tol_{name}")
        assert P.vin_min <= unit.vin <= P.vin_max


def test_yield_interval_against_exact_values():
    share, low, high = rb.yield_interval(8, 10)
    assert share == 0.8
    assert low == pytest.approx(0.4439, abs=1e-4)
    assert high == pytest.approx(0.9748, abs=1e-4)
    assert rb.yield_interval(10, 10)[2] == 1


def test_every_sampled_unit_is_stable():
    for unit in rb.samples(P, 1000, seed=9):
        plant = co.sampled_plant(unit.plant, unit.vin, unit.iload)
        assert np.max(np.abs(co.closed_loop_poles(plant, co.feedforward(P, B, unit.vin), A))) < 1


def test_calibration_restores_the_design_crossover():
    values = dict(l_out=38e-6, c_out=180e-6, r_esr=45e-3)
    unit = SimpleNamespace(plant=params.load(**values), vin=P.vin_nom, iload=P.iout_max)
    before = rb.margins(P, unit, B, A, F, Z)
    after = rb.margins(P, unit, *rb.calibrated(P, values).discretize(1 / P.fsw), F, Z)
    assert before.f_cross > 1.1 * P.f_cross_design
    assert after.f_cross == pytest.approx(P.f_cross_design, rel=0.02)
