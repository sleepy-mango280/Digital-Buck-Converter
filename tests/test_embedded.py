import numpy as np
import pytest

from buck import closed_loop, embedded, params
from buck import compensator as co
from buck import power_stage as ps

P = params.load()
B, A = co.design(P).discretize(1 / P.fsw)
F = co.frequency_grid(P, 6000)
VINS = (P.vin_min, P.vin_nom, P.vin_max)
VIN_CODE = int(embedded.counts(P, P.vin_nom, P.vin_gain))
IL_CODE = int(embedded.counts(P, 0.0, P.il_gain, P.il_offset))
REFERENCE = int(embedded.counts(P, P.vout_ref, P.vout_gain))


@pytest.fixture(scope="module", autouse=True)
def built_library():
    embedded.build()


def test_pwm_ticks_match_timer_clock():
    assert P.pwm_ticks == 170e6 * 32 / P.fsw


@pytest.mark.parametrize("fixed_point", [False, True])
@pytest.mark.parametrize("vin", VINS)
def test_c_code_matches_python_difference_equation(fixed_point, vin):
    vin_code = int(embedded.counts(P, vin, P.vin_gain))
    rng = np.random.default_rng(2)
    controller = embedded.Controller(fixed_point)
    start = REFERENCE * P.vin_gain / P.vout_gain / vin_code
    b, a = embedded.count_coefficients(P)
    law = co.DifferenceEquation(b * VIN_CODE / vin_code, a, 0, start, P.duty_min, P.duty_max)
    errors = np.concatenate([[0], rng.integers(-15, 16, 1500), rng.integers(-150, 151, 1500)])
    for error in errors:
        compare, gates, _, _ = controller.step(REFERENCE - error, vin_code, IL_CODE)
        assert gates
        assert abs(compare - law(-error) * P.pwm_ticks) <= 1


def test_integrator_is_exact_in_both_arithmetics():
    integers, floats = embedded.constants(P)
    assert integers["F1_Q"] + integers["F2_Q"] == 2**embedded.FRACTION_BITS
    f1, f2 = (float(np.float32(f"{floats[k]:.9e}")) for k in ("F1_F", "F2_F"))
    assert f1 + f2 == 1


def test_accumulator_has_headroom():
    bounds = embedded.accumulator_bounds(P)
    assert 2**31 < bounds["drive"] < 2**62
    assert bounds["history"] + 2**(embedded.FRACTION_BITS - 1) < 2**62


@pytest.mark.parametrize("vin", VINS)
def test_quantized_coefficients_keep_the_margins(vin):
    m, gain_error = embedded.quantized_margins(P, embedded.FRACTION_BITS, vin, F)
    exact = co.margins(F, co.digital_loop(P, vin, P.iout_max, co.feedforward(P, B, vin), A, F))
    assert abs(gain_error) < 1e-3
    assert m.phase == pytest.approx(exact.phase, abs=0.01)
    assert m.gain_db == pytest.approx(exact.gain_db, abs=0.01)


@pytest.mark.parametrize("fixed_point", [False, True])
@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("iload", [0.5, P.i_low, P.iout_max])
def test_no_limit_cycle_with_high_resolution_pwm(fixed_point, vin, iload):
    result = embedded.steady_state(P, vin, iload, fixed_point=fixed_point)
    assert result["duty_levels"] == 1
    assert result["mean_error_counts"] == 0


def test_coarse_pwm_limit_cycles_as_the_resolution_rule_predicts():
    assert P.vin_max / P.pwm_ticks < embedded.volts_per_count(P, P.vout_gain) < P.vin_min / 1700
    assert embedded.steady_state(P, P.vin_nom, P.iout_max, ticks=1700)["duty_levels"] > 1


@pytest.mark.parametrize("fixed_point", [False, True])
@pytest.mark.parametrize("vin", VINS)
def test_load_step_limits_with_c_code(fixed_point, vin):
    limits = ps.load_step_limits(P)
    metrics = closed_loop.load_step_with(
        P, lambda op: embedded.SampledController(P, vin, fixed_point), vin,
        settle_periods=600)[-1]
    ideal = closed_loop.load_step(P, co.feedforward(P, B, vin), A, vin)[-1]
    assert metrics["deviation"] < limits.deviation
    assert metrics["settling_time"] < limits.settling_time
    assert metrics["deviation"] == pytest.approx(ideal["deviation"], rel=0.03)
