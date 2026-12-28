import numpy as np
import pytest

from buck import comparison, embedded, params
from buck import power_stage as ps

P = params.load()


@pytest.fixture(scope="module")
def responses():
    embedded.build()
    return comparison.load_step_responses(P)


def test_ngspice_loop_closes_on_its_own_output(responses):
    duty_per_count = 2.6 * embedded.volts_per_count(P, P.vout_gain)
    assert responses[2]["spice"]["duty_mismatch"] < 0.05 * duty_per_count


def test_c_controller_matches_ngspice_within_one_adc_count(responses):
    _, averages, _ = responses
    difference = np.abs(averages["software"] - averages["spice"]).max()
    assert difference < embedded.volts_per_count(P, P.vout_gain)


def test_averaged_model_differs_by_the_sampled_ripple(responses):
    _, averages, _ = responses
    difference = averages["averaged"] - averages["spice"]
    half_ripple = ps.operating_point(P, P.vin_nom, P.iout_max).ripple_v / 2
    assert difference[-1] == pytest.approx(-half_ripple, rel=0.05)
    assert np.abs(difference + half_ripple).max() < 0.02 * (P.vout_ref - averages["spice"].min())


def test_every_response_meets_the_load_step_limits(responses):
    t, averages, _ = responses
    limits = ps.load_step_limits(P)
    for average in averages.values():
        m = comparison.metrics(P, t, average)
        assert m["deviation"] < limits.deviation
        assert m["settling_time"] < limits.settling_time
        assert abs(m["final_error"]) < P.sse_max * P.vout_ref
