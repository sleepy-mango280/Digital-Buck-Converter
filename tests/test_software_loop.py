import numpy as np
import pytest

from buck import compensator as co
from buck import embedded, params, spice
from buck import power_stage as ps
from buck import software_loop as sl

P = params.load()
RATED = P.iout_max / P.vout_ref
VINS = (P.vin_min, P.vin_nom, P.vin_max)
LIMITS = ps.load_step_limits(P)
FAULTS = sl.fault_scenarios(P)


@pytest.fixture(scope="module", autouse=True)
def built_library():
    embedded.build()


def averaged_error(result, scenario):
    t = np.arange(0, (scenario.periods - sl.SETTLE - 2) * 20) / (20 * P.fsw)
    average = spice.period_average(result["time"], result["vout"], 1 / P.fsw,
                                   t + sl.SETTLE / P.fsw)
    return t, average - P.vout_ref


@pytest.mark.parametrize("fixed_point", [False, True])
@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("loads", [(P.i_low, P.i_high), (P.i_high, P.i_low)])
def test_load_step_targets(fixed_point, vin, loads):
    for position in (0.05, 0.55):
        scenario = sl.steady(P, [vin], [(i, 0.0) for i in loads], 100, position)
        result = sl.run(P, scenario, fixed_point)
        t, error = averaged_error(result, scenario)
        outside = np.abs(error) > P.settle_band * P.vout_ref
        assert sl.first_fault(result) is None
        assert np.abs(error).max() < LIMITS.deviation
        assert t[outside][-1] < LIMITS.settling_time
        assert abs(error[-1]) < P.sse_max * P.vout_ref


@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("loads", [(0.0, P.iout_max), (P.iout_max, 0.0)])
def test_full_load_step_scales_with_its_size(vin, loads):
    scenario = sl.steady(P, [vin], [(i, 0.0) for i in loads])
    result = sl.run(P, scenario)
    _, error = averaged_error(result, scenario)
    assert sl.first_fault(result) is None
    assert np.abs(error).max() < 2 * LIMITS.deviation
    assert abs(error[-1]) < P.sse_max * P.vout_ref


@pytest.mark.parametrize("vins", [(P.vin_min, P.vin_max), (P.vin_max, P.vin_min)])
@pytest.mark.parametrize("iload", [0.0, P.i_low, P.iout_max])
def test_input_step_stays_within_the_load_step_limit(vins, iload):
    scenario = sl.steady(P, vins, [(iload, 0.0)])
    result = sl.run(P, scenario)
    _, error = averaged_error(result, scenario)
    assert sl.first_fault(result) is None
    assert np.abs(error).max() < LIMITS.deviation
    assert abs(error[-1]) < P.sse_max * P.vout_ref


@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("conductance", [0.0, RATED])
@pytest.mark.parametrize("initial", [0.0, 3.0])
def test_startup(vin, conductance, initial):
    result = sl.run(P, sl.startup(P, vin, conductance, initial))
    after = result["time"] > 20 / P.fsw
    assert result["state"][-1] == sl.State.RUN
    assert result["vout"].max() < (1 + P.settle_band) * P.vout_ref
    assert result["il"].max() < P.il_limit
    assert result["vout"][after].min() > initial * 0.95 - 1e-9


@pytest.mark.parametrize("name", FAULTS)
def test_faults_turn_the_converter_off(name):
    scenario, expected = FAULTS[name]
    result = sl.run(P, scenario)
    sample, fault = sl.first_fault(result)
    assert fault == expected
    assert not result["gates"][sample + 1:].any()
    assert np.all(result["state"][sample:] == sl.State.FAULT)
    assert result["vout"].max() < P.vout_over
    if scenario.periods > sl.SETTLE:
        assert sample - sl.SETTLE <= P.fault_samples + 1


def test_comparator_bounds_the_short_circuit_current():
    result = sl.run(P, FAULTS["Output short, comparator"][0])
    slope = P.vin_max / P.l_out
    assert result["il"].max() < P.il_trip + slope * P.trip_delay
    assert sl.run(P, FAULTS["Output short, software only"][0])["il"].max() > result["il"].max()


def test_restart_after_a_fault():
    off, on = 460 / P.fsw, 500 / P.fsw
    fault = FAULTS["Input drops to 8 V"][0]
    scenario = sl.Scenario(1200, fault.vin + [(off, P.vin_nom)], fault.load,
                           [(0.0, True), (off, False), (on, True)], fault.initial)
    result = sl.run(P, scenario)
    assert sl.first_fault(result) is not None
    assert result["state"][-1] == sl.State.RUN
    assert result["vout"][-1] == pytest.approx(P.vout_ref, rel=P.sse_max)


def test_noise_reaches_the_duty_as_the_linear_model_predicts():
    result = sl.run(P, sl.steady(P, [P.vin_nom], [(P.iout_max, 0.0)], 4000, noise=P.std_adc))
    b, a = co.design(P).discretize(1 / P.fsw)
    z = np.exp(1j * np.pi * (np.arange(20000) + 0.5) / 20000)
    c = co.digital_response(b, a, z)
    gain = c / (1 + c * co.sampled_plant(P, P.vin_nom, P.iout_max).response(z))
    quantization = embedded.volts_per_count(P, P.vout_gain) / np.sqrt(12)
    expected = np.hypot(P.std_adc, quantization) * np.sqrt(np.mean(np.abs(gain)**2))
    assert sl.first_fault(result) is None
    assert result["duty"][sl.SETTLE:].std() == pytest.approx(expected, rel=0.05)


@pytest.mark.parametrize("comparator", [False, True])
def test_frozen_sensor_needs_the_overvoltage_comparator(comparator):
    code = int(embedded.counts(P, P.vout_ref, P.vout_gain)) - 10
    result = sl.run(P, sl.steady(P, [P.vin_nom], [(0.0, RATED)], 2000, comparator=comparator,
                                 sensor=sl.StuckReading(sl.SETTLE, code)))
    if comparator:
        assert sl.first_fault(result)[1] == sl.Fault.HARDWARE_TRIP
        assert result["vout"].max() < 1.02 * P.vout_trip
    else:
        assert result["vout"].max() > 1.1 * P.vout_trip
        assert sl.first_fault(result) is None


@pytest.mark.parametrize("name", ["Output short, comparator", "Output sensor reads 0 V"])
def test_plant_against_ngspice(name):
    scenario = FAULTS[name][0]
    result = sl.run(P, scenario)
    wave = spice.replay_scenario(P, scenario, result["edges"], name.replace(" ", "_"))
    t = np.arange(4, (scenario.periods - 2) * 4) / 4 / P.fsw
    for ours, theirs, tolerance in (("vout", "v(out)", 0.001 * P.vout_ref),
                                    ("il", "i(lout)", 0.01 * P.iout_max)):
        a = spice.period_average(result["time"], result[ours], 1 / P.fsw, t)
        b = spice.period_average(wave["time"], wave[theirs], 1 / P.fsw, t)
        assert np.max(np.abs(a - b)) < tolerance
