import control
import numpy as np
import pytest
from buck import closed_loop, params, spice, switching
from buck import compensator as co
from buck import power_stage as ps

P = params.load()
VINS = (P.vin_min, P.vin_nom, P.vin_max)
COMP = co.design(P)
B, A = COMP.discretize(1 / P.fsw)
F = co.frequency_grid(P)

@pytest.mark.parametrize("prewarp", [None, 5e3])
def test_tustin_against_control_library(prewarp):
    s = control.tf("s")
    wz, wp = 2 * np.pi * P.f_zero, 2 * np.pi * P.f_pole
    continuous = COMP.gain * (1 + 2 * P.zeta_zero * s / wz + s**2 / wz**2) / (s * (1 + s / wp))
    options = dict(prewarp_frequency=2 * np.pi * prewarp) if prewarp else {}
    expected = control.sample_system(continuous, 1 / P.fsw, method="bilinear", **options)
    b, a = COMP.discretize(1 / P.fsw, prewarp)
    z = np.exp(2j * np.pi * np.logspace(1, 4.6, 50) / P.fsw)
    assert np.allclose(co.digital_response(b, a, z), expected(z), rtol=1e-7)

@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("iload", [0.5, P.iout_max])
def test_margin_targets(vin, iload):
    m = co.margins(F, co.digital_loop(P, vin, iload, co.feedforward(P, B, vin), A, F))
    assert m.phase >= P.pm_min
    assert m.gain_db >= P.gm_min
def test_crossover_is_on_design_value():
    m = co.margins(F, co.digital_loop(P, P.vin_nom, P.iout_max, B, A, F))
    assert m.f_cross == pytest.approx(P.f_cross_design, rel=0.02)

@pytest.mark.parametrize("vin", VINS)
def test_poles_and_gain_margin_agree(vin):
    plant = co.sampled_plant(P, vin, P.iout_max)
    b = co.feedforward(P, B, vin)
    m = co.margins(F, co.digital_loop(P, vin, P.iout_max, b, A, F))
    limit = 10 ** (m.gain_db / 20)
    def radius(gain):
        return np.max(np.abs(co.closed_loop_poles(plant, gain * b, A)))
    assert radius(1) < 1
    assert radius(0.999 * limit) < 1 < radius(1.001 * limit)

@pytest.mark.parametrize("cycles", [8, 20, 60])
def test_loop_gain_measured_in_switching_simulation(cycles):
    f = np.array([cycles * P.fsw / 400])
    expected = co.digital_loop(P, P.vin_nom, P.iout_max, B, A, f)[0]
    ratio = closed_loop.measured_loop_gain(P, B, A, P.vin_nom, P.iout_max, cycles) / expected
    assert abs(ratio) == pytest.approx(1, abs=0.02)
    assert np.degrees(np.angle(ratio)) == pytest.approx(0, abs=1.5)

def test_switching_simulator_against_ngspice():
    op, wave = spice.load_step(P)
    before = 50
    t = np.linspace(-0.2e-3, 2e-3, 1500)
    fast = switching.simulate(P, lambda _: op.duty, 300, [op.i_valley, op.vout], op.duty,
                              [(0.0, op.vin)], [(0.0, P.i_low), (before / P.fsw, P.i_high)])
    v_fast = spice.period_average(fast["time"], fast["vout"], 1 / P.fsw, t + before / P.fsw)
    v_spice = spice.period_average(wave["time"], wave["v(out)"], 1 / P.fsw, t)
    peak = P.vout_ref - v_spice.min()
    assert np.max(np.abs(v_fast - v_spice)) < 0.02 * peak

def test_closed_loop_duty_replayed_in_ngspice():
    op, wave, t_step, t, average, metrics = closed_loop.load_step(P, B, A, P.vin_nom)
    replay = spice.replay_load_step(P, op, wave["duty"], t_step)
    v = spice.period_average(replay["time"], replay["v(out)"], 1 / P.fsw, t + t_step)
    assert np.max(np.abs(v - average)) < 0.02 * metrics["deviation"]

@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("position", [0.05, 0.3, 0.55, 0.8])
@pytest.mark.parametrize("loads", [(P.i_low, P.i_high), (P.i_high, P.i_low)])
def test_load_step_limits(vin, position, loads):
    limits = ps.load_step_limits(P)
    metrics = closed_loop.load_step(P, co.feedforward(P, B, vin), A, vin, position, *loads)[-1]
    assert metrics["deviation"] < limits.deviation
    assert metrics["settling_time"] < limits.settling_time
    assert abs(metrics["final_error"]) < P.sse_max * P.vout_ref
