import struct

import numpy as np
import pytest

from buck import embedded, params
from buck import software_loop as sl

fw = pytest.importorskip("buck.firmware")
P = params.load()
RATED = P.iout_max / P.vout_ref
FLOAT_ELF = params.ROOT / "build" / "firmware-float" / "buck_firmware.elf"

if not fw.available():
    pytest.skip("arm-none-eabi-gcc is not installed", allow_module_level=True)


@pytest.fixture(scope="module", autouse=True)
def built():
    embedded.build()
    fw.build()


def fields(value, *places):
    return [(value >> shift) & (2**width - 1) for shift, width in places]


def test_interrupt_vector_and_fast_memory():
    vectors = next(data for address, data in fw.segments(fw.ELF) if address == 0x08000000)
    stack, reset = struct.unpack_from("<II", vectors)
    adc, = struct.unpack_from("<I", vectors, 4 * (16 + 18))
    names = fw.symbols()
    assert stack == 0x20018000
    assert reset == names["Reset_Handler"] | 1
    assert adc == names[fw.HANDLER] | 1
    for name in (fw.HANDLER, "buck_controller_step", "buck_compensator_fixed_step"):
        assert names["_sfast_code"] <= names[name] < names["_efast_code"]


def test_clock_and_pin_setup():
    e = fw.Emulator()
    m, n, r = fields(e.read("RCC_PLLCFGR"), (4, 4), (8, 7), (25, 2))
    assert 16e6 / (m + 1) * n / (2 * (r + 1)) == P.sys_clock
    assert e.read("FLASH_ACR") & 0xF == 4
    assert e.read("PWR_CR5") & 0x100 == 0
    assert 256 * P.sys_clock / e.read("LPUART_BRR") == pytest.approx(P.uart_baud, rel=1e-3)
    pins = fields(e.read("GPIOA_MODER"), *((2 * k, 2) for k in (0, 1, 2, 3, 8, 9)))
    assert pins == [3, 3, 2, 2, 2, 2]
    assert fields(e.read("GPIOA_AFRH"), (0, 4), (4, 4)) == [13, 13]
    assert fields(e.read("GPIOA_AFRL"), (8, 4), (12, 4)) == [12, 12]
    assert e.read("NVIC_ISER0") == 1 << 18


def test_pwm_setup():
    e = fw.Emulator()
    tick = 1 / (32 * P.sys_clock)
    assert e.read("PERAR") * tick == pytest.approx(1 / P.fsw, rel=1e-12)
    rising, prescaler, falling = fields(e.read("DTAR"), (0, 9), (10, 3), (16, 9))
    assert prescaler == 0
    for steps in (rising, falling):
        assert steps / (8 * P.sys_clock) == pytest.approx(P.t_dead, rel=0.01)
    fault1, dead_time, fault2 = fields(e.read("OUTAR"), (4, 2), (8, 1), (20, 2))
    assert (fault1, dead_time, fault2) == (2, 1, 2)
    assert not e.gates_on


def test_sampling_ends_at_the_period_start():
    e = fw.Emulator()
    lead = (P.pwm_ticks - e.read("CMP4AR")) / P.pwm_ticks / P.fsw
    cycles = P.adc_latency_cycles + 2 * P.adc_sample_cycles + P.adc_convert_cycles
    assert lead == pytest.approx(cycles / P.adc_clock, abs=1e-9)
    assert e.read("CMP4AR") > P.duty_max * P.pwm_ticks
    assert P.sys_clock / 4 == P.adc_clock
    assert fields(e.read("ADC_CCR"), (16, 2)) == [3]
    length, trigger, edge, first, second = fields(
        e.read("ADC1_JSQR"), (0, 2), (2, 5), (7, 2), (9, 5), (15, 5))
    assert (length, trigger, edge, first, second) == (1, 19, 1, 6, 1)
    assert fields(e.read("ADC2_JSQR"), (0, 2), (2, 5), (7, 2), (15, 5)) == [1, 19, 1, 2]
    assert fields(e.read("ADC1_SMPR1"), (3, 3), (18, 3)) == [1, 1]


def test_hardware_shutdown_setup():
    e = fw.Emulator()
    volts = P.adc_vref / 2**P.adc_bits
    assert (e.read("DAC3_DHR1") * volts - P.il_offset) / P.il_gain == pytest.approx(
        P.il_trip, abs=volts / P.il_gain)
    assert e.read("DAC3_DHR2") * volts / P.vout_gain == pytest.approx(
        P.vout_trip, abs=volts / P.vout_gain)
    for name in ("COMP1_CSR", "COMP4_CSR"):
        assert fields(e.read(name), (0, 1), (4, 4), (8, 1), (15, 1), (31, 1)) == [1, 4, 0, 0, 1]
    enable2, polarity2, source2, enable4, polarity4, source4 = fields(
        e.read("FLTINR1"), (8, 1), (9, 1), (10, 1), (24, 1), (25, 1), (26, 1))
    assert (enable2, polarity2, source2) == (enable4, polarity4, source4) == (1, 1, 1)
    assert e.read("FLTAR") == 0b1010


@pytest.mark.parametrize("fixed_point", [True, False])
def test_arm_interrupt_matches_the_host_library(fixed_point):
    e = fw.Emulator(fw.ELF if fixed_point else FLOAT_ELF)
    host = embedded.Controller(fixed_point)
    rng = np.random.default_rng(8)
    vout, vin, il = (int(embedded.counts(P, *x)) for x in (
        (P.vout_ref, P.vout_gain), (P.vin_nom, P.vin_gain), (0.0, P.il_gain, P.il_offset)))
    for k in range(3000):
        noise = rng.integers(-60, 61, 3)
        sample = vout + noise[0], vin + 4 * noise[1], il + 4 * noise[2]
        enable, trip = k % 1000 > 3, k % 1000 == 900
        arm, expected = (c.step(*sample, enable, trip) for c in (e, host))
        assert arm[1:] == expected[1:]
        if expected[1]:
            assert abs(arm[0] - expected[0]) <= (0 if fixed_point else 1)


@pytest.mark.parametrize("name", ["startup", "load step", "Output short, comparator",
                                  "Input rises to 16 V"])
def test_arm_firmware_controls_the_converter_model(name):
    scenario = {"startup": sl.startup(P, P.vin_nom, RATED),
                "load step": sl.steady(P, [P.vin_nom], [(P.i_low, 0.0), (P.i_high, 0.0)], 100)
                }.get(name) or sl.fault_scenarios(P)[name][0]
    arm = sl.run(P, scenario, controller=fw.Emulator())
    host = sl.run(P, scenario)
    for key in ("gates", "state", "fault"):
        assert np.array_equal(arm[key], host[key])
    assert np.array_equal(arm["duty"][arm["gates"]], host["duty"][host["gates"]])
    assert np.allclose(arm["vout"], host["vout"], atol=1e-12)


def test_shutdown_reaches_the_outputs():
    e = fw.Emulator()
    sample = [int(embedded.counts(P, *x)) for x in (
        (P.vout_ref, P.vout_gain), (P.vin_nom, P.vin_gain), (0.0, P.il_gain, P.il_offset))]
    assert e.step(*sample)[1] and e.gates_on
    e.writes.clear()
    assert not e.step(*sample, trip=True)[1]
    assert ("ODISR", 3) in e.writes and not e.gates_on
    e.writes.clear()
    e.step(*sample)
    assert "OENR" not in dict(e.writes)


def test_button_starts_the_converter_and_telemetry_reports_it():
    e = fw.Emulator()
    sample = [int(embedded.counts(P, *x)) for x in (
        (P.vout_ref, P.vout_gain), (P.vin_nom, P.vin_gain), (0.0, P.il_gain, P.il_offset))]

    def pass_time(periods):
        e.write(e.symbols["latest"], e.read(e.symbols["latest"]) + periods)
        e.run_main(3000)

    pass_time(1000)
    e.write("GPIOC_IDR", 1 << 13)
    pass_time(1000)
    assert e.read("enabled", 1) == 0
    pass_time(1000)
    assert e.read("enabled", 1) == 1
    pass_time(1000)
    assert e.read("enabled", 1) == 1
    e.interrupt(*sample)
    assert e.gates_on
    e.uart.clear()
    pass_time(10000)
    values = [int(x) for x in e.uart.decode().strip().split(",")]
    assert values[:3] == [int(sl.State.RUN), 0, 0]
    assert values[3] == pytest.approx(1e3 * P.vout_ref, abs=5)
    assert values[4] == pytest.approx(1e3 * P.vin_nom, abs=10)
    assert values[6] == pytest.approx(1e3 * P.vout_ref / P.vin_nom, abs=15)
    assert ("IWDG_KR", 0xAAAA) in e.writes


def test_interrupt_time_fits_the_period():
    for elf in (fw.ELF, FLOAT_ELF):
        result = fw.timing(P, elf)
        e = fw.Emulator(elf)
        for scenario in (sl.startup(P, P.vin_nom, RATED),
                         sl.fault_scenarios(P)["Output sensor reads 0 V"][0]):
            sl.run(P, scenario, controller=e)
        assert 0.5 * result["handler_cycles"] < e.longest_cycles <= result["handler_cycles"]
        assert result["finished"] < 0.7 / P.fsw


def test_control_path_uses_no_library_routines():
    fast = fw.symbols()["_sfast_code"], fw.symbols()["_efast_code"]
    for _, name, operands in fw.disassembly().values():
        if name.split(".")[0] in ("bl", "b"):
            assert fast[0] <= int(operands.split()[0], 16) < fast[1]
