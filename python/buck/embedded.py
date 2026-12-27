import ctypes
import fcntl
import subprocess
import sys
from enum import IntEnum

import numpy as np

from . import compensator as co
from . import params
from .power_stage import operating_point
from .switching import simulate

FRACTION_BITS = 30
RATIO_BITS = 20
SUFFIX = {"darwin": ".dylib", "win32": ".dll"}.get(sys.platform, ".so")
LIBRARY = params.ROOT / "build" / "controller" / f"libbuck_host{SUFFIX}"


class State(IntEnum):
    IDLE = 0
    SOFT_START = 1
    RUN = 2
    FAULT = 3


class Fault(IntEnum):
    NONE = 0
    HARDWARE_TRIP = 1
    OVERCURRENT = 2
    OUTPUT_OVERVOLTAGE = 3
    OUTPUT_UNDERVOLTAGE = 4
    INPUT_UNDERVOLTAGE = 5
    INPUT_OVERVOLTAGE = 6


def volts_per_count(p, gain):
    return p.adc_vref / 2**p.adc_bits / gain


def counts(p, volts, gain, offset=0.0):
    code = np.round((np.asarray(volts) * gain + offset) * 2**p.adc_bits / p.adc_vref)
    return np.clip(code, 0, 2**p.adc_bits - 1).astype(int)


def count_coefficients(p):
    b, a = co.design(p).discretize(1 / p.fsw)
    return b * volts_per_count(p, p.vout_gain), a


def quantize(b, a, fraction_bits):
    scale = 2**fraction_bits
    b_q = np.round(np.asarray(b) * scale)
    f2 = np.round(-a[2] * scale)
    return b_q.astype(np.int64), np.array([scale - f2, f2]).astype(np.int64)


def constants(p):
    b, a = count_coefficients(p)
    b_q, f_q = quantize(b, a, FRACTION_BITS)
    reference = int(counts(p, p.vout_ref, p.vout_gain))
    ramp = reference * 2**16 / (p.soft_start_time * p.fsw)
    nominal = int(counts(p, p.vin_nom, p.vin_gain))
    prebias = p.vin_gain / p.vout_gain / nominal
    vout = lambda v: int(counts(p, v, p.vout_gain))
    vin = lambda v: int(counts(p, v, p.vin_gain))
    current = lambda i: int(counts(p, i, p.il_gain, p.il_offset))
    integers = dict(
        FRACTION_BITS=FRACTION_BITS, RATIO_BITS=RATIO_BITS,
        B0_Q=b_q[0], B1_Q=b_q[1], B2_Q=b_q[2], F1_Q=f_q[0], F2_Q=f_q[1],
        COMMAND_MIN_Q=round(p.duty_min / nominal * 2**FRACTION_BITS),
        COMMAND_MAX_Q=round(p.duty_max / nominal * 2**FRACTION_BITS),
        PREBIAS_Q=round(prebias * 2**FRACTION_BITS), VIN_NOMINAL=nominal,
        PWM_TICKS=p.pwm_ticks, VOUT_REFERENCE=reference, REFERENCE_STEP_Q16=round(ramp),
        VOUT_OVER=vout(p.vout_over), VOUT_SAG=vout(p.vout_sag),
        VIN_START=vin(p.vin_start), VIN_UNDER=vin(p.vin_under), VIN_OVER=vin(p.vin_over),
        IL_HIGH=current(p.il_limit), IL_LOW=current(-p.il_limit), IL_ZERO=current(0.0),
        FAULT_SAMPLES=p.fault_samples)
    f2 = round(-a[2] * 2**24) / 2**24
    floats = dict(B0_F=b[0], B1_F=b[1], B2_F=b[2], F1_F=1 - f2, F2_F=f2,
                  DUTY_MIN_F=p.duty_min, DUTY_MAX_F=p.duty_max, PREBIAS_F=prebias,
                  COMMAND_MIN_F=p.duty_min / nominal, COMMAND_MAX_F=p.duty_max / nominal)
    return integers, floats


def hardware_constants(p):
    lead = (p.adc_latency_cycles + 2 * p.adc_sample_cycles + p.adc_convert_cycles) / p.adc_clock
    dead_time_step = 1 / (8 * p.sys_clock)
    micro = lambda gain: round(volts_per_count(p, gain) * 1e6)
    return dict(
        SYS_CLOCK=round(p.sys_clock), UART_BAUD=p.uart_baud, SWITCHING_FREQUENCY=round(p.fsw),
        SAMPLE_COMPARE=round(p.pwm_ticks * (1 - lead * p.fsw)),
        DEAD_TIME_STEPS=round(p.t_dead / dead_time_step),
        IL_TRIP_DAC=int(counts(p, p.il_trip, p.il_gain, p.il_offset)),
        VOUT_TRIP_DAC=int(counts(p, p.vout_trip, p.vout_gain)),
        VOUT_MICROVOLTS=micro(p.vout_gain), VIN_MICROVOLTS=micro(p.vin_gain),
        IL_MICROAMPS=micro(p.il_gain))


def header(p):
    integers, floats = constants(p)
    integers |= hardware_constants(p)
    lines = ["#ifndef BUCK_CONFIG_H", "#define BUCK_CONFIG_H", ""]
    lines += [f"#define BUCK_{k} ({int(v)})" for k, v in integers.items()]
    lines += [f"#define BUCK_{k} ({float(v):.9e}f)" for k, v in floats.items()]
    return "\n".join([*lines, "", "#endif", ""])


def build():
    folder = params.ROOT / "build"
    folder.mkdir(exist_ok=True)
    with open(folder / "controller.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        result = subprocess.run([params.ROOT / "tools" / "build_controller.sh"],
                                capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"controller build failed\n{result.stdout}{result.stderr}")


class Controller:
    def __init__(self, fixed_point):
        lib = ctypes.CDLL(str(LIBRARY))
        lib.buck_host_size.restype = ctypes.c_size_t
        lib.buck_host_step.argtypes = [ctypes.c_void_p, *[ctypes.c_uint16] * 3,
                                       *[ctypes.c_bool] * 2, ctypes.c_void_p]
        lib.buck_host_init.argtypes = [ctypes.c_void_p, ctypes.c_bool]
        self.lib = lib
        self.memory = ctypes.create_string_buffer(lib.buck_host_size())
        self.result = (ctypes.c_uint16 * 4)()
        lib.buck_host_init(self.memory, fixed_point)

    def step(self, vout, vin, il, enable=True, trip=False):
        self.lib.buck_host_step(self.memory, int(vout), int(vin), int(il), enable, trip,
                                self.result)
        compare, gates, state, fault = self.result
        return compare, bool(gates), State(state), Fault(fault)


class SampledController:
    def __init__(self, p, vin, fixed_point=True, ticks=None):
        self.p, self.ticks = p, ticks or p.pwm_ticks
        self.controller = Controller(fixed_point)
        self.vin = counts(p, vin, p.vin_gain)
        self.il = counts(p, 0.0, p.il_gain, p.il_offset)
        self.vout, self.states = [], []

    def __call__(self, vout):
        code = counts(self.p, vout, self.p.vout_gain)
        compare, gates, state, fault = self.controller.step(code, self.vin, self.il)
        if not gates:
            raise RuntimeError(f"controller stopped: {fault.name}")
        self.vout.append(code)
        self.states.append(state)
        return np.round(compare / self.p.pwm_ticks * self.ticks) / self.ticks


def steady_state(p, vin, iload, ticks=None, fixed_point=True, settle=600, periods=1000):
    op = operating_point(p, vin, iload)
    law = SampledController(p, vin, fixed_point, ticks)
    wave = simulate(p, law, settle + periods, [op.i_valley, op.vout], op.duty,
                    [(0.0, vin)], [(0.0, iload)], points=2)
    duty, vout = wave["duty"][settle:], np.array(law.vout[settle:])
    return dict(duty_levels=len(np.unique(np.round(duty * law.ticks))),
                duty_spread=np.ptp(duty), vout_counts=int(np.ptp(vout)),
                mean_error_counts=float(vout.mean() - counts(p, p.vout_ref, p.vout_gain)))


def quantized_margins(p, fraction_bits, vin, freq):
    b, a = count_coefficients(p)
    b_q, f_q = quantize(b, a, fraction_bits)
    scale = 2.0**fraction_bits
    b_q = co.feedforward(p, b_q / scale / volts_per_count(p, p.vout_gain), vin)
    a_q = np.array([1.0, *(-f_q / scale)])
    exact = co.feedforward(p, co.design(p).discretize(1 / p.fsw)[0], vin).sum()
    return co.margins(freq, co.digital_loop(p, vin, p.iout_max, b_q, a_q, freq)), \
        b_q.sum() / exact - 1


def accumulator_bounds(p):
    b, a = count_coefficients(p)
    b_q, f_q = quantize(b, a, FRACTION_BITS)
    error = 2**p.adc_bits - 1
    return dict(drive=int(np.abs(b_q).sum()) * error,
                history=int(f_q.sum()) * round(p.duty_max * p.vin_over / p.vin_nom * 2**FRACTION_BITS))
