# Embedded controller

The controller is portable C11 in `controller/`. It implements the
[voltage-loop compensator](compensator.md) with startup and protection, uses no dynamic memory, and
does not access hardware. All results are calculated or simulated; none are hardware measurements.

| File | Role |
|---|---|
| `controller/src/compensator.c` | Difference equation in float and in fixed point, with duty limits |
| `controller/src/controller.c` | Soft-start, fault detection, and state machine |
| `controller/host/bindings.c` | Lets Python call the same C code |
| `python/buck/embedded.py` | Generates `buck_config.h` from `config/parameters.json`; numerical analysis |

`tools/build_controller.sh` builds the library and runs the C tests twice, once with address and
undefined-behavior sanitizers. `scripts/plot_embedded_controller.py` produces the results below.

## Interface

`buck_controller_step` is called once per switching period. It takes ADC counts, an enable flag, and a
hardware trip flag, and returns a compare value and a gate-enable flag. The assumed scaling is:

| Signal | Scale | One ADC count |
|---|---|---|
| Output voltage | 0.5 V/V, 6.6 V full scale | 1.61 mV |
| Input voltage | 0.15 V/V, 22 V full scale | 5.37 mV |
| Inductor current | 0.25 V/A around 1.65 V | 3.22 mA |

## States and faults

`IDLE → SOFT_START → RUN`, and any fault leads to `FAULT` with both switches off. A fault is latched
until enable goes low.

- **Soft-start** ramps the reference at 1 V/ms. Charging the capacitor then takes only $C\,dV/dt = 0.22$ A.
  The ramp begins at the measured output and the first duty is $V_{out}/V_{in}$, so a charged output is
  not discharged.
- **Anti-windup:** the clamped duty is what enters the history. The integrator therefore cannot move
  past the limits, and the duty leaves the limit as soon as the error changes sign.
- **Voltage faults** need 3 consecutive samples, so a single bad sample does not stop the converter.
  Overcurrent and the hardware trip act on the first sample.

| Fault | Threshold | Reason |
|---|---|---|
| Output overvoltage | 5.5 V | Above the 5.16 V peak after a 2 A to 1 A load step, ripple included |
| Output shortfall | 0.5 V below the reference | Follows the ramp, so it also works during startup |
| Input range | 9 V to 15 V, starts above 9.5 V | Outside the 10–14 V rating, with hysteresis |
| Inductor current | ±3.5 A | Sampled near the valley; the peak is about 0.63 A higher at 12 V |

The overcurrent check sees one sample per period and cannot replace a hardware comparator.

## Fixed-point format

The error is an integer in ADC counts. Duty and coefficients have 30 fraction bits:

$$u = \sum_i b_i\,e_i + \left(f_1 u_1 + f_2 u_2\right)/2^{30},\qquad f_1 + f_2 = 2^{30}.$$

**Exact integrator.** The integrator needs $f_1 + f_2 = 1$. Rounding the two separately can break this, so
$f_1$ is computed as $1 - f_2$. This matters in float too: independent rounding gave
$f_1 + f_2 = 1 + 1.9\times10^{-8}$, a pole just outside the unit circle, and a visible drift in open-loop
tests. The float $f_2$ is therefore rounded to a multiple of $2^{-24}$, which makes the sum exact.

**Coefficient resolution.** The integral gain is $b_0+b_1+b_2$, about 1/600 of the largest coefficient, so
it is the first thing rounding destroys. At 14 V:

| Fraction bits | Integral gain error | Phase margin | Gain margin |
|---|---|---|---|
| 16 | −100 % | 54.9° | 8.8 dB |
| 18 | −10.0 % | 55.1° | 8.8 dB |
| 20 | +5.1 % | 55.2° | 8.8 dB |
| 22 | −0.57 % | 55.2° | 8.8 dB |
| 24 | −0.10 % | 55.2° | 8.8 dB |
| **30** | **−0.002 %** | **55.2°** | **8.8 dB** |

At 16 bits the integral action is gone while the margins still look normal, so margins alone are not a
sufficient check. At least 22 bits are needed for 1 %. With 30, the coefficients still fit in 32 bits.

**Overflow.** With the largest possible errors, $\sum|b_i|\cdot4095 = 7.0\times10^{10}$. This exceeds 32
bits, so sums use 64. The history term is at most $1.04\times10^{18}$, against a limit of
$9.2\times10^{18}$. The duty is clamped before it returns to 32 bits.

## Limit cycles

If one PWM step moves the output by more than one ADC count, no duty may exist that gives zero error, and
the integrator hunts between neighbors. The condition to avoid this is $V_{in}/N < 1.61$ mV for $N$
timer ticks per period:

| Timer | Ticks | Output step at 14 V | Result in switching simulation |
|---|---|---|---|
| Standard, 170 MHz | 1700 | 8.2 mV | Duty hunts over 5–6 levels, 0.8–0.9 % wide |
| **High-resolution (HRTIM)** | **54400** | **0.26 mV** | **One constant duty, zero error** |

Both rows hold at 10, 12, and 14 V with 0.5, 1, and 2 A. **The firmware must use the high-resolution
timer.** The condition is necessary but not sufficient, which is why it is also simulated.

## Float or fixed point

Over a million errors spanning the full ADC range, the two versions differ by at most one tick. Both meet
the load-step limits at 10, 12, and 14 V when the C code runs against the switching model. The STM32G474
has a single-precision floating-point unit, so either can be used; the choice depends on execution time,
which has not been measured.

## Limits of this analysis

- Sensor gains, protection thresholds, and the soft-start time are assumptions until a board exists.
- The ADC is ideal apart from its 12-bit resolution. One count of noise moves the duty by 0.41 %.
- The fault logic is tested with synthetic inputs, not yet against the converter model.
- The C code has been compiled only for the host computer.
