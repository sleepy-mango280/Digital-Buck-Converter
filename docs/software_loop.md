# Software in the loop

The compiled controller from [embedded_controller.md](embedded_controller.md) runs against a nonlinear
switching model of the converter. All results are simulated; none are hardware measurements.
`scripts/plot_software_loop.py` produces them, and `python/buck/software_loop.py` defines the scenarios.

## Converter model

`python/buck/plant.py` solves each conduction interval exactly, as in [compensator.md](compensator.md),
and adds what startup and faults need:

- **Both switches off:** current flows through the body diodes until it reaches zero, then stays there.
- **Loads:** a constant current $I$ plus a conductance $G$. With $i_o = I + G v_o$, the output becomes
  $v_o = \dfrac{v_C + R_C(i_L - I)}{1 + R_C G}$, which keeps each interval linear.
- **Current comparator:** turns both switches off 200 ns after the high-side current passes 4.5 A.
- **Overvoltage comparator:** turns both switches off once the real output passes 5.8 V. The check runs at
  the end of each conduction interval, so it can act up to one interval late.
- **Sensing:** 12-bit samples at the start of each period. A new duty or shutdown acts one period later.

**Independent check.** The recorded gate edges were replayed in ngspice for four scenarios. Period
averages agree within:

| Scenario | Output voltage | Inductor current |
|---|---|---|
| Startup at 14 V, rated load | 0.2 mV | 1 mA |
| Input step, 10 V to 14 V | 0.3 mV | 5 mA |
| Output short at 14 V | 2.8 mV | 7 mA |
| Sensor failure and shutdown | 0.9 mV | 14 mA |

## Comparison with ngspice and the averaged model

![Load-step responses](../results/load_step_comparison.png)

The same 1 A to 2 A load step at 12 V, simulated in three ways by `scripts/plot_comparison.py`:

| | Controller | Converter | Deviation | Settling to ±1 % | Largest difference from ngspice |
|---|---|---|---|---|---|
| ngspice | Floating point | Circuit netlist | 133 mV | 129 µs | |
| C controller | Compiled C, 12-bit samples, PWM steps | Switching model | 133 mV | 129 µs | 0.9 mV |
| Averaged model | Floating point | [Nonlinear averaged model](modeling.md) | 142 mV | 137 µs | 9.7 mV |

This is one step position and one direction, so the deviation is below the worst case in the next section.

**Closing the loop in ngspice.** ngspice runs with a prescribed duty sequence, so the loop is closed by
iteration. The switching model proposes the duty, ngspice runs with it, and the difference between the two
sampled outputs corrects the next proposal. The result is accepted when the compensator, given ngspice's own
samples, returns the duty that was applied. Two runs bring the largest mismatch to 0.0001 in duty, equivalent to
0.04 mV at the sensor or 3 % of one ADC count. Further runs do not improve it much, because ngspice's own
numerical error is of that size.

**The C controller** differs by less than one ADC count, 1.6 mV.

**The averaged model** is almost uniformly 9 mV low. It has no ripple, so its samples equal its mean. The real
samples fall near the ripple valley, and the loop holds those at 5 V. The offset matches half the output ripple,
9.4 mV. Apart from it, the two curves agree within 2.7 mV, the test tolerance.

## Regulation

Worst case over step positions within the period and both load directions, as one-period averages:

| Step | Input | Deviation | Settling to ±1 % | Limit |
|---|---|---|---|---|
| 1 A ↔ 2 A | 10 / 12 / 14 V | 148 / 148 / 147 mV | 152 / 156 / 158 µs | 175 mV, 270 µs |
| 0 A ↔ 2 A | 10 / 12 / 14 V | 319 / 283 / 281 mV | 367 / 228 / 228 µs | none set |
| Input 10 V → 14 V | | 126 mV | 135 µs | none set |
| Input 14 V → 10 V | | 81 mV | 97 µs | none set |

- **The specified load step** meets its limits with the C code, 12-bit sampling, and real PWM steps.
- **The full load step** at 10 V reaches the upper duty limit when the load is applied. The output still
  returns, but takes 367 µs.
- **The input step** is instantaneous, which is harsher than a real input allows. Feedforward decides the
  outcome: with the same compensator but without it, the output reaches 5.52 V and 4.49 V, and both the
  overvoltage and the shortfall check trip.

**Noise.** With 2 mV rms added to each sample, the duty varies by 0.0080 rms and the averaged output by
1.0 mV rms. The duty figure agrees with the linear prediction, with ADC rounding included, within the 5 %
test tolerance.

## Startup

The output reaches 5 V in 5 ms at 10–14 V, with or without load, and never exceeds 5.03 V. Starting from
3 V does not discharge the output.

The output first jumps to about 1 V, because the 5 % minimum duty is more than the reference asks for. The
duty is then saturated and **anti-windup matters**. At 14 V without load, the output falls 0.13 V behind the
reference with it and 0.49 V behind without it. The shortfall fault trips at 0.50 V, so without anti-windup
a normal startup would almost fail.

## Faults

| Event | Detected as | Periods until both switches are off | Peak current |
|---|---|---|---|
| Output short at 14 V, with comparator | Hardware trip | 3 (the comparator acts within the third) | 4.56 A |
| Output short at 14 V, software only | Overcurrent | 4 | 5.97 A |
| 1 Ω overload | Overcurrent | 5 | 4.44 A |
| Start into a short | Overcurrent | 24 | 3.74 A |
| Input drops to 8 V | Input undervoltage | 4 | 1.99 A |
| Input rises to 16 V | Input overvoltage | 4 | 3.04 A |
| Output sensor reads 0 V while running | Output shortfall | 3 | 1.47 A |
| Start with the sensor at 0 V | Output shortfall | 54 | 2.28 A |

The output stays below 5.5 V in every case, both switches stay off afterward, and the converter restarts
once the fault is gone and enable is cycled.

**The current comparator is needed.** The software check sees one sample per period and acts a period later, so the
current rises 1.4 A higher.

### A fault the software does not detect

If the output reading freezes just below the reference, the integrator keeps raising the duty. With the
reading frozen 16 mV low at 12 V and rated load:

| Protection | Highest output | Stopped by | Time |
|---|---|---|---|
| Software checks only | **9.2 V** | Inductor current limit | 32 ms |
| With overvoltage comparator | **5.8 V** | Comparator | 5.9 ms |

At lighter load the first case would go higher. Every software voltage check relies on the same reading, so
the comparator needs **its own divider**.

## Limits of this analysis

- The comparator thresholds and delay, and all sensor scaling, are assumptions.
- The inductor does not saturate in this model. A real inductor may, which makes short-circuit current rise
  faster.
- Load and input steps have no cable or input-filter impedance.
- Components are nominal, and execution time is not modeled beyond the one-period delay.
