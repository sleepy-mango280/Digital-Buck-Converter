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
- **Hardware comparator:** turns both switches off 200 ns after the high-side current passes 4.5 A.
- **Sensing:** 12-bit samples at the start of each period. A new duty or shutdown acts one period later.

**Independent check.** The recorded gate edges were replayed in ngspice for four scenarios. Period
averages agree within:

| Scenario | Output voltage | Inductor current |
|---|---|---|
| Startup at 14 V, rated load | 0.2 mV | 1 mA |
| Input step, 10 V to 14 V | 0.2 mV | 4 mA |
| Output short at 14 V | 2.7 mV | 7 mA |
| Sensor failure and shutdown | 1.0 mV | 14 mA |

## Regulation

Worst case over step positions within the period and both load directions, as one-period averages:

| Step | Input | Deviation | Settling to ±1 % | Limit |
|---|---|---|---|---|
| 1 A ↔ 2 A | 10 / 12 / 14 V | 156 / 142 / 133 mV | 154 / 144 / 134 µs | 175 mV, 270 µs |
| 0 A ↔ 2 A | 10 / 12 / 14 V | 307 / 275 / 276 mV | 227 / 215 / 519 µs | none set |
| Input 10 V → 14 V | | 467 mV | 805 µs | none set |
| Input 14 V → 10 V | | 443 mV | 776 µs | none set |

- **The specified load step** meets its limits with the C code, 12-bit sampling, and real PWM steps.
- **The full load step** at 14 V reaches the lower duty limit for one period when the load is removed. The
  output still returns, but takes 519 µs.
- **The input step** is instantaneous, which is harsher than a real input allows. Its instantaneous peak is
  5.48 V, only 23 mV below the overvoltage limit. It does not trip, but there is little margin for
  component tolerance or noise. Supply feedforward would reduce it.

**Noise.** With 2 mV rms added to each sample, the duty varies by 0.0076 rms and the averaged output by
1.1 mV rms. The duty figure agrees with the linear prediction, with ADC rounding included, within the 5 %
test tolerance.

## Startup

The output reaches 5 V in 5 ms at 10–14 V, with or without load, and never exceeds 5.03 V. Starting from
3 V does not discharge the output.

The output first jumps to about 1 V, because the 5 % minimum duty is more than the reference asks for. The
duty is then saturated and **anti-windup matters**. At 14 V without load, the output falls 0.11 V behind the
reference with it and 0.49 V behind without it. The shortfall fault trips at 0.50 V, so without anti-windup
a normal startup would almost fail.

## Faults

| Event | Detected as | Periods until both switches are off | Peak current |
|---|---|---|---|
| Output short at 14 V, with comparator | Hardware trip | 3 (the comparator acts within the third) | 4.56 A |
| Output short at 14 V, software only | Overcurrent | 4 | 5.97 A |
| 1 Ω overload | Overcurrent | 5 | 4.53 A |
| Start into a short | Overcurrent | 24 | 3.94 A |
| Input drops to 8 V | Input undervoltage | 4 | 1.99 A |
| Input rises to 16 V | Input overvoltage | 4 | 3.28 A |
| Output sensor reads 0 V while running | Output shortfall | 3 | 1.47 A |
| Start with the sensor at 0 V | Output shortfall | 54 | 2.48 A |

The output stays below 5.5 V in every case, both switches stay off afterward, and the converter restarts
once the fault is gone and enable is cycled.

**The comparator is needed.** The software check sees one sample per period and acts a period later, so the
current rises 1.4 A higher.

### A fault the controller does not detect

If the output reading freezes just below the reference, the integrator keeps raising the duty. With the
reading frozen 16 mV low at 12 V and rated load, the real output climbs to **9.2 V** over 28 ms, and stops only
because the current reaches its limit. At lighter load it would go higher. Every software voltage check
relies on the same reading, so **the hardware needs an overvoltage comparator with its own divider**.

## Limits of this analysis

- The comparator threshold and delay, and all sensor scaling, are assumptions.
- The inductor does not saturate in this model. A real inductor may, which makes short-circuit current rise
  faster.
- Load and input steps have no cable or input-filter impedance.
- Components are nominal, and execution time is not modeled beyond the one-period delay.
