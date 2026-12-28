# Voltage-loop compensator

The design is implemented in `python/buck/compensator.py` and analyzed by
`scripts/plot_compensator.py`. All results are calculated or simulated; none are hardware
measurements. The plant models come from [modeling.md](modeling.md).

## Timing and the sampled plant

The output is sampled at the start of a switching period. The new duty takes effect in the next
period, which leaves almost a full period for conversion and computation.

A small duty change $\hat d$ moves only the falling edge, so the inductor sees a voltage impulse of
area $V_{in}\hat d T$ at time $DT$. Between edges the circuit is linear, which gives an exact
small-signal model with $\Phi = e^{AT}$:

```math
x[k+1] = \Phi x[k] + \Gamma\,\hat d[k-1],\qquad
\Gamma = e^{A(1-D)T}\begin{bmatrix} V_{in}T/L \\ 0\end{bmatrix},\qquad
G(z) = z^{-1} C_y (zI-\Phi)^{-1}\Gamma .
```

The total delay is $(1+D)T$, or 14.4 µs at 12 V. The averaged design below uses the usual $1.5 T$,
which is slightly pessimistic for $D \lt 0.5$. All final margins use the exact model.

## Structure

```math
C(s) = K\,\frac{1 + 2\zeta s/\omega_z + s^2/\omega_z^2}{s\,(1+s/\omega_p)}
```

The integrator removes static error, the zero pair supplies phase lead, and the pole limits
high-frequency gain. Phase budget at the chosen crossover of 4.5 kHz:

| Contribution | Phase |
|---|---|
| Plant | −165.5° |
| Delay, $1.5 T$ | −24.3° |
| Integrator | −90.0° |
| Zero pair, 900 Hz, $\zeta = 0.7$ | +163.7° |
| Pole, 45 kHz | −5.7° |
| **Total** | **−121.8°**, a margin of 58° |

The gain $K = 678$ follows from $|L(j\omega_c)| = 1$.

## Supply feedforward

Loop gain is proportional to $V_{in}$, and a supply change otherwise reaches the output before the
integrator can react. The input voltage is already sampled for protection, so the applied duty is

```math
d[k] = u[k]\,\frac{12\ \text{V}}{V_{in}[k]},
```

where $u$ is the output of the difference equation, the duty at 12 V. This cancels $V_{in}$ in the loop
gain. The duty limits act on $d$, and the history stores $u$. The correction still arrives one period
late, like the rest of the control action.

## Choosing the crossover, zeros, and pole

Worst phase and gain margin over 10, 12, and 14 V, and worst 1 A load step at 12 V, all with feedforward:

| Crossover | Zeros | $\zeta$ | Pole | Phase margin | Gain margin | Deviation | Settling |
|---|---|---|---|---|---|---|---|
| **4.5 kHz** | **900 Hz** | **0.7** | **45 kHz** | **58.0°** | **11.0 dB** | **147 mV** | **147 µs** |
| 4.5 kHz | 1565 Hz | 0.7 | 45 kHz | 45.4° | 10.9 dB | 142 mV | 267 µs |
| 4.5 kHz | 1565 Hz | 0.3 | 45 kHz | 60.9° | 10.1 dB | 140 mV | 390 µs |
| 4.5 kHz | 900 Hz | 0.7 | 24 kHz | 53.1° | 11.5 dB | 156 mV | 142 µs |
| 4.5 kHz | 900 Hz | 0.7 | 33 kHz | 55.9° | 11.3 dB | 151 mV | 145 µs |
| 5 kHz | 900 Hz | 0.7 | 45 kHz | 57.0° | 9.9 dB | 137 mV | 138 µs |
| 5 kHz | 900 Hz | 0.7 | 33 kHz | 54.7° | 10.1 dB | 141 mV | 135 µs |

- **Crossover:** the target is about 5 kHz. Every 5 kHz row meets the margins with nominal parts, but
  4.5 kHz leaves more room for [component tolerances](robustness.md). The price is about 10 mV of
  deviation. The deviation limit is still the one derived for 5 kHz.
- **Zeros on the resonance** are the usual starting point. With $\zeta = 0.7$ they miss the phase
  target. With $\zeta = 0.3$ they meet it, but the closed-loop poles are drawn to lightly damped zeros
  and the load step settles slowly.
- **Zeros below the resonance** give more lead at crossover and stay well damped. The cost is less
  integral gain, so the last few tens of millivolts recover slowly, inside the ±1 % band.
- **The pole** trades phase margin against gain margin and noise. Gain margin has more to spare here, so
  the pole goes above the ESR zero at 24 kHz rather than on it.

## Discretization

Tustin's method, $s = \frac{2}{T}\frac{1-z^{-1}}{1+z^{-1}}$, maps the left half-plane into the unit
circle and keeps the integrator at $z = 1$. It gives

```math
u[k] = b_0 e[k] + b_1 e[k-1] + b_2 e[k-2] - a_1 u[k-1] - a_2 u[k-2]
```

with $b = (2.5845,\ -4.9644,\ 2.3878)$ and $a = (1,\ -0.82860,\ -0.17140)$ for $e$ in volts and $u$
as the duty ratio at 12 V.

**Prewarping is not used.** Tustin shifts frequencies by $\tan(\omega T/2)/(\omega T/2)$, only 0.7 %
at 4.5 kHz. Prewarping there changes the crossover from 4526 Hz to 4501 Hz, the phase margin by 0.04°,
and the gain margin by 0.05 dB. That is far below the effect of component tolerances.

## Stability and margins

At 2 A, from the exact sampled model:

| Input | Crossover | Phase margin | Gain margin | $M_s$ | Largest pole radius |
|---|---|---|---|---|---|
| 10 V | 4.51 kHz | 58.0° | 11.6 dB | 1.40 | 0.961 |
| 12 V | 4.53 kHz | 59.3° | 11.3 dB | 1.40 | 0.961 |
| 14 V | 4.54 kHz | 60.3° | 11.0 dB | 1.41 | 0.961 |

- **Poles:** the closed-loop poles are the roots of $z \det(zI-\Phi) a(z) + n(z) b(z)$, where
  $n(z)/\det(zI-\Phi)$ is the plant before the computation delay. All lie inside the unit circle. The
  tests raise the gain until a pole reaches the circle and recover the gain margin found from the
  frequency response.
- **Nyquist:** the open loop has no poles outside the unit circle, so stability requires no
  encirclement of −1, which the plot confirms.
- **Sensitivity:** $M_s = \max|1/(1+L)|$ is the inverse of the smallest distance to −1. It bounds both
  margins at once: the worst value, 1.41, by itself guarantees at least 10.7 dB and 41.5°.
- **Supply range:** feedforward makes the crossover almost independent of the input. The small spread left
  comes from the delay, which depends on the duty. Without feedforward, crossover ranges from 3.9 to
  5.2 kHz.

The loop gain was also measured by adding a sine to the duty inside the switching simulation. It agrees
with the model within the 2 % and 1.5° test tolerances at 2, 5, and 15 kHz.

## Load step

Worst case over four step positions within the period and both step directions:

| | 10 V | 12 V | 14 V | Limit |
|---|---|---|---|---|
| Deviation from 5 V | 148 mV | 147 mV | 146 mV | 175 mV |
| Settling to ±1 % | 144 µs | 147 µs | 149 µs | 270 µs |
| Error after 1 ms | 9.6 mV | 11.3 mV | 12.6 mV | 100 mV |

These are one-period averages; about ±9 mV of ripple adds to them. The duty stays between 0.21 and
0.75, so it never reaches the clamps at 0.05 and 0.90, and the linear analysis applies.

The remaining error is about 0.2 %, although the loop contains an integrator. The controller regulates the
*sampled* voltage, and the sample falls near the ripple valley, which is about half the ripple below
the mean. This is a consequence of the sampling instant and not of loop gain.

**Independent check.** The closed-loop run uses a fast simulator that solves each conduction interval
exactly (`python/buck/switching.py`). Its duty sequence was replayed in the ngspice circuit, and the
two period-averaged outputs differ by at most 0.5 mV.

## Limits of this analysis

- The ADC and PWM have unlimited resolution here. $b_0 = 2.58$ per volt is large: an output change of
  1 mV moves the duty by 0.26 %, so converter noise and quantization need separate analysis.
- Margins are for nominal components. [robustness.md](robustness.md) covers their spread.
- Feedforward assumes an exact input reading. An error in its gain changes the loop gain by the same ratio.
- Startup, saturation, and faults are not covered. The clamp here stores the clamped output, which is
  a basic form of anti-windup.
