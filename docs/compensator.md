# Voltage-loop compensator

The design is implemented in `python/buck/compensator.py` and analyzed by
`scripts/plot_compensator.py`. All results are calculated or simulated; none are hardware
measurements. The plant models come from [modeling.md](modeling.md).

## Timing and the sampled plant

The output is sampled at the start of a switching period. The new duty takes effect in the next
period, which leaves almost a full period for conversion and computation.

A small duty change $\hat d$ moves only the falling edge, so the inductor sees a voltage impulse of
area $V_{in}\hat d\,T$ at time $DT$. Between edges the circuit is linear, which gives an exact
small-signal model with $\Phi = e^{AT}$:

$$x[k+1] = \Phi x[k] + \Gamma\,\hat d[k-1],\qquad
\Gamma = e^{A(1-D)T}\begin{bmatrix} V_{in}T/L \\ 0\end{bmatrix},\qquad
G(z) = z^{-1} C_y (zI-\Phi)^{-1}\Gamma .$$

The total delay is $(1+D)T$, or 14.4 µs at 12 V. The averaged design below uses the usual $1.5\,T$,
which is slightly pessimistic for $D < 0.5$. All final margins use the exact model.

## Structure

$$C(s) = K\,\frac{1 + 2\zeta s/\omega_z + s^2/\omega_z^2}{s\,(1+s/\omega_p)}$$

The integrator removes static error, the zero pair supplies phase lead, and the pole limits
high-frequency gain. Phase budget at 5 kHz:

| Contribution | Phase |
|---|---|
| Plant | −164.8° |
| Delay, $1.5\,T$ | −27.0° |
| Integrator | −90.0° |
| Zero pair, 900 Hz, $\zeta = 0.7$ | +165.4° |
| Pole, 33 kHz | −8.6° |
| **Total** | **−125.0°**, a margin of 55° |

The gain $K = 775$ follows from $|L(j\omega_c)| = 1$.

## Choosing the zeros and the pole

Worst phase and gain margin over 10, 12, and 14 V, and worst 1 A load step at 12 V:

| Zeros | $\zeta$ | Pole | Phase margin | Gain margin | Deviation | Settling |
|---|---|---|---|---|---|---|
| **900 Hz** | **0.7** | **33 kHz** | **55.2°** | **8.8 dB** | **141 mV** | **135 µs** |
| 1565 Hz | 0.7 | 33 kHz | 43.1° | 8.7 dB | 139 mV | 236 µs |
| 1565 Hz | 0.3 | 33 kHz | 57.4° | 8.2 dB | 138 mV | 377 µs |
| 900 Hz | 0.7 | 24 kHz | 51.7° | 9.1 dB | 147 mV | 131 µs |
| 900 Hz | 0.7 | 45 kHz | 57.8° | 8.5 dB | 137 mV | 138 µs |

- **Zeros on the resonance** are the usual starting point. With $\zeta = 0.7$ they miss the phase
  target. With $\zeta = 0.3$ they meet it, but the closed-loop poles are drawn to lightly damped zeros
  and the load step settles slowly.
- **Zeros below the resonance** give more lead at crossover and stay well damped. The cost is less
  integral gain, so the last few tens of millivolts recover slowly, inside the ±1 % band.
- **The pole** trades phase margin against gain margin. Placing it at 24 kHz would cancel the ESR zero.
  At 33 kHz neither margin is close to its limit.

## Discretization

Tustin's method, $s = \frac{2}{T}\frac{1-z^{-1}}{1+z^{-1}}$, maps the left half-plane into the unit
circle and keeps the integrator at $z = 1$. It gives

$$u[k] = b_0 e[k] + b_1 e[k-1] + b_2 e[k-2] - a_1 u[k-1] - a_2 u[k-2]$$

with $b = (2.5661,\ -4.9291,\ 2.3709)$ and $a = (1,\ -0.98197,\ -0.018032)$ for $e$ in volts and $u$
as a duty ratio.

**Prewarping is not used.** Tustin shifts frequencies by $\tan(\omega T/2)/(\omega T/2)$, only 0.8 %
at 5 kHz. Prewarping there changes the crossover from 5036 Hz to 5002 Hz, the phase margin by 0.03°,
and the gain margin by 0.06 dB. That is far below the effect of component tolerances.

## Stability and margins

At 2 A, from the exact sampled model:

| Input | Crossover | Phase margin | Gain margin | $M_s$ | Largest pole radius |
|---|---|---|---|---|---|
| 10 V | 4.32 kHz | 56.3° | 12.1 dB | 1.40 | 0.962 |
| 12 V | 5.04 kHz | 56.1° | 10.3 dB | 1.50 | 0.956 |
| 14 V | 5.79 kHz | 55.2° | 8.8 dB | 1.63 | 0.945 |

- **Poles:** the closed-loop poles are the roots of $z\,\det(zI-\Phi)\,a(z) + n(z)\,b(z)$, where
  $n(z)/\det(zI-\Phi)$ is the plant before the computation delay. All lie inside the unit circle. The
  tests raise the gain until a pole reaches the circle and recover the gain margin found from the
  frequency response.
- **Nyquist:** the open loop has no poles outside the unit circle, so stability requires no
  encirclement of −1, which the plot confirms.
- **Sensitivity:** $M_s = \max|1/(1+L)|$ is the inverse of the smallest distance to −1. It bounds both
  margins at once: the worst value, 1.63, by itself guarantees at least 8.3 dB and 35.8°.
- **Supply range:** loop gain is proportional to $V_{in}$, so the highest input has the least gain
  margin. The targets hold without supply feedforward.

The loop gain was also measured by adding a sine to the duty inside the switching simulation. It agrees
with the model within the 2 % and 1.5° test tolerances at 2, 5, and 15 kHz.

## Load step

Worst case over four step positions within the period and both step directions:

| | 10 V | 12 V | 14 V | Limit |
|---|---|---|---|---|
| Deviation from 5 V | 156 mV | 141 mV | 133 mV | 175 mV |
| Settling to ±1 % | 146 µs | 135 µs | 126 µs | 270 µs |
| Final error | 9.7 mV | 11.0 mV | 12.0 mV | 100 mV |

These are one-period averages; about ±9 mV of ripple adds to them. The duty stays between 0.19 and
0.70, so it never reaches the clamps at 0.05 and 0.90, and the linear analysis applies.

The final error is 0.2 %, although the loop contains an integrator. The controller regulates the
*sampled* voltage, and the sample falls near the ripple valley, which is about half the ripple below
the mean. This is a consequence of the sampling instant and not of loop gain.

**Independent check.** The closed-loop run uses a fast simulator that solves each conduction interval
exactly (`python/buck/switching.py`). Its duty sequence was replayed in the ngspice circuit, and the
two period-averaged outputs differ by at most 0.3 mV.

## Limits of this analysis

- The ADC and PWM have unlimited resolution here. $b_0 = 2.57$ per volt is large: an output change of
  1 mV moves the duty by 0.26 %, so converter noise and quantization need separate analysis.
- Margins are for nominal components. Capacitance and ESR tolerances will spread them.
- Startup, saturation, and faults are not covered. The clamp here stores the clamped output, which is
  a basic form of anti-windup.
