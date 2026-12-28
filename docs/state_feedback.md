# Integral and kalman filter

The design is implemented in `python/buck/state_feedback.py` and analyzed by
`scripts/plot_state_feedback.py`. All results are calculated or simulated; none are hardware
measurements. It is compared with the [voltage-loop compensator](compensator.md) using the same
sensor, sampling instant, computation delay, and duty clamps.

## Regulator

With deviations from the 12 V, 2 A operating point, the sampled plant is
$x[k+1] = \Phi x[k] + \Gamma u[k-1]$ and $y = C_y x$, where $x = (i_L, v_C)$. The regulator state
also holds the delayed duty and the sum of the output error, $q[k+1] = q[k] + y[k]$:

```math
\xi = (i_L,\ v_C,\ u[k-1],\ q),\qquad u[k] = -K\xi[k].
```

The controllability matrix has rank 4, so every mode can be moved. The gain minimizes

```math
J = \sum_k \frac{y^2}{(35\ \text{mV})^2} + \frac{i_L^2}{(0.16\ \text{A})^2}
 + \frac{q^2}{(0.13\ \text{V})^2} + u^2 .
```

With $A$ and $B$ the matrices of the regulator model and $Q$ the state weight, the optimal cost is
$\xi^T S \xi$. Setting the derivative of the one-step cost to zero gives

```math
K = (1 + B^T S B)^{-1} B^T S A,\qquad S = Q + A^T S A - A^T S B\,K .
```

$K = (0.5919,\ 3.3378,\ 1.3410,\ 0.39632)$. The tests check it against python-control and check that
$\xi^T S \xi$ equals the cost summed in simulation.

## Estimator

Only the output voltage is measured, so the current must be estimated. The load is unknown and is
modeled as a third state that changes randomly from period to period, $x_e = (i_L, v_C, i_o)$. Each
period the filter corrects and then predicts:

```math
\hat x_e \leftarrow \hat x_e + M\,(y - C_e\hat x_e),\qquad
\hat x_e[k+1] = \Phi_e\,\hat x_e[k] + \Gamma_e\,u[k-1].
```

With process noise $W$ and measurement variance $r$, the prediction covariance $X$ satisfies the dual
Riccati equation and gives the gain:

```math
X = \Phi_e X\Phi_e^T + W - \Phi_e M C_e X\Phi_e^T,\qquad M = \frac{X C_e^T}{C_e X C_e^T + r}.
```

The assumed standard deviations are 63 mA per period for the load, 0.014 for the duty, and 2 mV for
the measurement. The first two are tuning values, not measured noise. A seeded simulation of 4000 runs
reproduces the variances in $X$ within the 10 % test tolerance.

### What one voltage measurement can reveal

- **Load:** $(\Phi_e, C_e)$ is observable, but weakly. With unit-length columns, the singular values
  of the observability matrix are 1.69, 0.37, and 0.00097.
- **Load and supply error together: not observable.** The smallest singular value is zero to rounding.
  In steady state the output is one number, and any supply error can be explained by some load current.

This limits the current estimate. A supply or duty error is absorbed by the small series resistance, so
**1 % error in input voltage shifts the estimated current by 1.0 A**. In switching simulation:

| Input | Estimate error before the step | After the step | Largest change during the transient |
|---|---|---|---|
| 10 V | +20.2 A | +20.5 A | 0.29 A |
| 12 V | +0.07 A | +0.17 A | 0.15 A |
| 14 V | −14.3 A | −14.4 A | 0.26 A |

The filter assumes 12 V, so its absolute current is meaningless at other inputs. Changes in current are
still tracked, and the integral removes the constant error from the output. The estimate is suitable for
feedback but **must not be used for overcurrent protection**, which needs a current measurement.

## Choosing the weights

The weights were found by a numerical search that minimized the 12 V load-step error subject to the
margin targets at 10, 12, and 14 V, and were then rounded. LQR guarantees no margins once a Kalman filter
supplies the states, so margins were imposed as constraints and checked on the exact sampled model.

At 12 V the closed-loop poles are the regulator poles (radius 0.821, 0.821, 0.004, and 0) together with
the estimator poles (0.991, 0.397, and 0.397), as the separation principle requires. At other inputs the
model no longer matches and stability is checked directly. The largest radius is 0.991 throughout.

## Comparison

To compare the feedback laws alone, both use the 5 kHz crossover target and no supply feedforward, and the
compensator has its pole at 33 kHz. The final compensator is tuned for tolerances instead and adds
feedforward, which would help either law.

Margins at 2 A. Load steps are the worst case over four step positions and both directions.

| | Input | Compensator | LQR + Kalman | Target |
|---|---|---|---|---|
| Crossover | 12 V | 5.04 kHz | 5.12 kHz | ~5 kHz |
| Phase margin | 10 / 12 / 14 V | 56.3 / 56.1 / 55.2° | 52.6 / 52.7 / 52.1° | ≥ 50° |
| Gain margin | 10 / 12 / 14 V | 12.1 / 10.3 / 8.8 dB | 11.8 / 10.1 / 8.6 dB | ≥ 8 dB |
| Deviation | 10 / 12 / 14 V | 156 / 141 / 133 mV | 155 / 141 / 133 mV | ≤ 175 mV |
| Settling to ±1 % | 10 / 12 / 14 V | 146 / 135 / 126 µs | 141 / 129 / 119 µs | ≤ 270 µs |
| Rebound | 12 V | 30 mV | 9 mV | |
| Settling to ±5 mV of final value | 12 V | 748 µs | 213 µs | |
| Area of absolute error | 12 V | 22.1 µV·s | 16.5 µV·s | |
| Deviation, supply step at 2 A | 12→14 / 12→10 V | 200 / 255 mV | 194 / 248 mV | |
| Settling to ±1 %, supply step | 12→14 / 12→10 V | 612 / 620 µs | 1811 / 1839 µs | |
| Duty noise from 2 mV measurement noise | 12 V | 0.0073 | 0.0067 | |
| Worst margins, L and C ±20 % | 10 and 14 V | 41.2°, 5.3 dB | 38.7°, 5.0 dB | |

- **The first dip is the same.** Both loops have the same crossover, delay, and capacitor, and these set
  the deviation. More states do not change that.
- **Load recovery is better.** State feedback removes the slow tail and most of the rebound. The cost is
  about 3° of phase margin and slightly less tolerance to component changes.
- **Supply recovery is worse.** The filter reads a supply change as a load change and corrects it at the
  speed of its slowest pole, 0.991, a time constant of 1.1 ms. The same effect appears as up to 9 dB
  less loop gain at low frequency. The supply steps are instantaneous, which is harsher than a real
  input filter allows, and no target is set for them.
- **Neither design meets the margin targets at every ±20 % corner.** The targets are met for nominal
  components only.
- **It costs more.** The filter and feedback need 17 multiplications per period against 5
  for the difference equation, and depend on a plant model.

**The compensator remains the better choice for the firmware.** Both meet every target for nominal
components. The LQR's faster load recovery lies inside the ±1 % band, while its slower supply recovery
lies outside it. State feedback becomes more attractive if the supply or the current is measured.

The comparison is not between two global optima: the LQR weights were searched numerically, while the
compensator was chosen from a few candidates.

**Independent check.** The duty sequence of the 12 V load step was replayed in ngspice. The
period-averaged outputs differ by at most 0.5 mV.

## Limits of this analysis

- The filter is linear and time-invariant, designed at 12 V and 2 A. It does not measure the supply.
- Measurement noise enters only the linear noise calculation. The switching simulations are noise-free.
- If the duty clamps, the integral holds and the filter uses the clamped duty. No load step here reaches
  the clamps, so this path has not been exercised.
