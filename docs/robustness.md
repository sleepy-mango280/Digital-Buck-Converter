# Identification and robustness

Two questions follow from the margin targets: how many real units meet them, and can a unit measure its own
components? All results are calculated or simulated; none are hardware measurements.
`scripts/plot_robustness.py` produces them from fixed random seeds.

## Identification

### Method

A ±0.5 % pseudo-random signal is added to a fixed duty at 12 V and 2 A, and the sampled output and
inductor current are recorded for about 51 ms, of which the first 10 ms are discarded. The data come from
the switching model, with 2 mV and 10 mA rms noise and 12-bit rounding. The output moves by about 0.35 V
peak to peak. From the [sampled plant](compensator.md), with $d[k]$ the duty applied in period $k$:

```math
y[k] = -a_1 y[k-1] - a_2 y[k-2] + b_1 d[k-1] + b_2 d[k-2] = \varphi[k]^T\theta .
```

Recursive least squares updates $\theta$ after each sample. With $z = \varphi$ it is ordinary least squares:

```math
g = \frac{Pz}{1 + \varphi^T P z},\qquad
\theta \leftarrow \theta + g\,(y - \varphi^T\theta),\qquad
P \leftarrow P - g\,\varphi^T P .
```

**Ordinary least squares fails here.** Noise in $y$ also enters $\varphi$, so the two are correlated and
the estimate is biased however long the record is. The damping ratio comes out as 0.95 to 1.0 instead of
0.07 to 0.10.

**Instrumental variables fix it.** $z$ is built from the output of the previous model driven by the known
duty, which has no measurement noise. Filtering all signals by $1/A$ of the previous model reduces the
variance. Five passes over the record are used, so this runs after recording, not during control.

### Component values

The output voltage alone cannot give them. Scaling $L$ and all resistances by $k$ and $C$ by $1/k$ leaves
the duty-to-output response unchanged. The loop margins need only that response, but component values also
need the measured current, which sets the scale.

| Largest error over 40 random units | $L$ | $C$ | ESR | Series resistance |
|---|---|---|---|---|
| | 0.36 % | 0.34 % | 2.6 % | 1.8 % |

These errors assume that the input voltage and sensor gains are exact. An error in the current gain
passes directly into $L$ and $C$.

## Monte Carlo study

2000 units are drawn with independent, uniform values. **The tolerances are assumptions:** $L$ and $C$
±20 %, ESR ±50 %, winding and switch resistance ±30 %. Input is 10–14 V and the margin load is 0.5–2 A.
Each unit gets one 1 A ↔ 2 A step with random direction and position. Intervals are 95 % Clopper-Pearson.

| Units meeting | Present design |
|---|---|
| Phase margin ≥ 50° | 98.5 % |
| Gain margin ≥ 8 dB | 98.4 % |
| Deviation ≤ 175 mV | 99.5 % |
| Settling ≤ 270 µs | 99.85 % |
| **Every target** | **96.2 %** (95.3–97.0 %) |

**Not every unit meets every target.** All are stable. The worst phase margin is 45.2° and the worst gain
margin 6.9 dB. Overshoot past 5 V after the step has a median of 26 mV and a maximum of 53 mV, or 1.1 %. It
includes the roughly 10 mV offset from sampling near the ripple valley.

The strongest influences, by rank correlation:

- **Phase margin:** ESR (0.84) and $C$ (0.45). Low ESR removes phase lead at crossover.
- **Gain margin:** $L$ (0.69), ESR (−0.51), and $C$ (0.48).
- **Deviation:** $L$ (0.65), $C$ (−0.49), and ESR (−0.31).

### How the design was chosen

| Design | Worst phase margin | Worst gain margin | Largest deviation | Units meeting every target |
|---|---|---|---|---|
| **Present: 4.5 kHz, 45 kHz pole, feedforward** | **45.2°** | **6.9 dB** | **181 mV** | **96.2 %** |
| Same, without feedforward | 46.3° | 6.0 dB | 191 mV | 89.5 % |
| 5 kHz, 33 kHz pole, no feedforward | 39.7° | 5.3 dB | 184 mV | 77.2 % |
| Present, calibrated per unit | 48.4° | 8.2 dB | 189 mV | 94.9 % |

- **Nominal margins are not enough.** The 5 kHz design meets every target with nominal parts, but fails
  for almost a quarter of the units.
- **Margin and speed trade against each other.** The lower crossover raises both margins but allows a
  slightly deeper dip. The higher pole gives back some phase.
- **Feedforward** removes the input voltage from the loop gain, which was one of the largest influences.
- **Calibration** identifies each unit, then recomputes the zeros and the gain. It improves the margins, but
  it also slows units with small $L$ and $C$, and more of them miss the deviation limit. It is not worth its
  cost here. With identified instead of true values, margins change by at most 0.006° and 0.012 dB over 40
  units, so identification accuracy is not the limit.
- **No option reaches 100 %.** Tighter parts, above all a controlled ESR, would help more than tuning.

**Check with the C controller.** The eight units with the largest deviation were run again with the
compiled controller. Deviations agree within 0.5 %, the largest is 181 mV, and no fault trips.

## Limits of this analysis

- The percentages depend directly on the assumed tolerances and on uniform, independent values. Real
  components are usually closer to nominal, but some effects, such as temperature, shift all parts together.
- Sensor gain errors, including that of the feedforward input, inductor saturation, and capacitance loss with voltage are not included.
- Identification uses a constant-current load. A resistive load adds damping and would appear as a change
  in the estimated resistances.
