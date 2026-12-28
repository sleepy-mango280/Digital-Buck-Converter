# Power stage: ripple, losses, and open-loop load step

Component values are in `config/parameters.json`. The equations below are implemented in
`python/buck/power_stage.py` and compared with the ngspice netlists in `spice/`.
All results are calculated or simulated; none are hardware measurements.

Notation: $T = 1/f_{sw}$, duty command $D$, dead time $t_d$ with $\delta = t_d/T$, load current
$I$, inductor ripple $\Delta i$ (peak to peak), $R_{on}$ per switch, winding resistance $R_L$,
capacitor series resistance $R_C$.

## Conduction intervals and duty

The timer delays each turn-on edge by $t_d$. In one period the high side therefore conducts for
$(D-\delta)T$, the low side for $(1-D-\delta)T$, and a body diode for two intervals of $\delta T$.
While the inductor current stays positive, the low-side diode carries both dead-time intervals and
the switch node sits at $-V_F$. Volt-second balance on the inductor gives

```math
V_o + I R_L = (D-\delta)(V_{in} - I R_{on}) - (1-D-\delta) I R_{on} - \delta\,[V_F(I_v) + V_F(I_p)]
```

with valley and peak currents $I_{v,p} = I \mp \Delta i/2$ and the diode drop

```math
V_F(i) = n V_T \ln(1 + i/I_S) + i R_S .
```

At light load, $I \lt \Delta i/2$, the valley current is negative. The high-side diode then conducts in
the rising-edge dead time and holds the switch node at $V_{in} + V_F(|I_v|)$, so that interval adds
to the on-time instead of subtracting from it. The duty is found numerically because $V_F$ depends
on the ripple, which depends on the duty.

## Inductor current ripple

With $V_o$ constant over the on-time $t_{on}$,

```math
\Delta i = \frac{V_{in} - I(R_{on}+R_L) - V_o}{L}\, t_{on} .
```

Straight-line segments replace exponentials, an error of order $RT/2L \approx 0.5$ % on the local
slope, which mostly cancels over a segment because the current passes symmetrically through its mean.

## Output voltage ripple

The load is a constant-current sink, so the capacitor carries the whole triangular ripple. During
the on-time, measured from the valley,

```math
v(t) = R_C\,\Delta i\left(\frac{t}{t_{on}} - \frac12\right)
 + \frac{\Delta i}{2C}\left(\frac{t^2}{t_{on}} - t\right) + \text{const.}
```

The charge delivered between valley and peak is zero, so the capacitor's own voltage is equal at
both instants. The extremum of $v$ is at $t^\ast = t_{on}/2 - R_C C$, which lies inside the interval
only if $R_C C \lt t_{on}/2$. Repeating this for the off-time gives the exact result

```math
\Delta v = \Delta i\left[R_C + \sum_{t_k \in \{t_{on},\,t_{off}\}}
 \frac{\max(t_k/2 - R_C C,\ 0)^2}{2\,C\,t_k}\right].
```

Two checks: $R_C = 0$ gives the textbook $\Delta i T/8C$, and here $R_C C = 6.6$ µs exceeds both half
intervals, so $\Delta v = R_C \Delta i$ exactly. The common sum $\Delta i(R_C + T/8C)$ would overstate
the ripple by 19 %.

**Design consequence.** The ripple is set by ESR, not capacitance: more capacitance at the same ESR
would not reduce it. The ESR zero at $1/(2\pi R_C C) = 24$ kHz also sits above the 5 kHz crossover
target, so it adds only modest phase lead there.

## Losses

A triangular current with mean $I$ has mean square $I^2 + \Delta i^2/12$ over each linear segment,
hence

| Element | Loss |
|---|---|
| High-side channel | $R_{on}(D-\delta)(I^2 + \Delta i^2/12)$ |
| Low-side channel | $R_{on}(1-D-\delta)(I^2 + \Delta i^2/12)$ |
| Inductor winding | $R_L(I^2 + \Delta i^2/12)$ |
| Capacitor ESR | $R_C \Delta i^2/12$ |
| Body diodes | $\delta [V_F(I_v)\lvert I_v\rvert + V_F(I_p) I_p]$ |

**What is left out.** The switches change state instantly and have no capacitance, and no MOSFET part
has been selected. Overlap loss, gate-drive loss, output-capacitance loss, reverse recovery, and
inductor core loss are therefore absent from both the equations and the simulation. As a sense of
scale, overlap alone is about $\tfrac12 V_{in} I (t_r + t_f) f_{sw} = 24$ mW at 2 A for an
illustrative 20 ns of total transition time. Real efficiency will be lower than the figures here,
most noticeably at light load.

## Open-loop load step

Averaged over a period, and with $R = R_{on} + R_L$, a load step $\Delta I$ at fixed duty obeys

```math
L\,\frac{d\tilde\imath}{dt} = -(R+R_C)\,\tilde\imath - \tilde v_C + R_C\,\Delta I,\qquad
C\,\frac{d\tilde v_C}{dt} = \tilde\imath - \Delta I .
```

Let $e = \tilde\imath - \Delta I$. Then $e(0) = -\Delta I$, $\dot e(0) = R_C\Delta I/L$, and

```math
e(t) = e^{-\alpha t}(a\cos\omega_d t + b\sin\omega_d t),\quad
\alpha = \frac{R+R_C}{2L},\quad \omega_d = \sqrt{\frac{1}{LC}-\alpha^2},
```

```math
a = -\Delta I,\quad b = \frac{R_C\Delta I/L + \alpha a}{\omega_d},\qquad
\tilde v_o = -R\,\Delta I - L\dot e - R e .
```

The resonance is at 1.57 kHz with characteristic impedance $\sqrt{L/C} = 0.46\ \Omega$ and damping
ratio $\zeta = \tfrac{R+R_C}{2}\sqrt{C/L} = 0.087$. An uncontrolled step therefore rings for
milliseconds. The dead-time diode adds its dynamic resistance to $R$ for a fraction $2\delta$ of the
period, a change of about 0.2 % in the damping, which is neglected.

The averaged equation describes one-period means. It says nothing about ripple, nor about anything
faster than roughly $f_{sw}/2$, and it assumes both switches keep operating complementarily.

## Limits for the regulated load step

**Deviation.** Above resonance the output impedance approaches $R_C + 1/sC$, and near crossover the
loop gain behaves as $\omega_c/s$. The capacitive part of the closed-loop impedance is then
$1/[C(s+\omega_c)]$, whose step response rises to $\Delta I/(\omega_c C)$. The ESR part cannot exceed
$R_C\Delta I$. Adding the two peaks, which do not in fact coincide, gives the limit

```math
\Delta V_{max} = \Delta I\left(\frac{1}{\omega_c C} + R_C\right) = 145 + 30 = 175\ \text{mV}
\quad (3.5\,\%\ \text{of}\ V_o).
```

**Settling time.** The band is ±1 % (50 mV), half of the 2 % static error budget. A compensator that
crosses over above resonance needs its two zeros near $\omega_0 = 1/\sqrt{LC}$ to cancel the
resonant phase lag, and closed-loop poles are drawn towards those zeros. Taking a double pole at
$\omega_0$ as the slowest mode, the envelope $(1+x)e^{-x}$ with $x = \omega_0 t$ must fall to
$50/175$, so $x = 2.51$. Adding 1.5 periods of control delay,

```math
t_s = \frac{2.51}{\omega_0} + 1.5\,T = 270\ \text{µs}.
```

**Is this reachable?** Even with full duty applied instantly, the current deficit falls only at
$(V_{in}-V_o)/L$. At the lowest input this gives a floor of 32 mV, essentially the ESR step. The
175 mV limit is therefore set by the chosen crossover and not by the power stage.

**Assumptions to verify.** The limit uses the approximate loop shape $\omega_c/s$, ignores the extra
peaking of a loop with finite phase margin, and assumes that the duty does not saturate. It is a
design requirement and not a prediction, and has to be checked against the finished controller. The
[finished compensator](compensator.md) places its zeros at 900 Hz instead of at the resonance, so the
settling argument does not describe it. The limit stays as the requirement, and simulation shows that it is met.

## Agreement with switching simulation

Largest difference between the equations and ngspice over 10, 12, and 14 V input, from
`scripts/plot_power_stage.py`:

| Quantity | 0.5 A to 2 A | 0.1 A and 0.2 A |
|---|---|---|
| Inductor current ripple | 0.02 % | 0.28 % |
| Output voltage ripple | 0.08 % | 0.43 % |
| Total loss | 0.73 % | 1.6 % |

The mean output voltage is within 0.7 mV of 5 V everywhere, which confirms the duty equation. The
larger light-load differences are expected, since the current then changes appreciably, relative to
its own value, within a dead-time interval that the equations treat as constant.

Both sides share the same idealized elements. The agreement validates the algebra and the netlist
against each other, and is not evidence that real hardware would match.
