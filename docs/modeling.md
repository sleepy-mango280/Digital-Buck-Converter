# Averaged and small-signal models

The equations are implemented in `python/buck/averaged.py` and compared with the ngspice switching
circuit by `scripts/plot_small_signal.py`. All results are calculated or simulated; none are hardware
measurements. Notation follows [power_stage.md](power_stage.md).

## Switched equations

The state is $x = [i_L,\ v_C]^T$. The output voltage includes the ESR drop:

```math
v_o = v_C + R_C (i_L - i_o).
```

In every interval of the period the same two equations hold, and only the switch-node voltage
$v_{sw}$ differs:

```math
L\,\dot{\imath}_L = v_{sw} - R_L i_L - v_o,\qquad C\,\dot v_C = i_L - i_o
```

| Interval | Fraction of the period | $v_{sw}$ |
|---|---|---|
| High side on | $d - \delta$ | $v_{in} - R_{on} i_L$ |
| Low side on | $1 - d - \delta$ | $-R_{on} i_L$ |
| Dead time, two intervals | $2\delta$ | $-V_F(i_L)$ |

In matrix form both switch intervals share

```math
A_1 = A_2 = \begin{bmatrix} -\dfrac{R_{on}+R_L+R_C}{L} & -\dfrac1L \\[2mm] \dfrac1C & 0\end{bmatrix}
```

because the two switches have equal resistance. Switching therefore changes only the *input* of a
linear circuit, and not its dynamics. State-space averaging normally relies on the ripple being small
so that $e^{A_1 t_1}e^{A_2 t_2} \approx e^{A_1 t_1 + A_2 t_2}$. With $A_1 = A_2$ this holds exactly, and
the only approximation left is the diode during dead time. That is why the agreement below is far
better than is usual for averaged models. It would weaken with unequal switch resistances.

## Averaged equations

Weighting each interval by its duration,

```math
L\,\dot{\imath}_L = (d-\delta)(v_{in} - R_{on} i_L) - (1-d-\delta)R_{on} i_L - 2\delta V_F(i_L) - R_L i_L - v_o .
```

The model is nonlinear in two places: the product $d v_{in}$ and the diode law. Setting the
derivatives to zero gives $i_L = I_o$ and an explicit duty,

```math
D = \delta + \frac{V_o + I_o[R_L + (1-2\delta)R_{on}] + 2\delta V_F(I_o)}{V_{in}} .
```

## Linearization

The Jacobians at the operating point, for inputs $u = [d,\ v_{in},\ i_o]^T$, are

```math
A = \begin{bmatrix} -\dfrac{R + R_C}{L} & -\dfrac1L \\[2mm] \dfrac1C & 0 \end{bmatrix},\quad
B = \begin{bmatrix} \dfrac{V_{in}}{L} & \dfrac{D-\delta}{L} & \dfrac{R_C}{L} \\[2mm] 0 & 0 & -\dfrac1C \end{bmatrix},
```

```math
C_y = [\,R_C\ \ 1\,],\quad D_y = [\,0\ \ 0\ \ {-R_C}\,],\qquad
R = R_L + (1-2\delta)R_{on} + 2\delta\left(\frac{nV_T}{I_o} + R_S\right).
```

The last term in $R$ is the diode's dynamic resistance. In $\partial f/\partial d$ the two $R_{on} i_L$
terms cancel, so the duty gain is exactly $V_{in}/L$, independent of load. The tests check every entry
against complex-step derivatives of the nonlinear model, which have no subtraction error.

## Transfer functions

With $\Delta(s) = 1 + s(R+R_C)C + s^2LC$,

```math
G_{vd} = \frac{V_{in}(1+sR_CC)}{\Delta(s)},\qquad
G_{vg} = \frac{(D-\delta)(1+sR_CC)}{\Delta(s)},\qquad
Z_o = \frac{(R+sL)(1+sR_CC)}{\Delta(s)} .
```

$Z_o$ is defined as $-\hat v_o/\hat\imath_o$.

At 12 V and 2 A: resonance at 1.565 kHz with damping ratio 0.087, and an ESR zero at 24.1 kHz.

**What this means for the compensator**

- At the 5 kHz target the plant has a gain of 2.5 dB and a phase of −165°. Reaching a 50° margin takes
  at least 35° of phase lead, *before* allowing for delay and integral action, so two compensator zeros
  are needed.
- ESR provides 13° of that phase at 5 kHz. The margin therefore depends on a capacitor property that
  varies with temperature and age.
- $G_{vd}$ is proportional to $V_{in}$. From 10 V to 14 V the loop gain rises by
  $20\log_{10}1.4 = 2.9$ dB, which moves the crossover. Scaling the duty by $1/v_{in}$ would remove this.
- All poles and zeros lie in the left half-plane. There is no right-half-plane zero as in a boost
  converter, so only delay and saturation limit the bandwidth.
- The constant-current load adds no damping. A 2.5 Ω resistor drawing the same 2 A would add
  $\tfrac{1}{2R_{load}}\sqrt{L/C} \approx 0.09$ to the damping ratio, about double it, so this is the
  conservative choice.

## Frequency response of the switching circuit

A small sine is added to the duty, supply, or load of the ngspice circuit. The output is projected
onto the perturbation frequency over 2 ms, a whole number of both perturbation and switching periods,
so that the switching ripple cancels.

The duty is naturally sampled: each turn-off edge falls where a sawtooth crosses the instantaneous
duty. A digital PWM instead holds its compare value for the period. That adds delay, which belongs to
the control loop and not to the power stage, and is deliberately absent here.

Largest differences over nine frequencies from 500 Hz to 40 kHz:

| Response | Gain | Phase |
|---|---|---|
| Duty to output | 0.39 % | 0.29° |
| Supply to output | 0.55 % | 0.36° |
| Output impedance | 0.34 % | 0.16° |

All of these occur at 1.5 kHz, next to the lightly damped resonance, where a small error in damping
has the most effect. The test tolerances are 2 % and 1.5°. They are small compared with component
tolerances and with the margin targets, yet tight enough to reveal a missing term: leaving out ESR
would change the duty response by 13° at 5 kHz and by 28 % in gain at 1.5 kHz.

## Large steps

The duty is lowered by 0.05 while the supply rises from 12 V to 14 V.

- **Linearized model:** it drops the product $\hat d \hat v_{in} = -0.05 \times 2$ V and settles
  0.1 V too high. The simulation confirms an error of 99.7 mV.
- **Nonlinear averaged model:** it stays within 2 mV of ngspice, once ngspice is averaged over the
  position of the step within the switching period.
- **A single step** differs from the model by up to 34 mV, depending on that position. The circuit
  receives the volt-seconds of the changed pulse at a particular moment, whereas the averaged model
  spreads them over the period. The timing difference acts as an initial current error and rings at the
  LC resonance.

## Where the models stop being valid

- **Time scale:** averages say nothing about ripple, and individual events are uncertain by up to one
  period, as shown above. The plant gain is accurate to at least 40 kHz, but once the duty is updated
  only once per period, no averaged model of the closed loop holds beyond $f_{sw}/2 = 50$ kHz.
- **Current reversal:** when the valley current changes sign, below about 0.31 A at 12 V, the
  rising-edge dead time adds to the on-time instead of subtracting. The mean switch-node voltage then
  shifts by $\delta(V_{in}+2V_F) \approx 0.13$ V. The equations here assume positive current, and the
  code rejects trajectories whose mean current reverses. It does not detect a reversed valley alone.
- **Linearized model:** use it only for small excursions. Startup, saturation, and large supply changes
  need the nonlinear or the switching model.
- **Circuit idealizations:** the omissions listed in [power_stage.md](power_stage.md) apply here too.
  Real switching losses would add some damping.
