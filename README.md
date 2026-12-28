# Digital Buck Converter

A digitally controlled synchronous buck converter: 12 V to 5 V at up to 2 A, switching at 100 kHz. The
repository contains the ngspice circuit, the control design in Python, a portable C controller, and firmware
for an STM32 NUCLEO-G474RE.

**Everything here is calculated or simulated. No hardware has been built or measured, and the firmware has
only run in a processor emulator.**

![Load-step responses from ngspice, the averaged model, and the C controller](results/load_step_comparison.png)

A 1 A to 2 A load step, simulated in three ways. The compiled C controller, running against a switching model,
stays within 0.9 mV of ngspice. The averaged model sits about 9 mV lower because it has no ripple: the real
loop samples near the ripple valley and therefore regulates the mean slightly high.

## System

```mermaid
flowchart LR
  VIN["Input<br/>10–14 V"] --> SW["Half bridge<br/>100 kHz"]
  SW --> LC["47 µH, 220 µF"]
  LC --> OUT["Output<br/>5 V, 2 A"]

  subgraph MCU["STM32G474"]
    ADC["12-bit ADC"] --> CTRL["C controller<br/>soft start, compensator,<br/>feedforward, fault checks"]
    CTRL --> PWM["High-resolution timer<br/>100 ns dead time"]
    CMP["Comparators<br/>4.5 A, 5.8 V"] -->|shutdown| PWM
  end

  VIN -->|voltage| ADC
  LC -->|current| ADC
  OUT -->|voltage| ADC
  LC -->|current| CMP
  OUT -->|separate divider| CMP
  PWM -->|gate signals| SW
```

The controller samples once per period, and the new duty takes effect one period later. It is a compensator
with an integrator, two zeros, and a pole, in fixed-point arithmetic:

```math
C(s) = K\,\frac{1 + 2\zeta s/\omega_z + s^2/\omega_z^2}{s\,(1 + s/\omega_p)}
```

Its output $u$ is the duty needed at 12 V. The applied duty $d$ is scaled by the measured input voltage, so a
supply change is corrected before it builds up an output error:

```math
d = u\,\frac{12\ \text{V}}{V_{in}}
```

## Results

Nominal components, worst case over 10, 12, and 14 V input:

| | Result | Target |
|---|---|---|
| Crossover | 4.5 kHz | about 5 kHz |
| Phase margin | 58.0° | ≥ 50° |
| Gain margin | 11.0 dB | ≥ 8 dB |
| Error 1 ms after a load step | 0.25 % | < 2 % |
| Deviation, 1 A ↔ 2 A, C controller | 148 mV | ≤ 175 mV |
| Settling to ±1 %, C controller | 158 µs | ≤ 270 µs |
| Interrupt time, estimated from compiled code | 4.9 µs | < 10 µs |

The deviation and settling limits are derived in [docs/power_stage.md](docs/power_stage.md).

**Component tolerances:** of 2000 simulated units with assumed tolerances, 96.2 % meet every target. All are
stable, but the worst has 45.2° of phase margin, 6.9 dB of gain margin, and 181 mV of deviation. Crossover was
lowered from 5 kHz to 4.5 kHz to raise the margins of such units. See [docs/robustness.md](docs/robustness.md).

**Efficiency** is 97.7 % at 2 A, counting conduction and dead-time losses only. Real efficiency will be lower,
because switching, gate-drive, and inductor core losses are not modeled.

## Setup

Developed and tested on macOS with Apple silicon and Python 3.14. A C compiler is required.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

ngspice must be on `PATH`, or its location set in the `NGSPICE` environment variable. Without a package for
your system, `./tools/build_ngspice.sh` builds version 47 into `.tools/`.

## Build and test

```sh
./tools/build_controller.sh
./tools/build_firmware.sh
.venv/bin/python -m pytest -q -n 4 --dist loadfile
```

- `build_controller.sh` builds the C controller for this computer and runs its C tests, with and without
  sanitizers.
- `build_firmware.sh` writes `build/firmware/buck_firmware.elf`. The first run downloads ST's register
  definitions and, on Apple silicon, the ARM compiler (about 1 GB installed). On other systems, install
  `arm-none-eabi-gcc` first.
- `pytest` runs every check, including those against ngspice and in the emulator.

Each script in `scripts/` regenerates its figures and numbers in `results/`. For the figure above:

```sh
.venv/bin/python scripts/plot_comparison.py
```

VS Code has tasks for all of these and debug configurations for Python, the C tests, and the board. Flashing
and debugging need OpenOCD and have not been tried.

**Before connecting a power stage**, read the checklist in [docs/firmware.md](docs/firmware.md). Sensor scaling
and comparator delay are assumptions that need a measurement.

## Repository

| Folder | Contents |
|---|---|
| `config/` | `parameters.json`, the only source of values for ngspice, Python, and C |
| `spice/` | Circuit netlists |
| `python/buck/` | Models, control design, simulation, and analysis |
| `controller/` | Portable C11 controller and its tests |
| `firmware/` | STM32 hardware setup, control interrupt, and telemetry |
| `scripts/` | Generate everything in `results/` |
| `tests/` | Python tests |
| `tools/` | Build scripts |

## Documentation

| Page | Contents |
|---|---|
| [Power stage](docs/power_stage.md) | Ripple, losses, load-step limits |
| [Modeling](docs/modeling.md) | Averaged and small-signal models, where they stop being valid |
| [Compensator](docs/compensator.md) | Sampled plant, compensator design, stability margins |
| [State feedback](docs/state_feedback.md) | LQR with a Kalman filter, compared with the compensator |
| [Embedded controller](docs/embedded_controller.md) | Fixed-point arithmetic, startup, fault handling |
| [Software in the loop](docs/software_loop.md) | The C controller against a switching converter model |
| [Robustness](docs/robustness.md) | Component identification and Monte Carlo study |
| [Firmware](docs/firmware.md) | Pins, timing, protection, execution time |

## License

See [LICENSE](LICENSE).
