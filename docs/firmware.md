# STM32 firmware

The firmware in `firmware/` runs the [embedded controller](embedded_controller.md) on a NUCLEO-G474RE. It
links the same C library that the simulations use. **It has not been run on hardware.** It compiles without
warnings, and the compiled program was checked in a processor emulator, as described below.

`tools/build_firmware.sh` fetches the compiler and ST's register definitions into `.tools/` if they are
missing, then builds `build/firmware/buck_firmware.elf`. It also builds a floating-point version for
comparison. `scripts/report_firmware.py` produces the numbers on this page.

| File | Role |
|---|---|
| `firmware/src/board.c` | Clock, pins, UART, watchdog |
| `firmware/src/power.c` | PWM, dead time, ADC timing, comparators |
| `firmware/src/control.c` | Control interrupt |
| `firmware/src/telemetry.c` | Text output, also tested on the host |
| `firmware/src/main.c` | Start button, telemetry, exceptions |

## Connections

| Pin | Header | Signal |
|---|---|---|
| PA8, PA9 | D7, D8 | High-side and low-side gate signals, active high |
| PA0 | A0 | Output voltage, 0.5 V/V |
| PA1 | A1 | Inductor current, 0.25 V/A around 1.65 V |
| PC0 | A5 | Input voltage, 0.15 V/V |
| PB0 | A3 | Output voltage through a **separate** 0.5 V/V divider |
| PA2, PA3 | | Telemetry through the on-board debugger, 115200 baud |
| PC13 | | Blue button: starts, stops, and clears a fault |

The gate driver needs its own pull-down resistors, because the pins float during reset. The sampling time is
only 153 ns, so each analog input needs a low source impedance or a buffer.

## Timing of one period

The high-resolution timer counts 54400 steps per period and also triggers the ADC, so sampling cannot drift
relative to switching.

| Time | Event |
|---|---|
| −0.67 µs | Timer triggers both ADCs |
| −0.15 to 0 µs | Output voltage and inductor current are sampled together |
| 0 | Period starts, the previous duty takes effect |
| 0.29 µs | Conversions finish, the interrupt starts |
| ≤ 5.2 µs | New duty is written to the preload register |
| 10 µs | Next period starts, the new duty takes effect |

- **Sampling ends as the period starts,** which is the instant all models use. The input voltage is sampled
  0.45 µs earlier. At the 90 % duty limit, the high side turns off 0.33 µs before the trigger, so no switching
  edge falls inside a conversion of the output voltage or current until the samples have been taken.
- **Preload:** a new duty is applied only at a period boundary. A late one is counted in the telemetry.
- **Dead time** is 100 ns on both edges, in steps of 0.74 ns.
- **Starting:** the gates turn on at the start of a period. Otherwise the low side could conduct for the
  rest of a period and discharge the output.

## Protection

| Layer | Acts on | Response |
|---|---|---|
| Current comparator | 4.5 A | Timer turns both gates off without software |
| Voltage comparator, own divider | 5.8 V | Same |
| Processor lock-up | Failed exception handler | Same |
| Software checks | [Faults](embedded_controller.md) | Gates off in the same interrupt |
| Processor exception | Memory or instruction error | Gates off, then watchdog reset |
| Watchdog | No control interrupts for about 20 ms | Reset, gates off |
| Debugger halt | | Timer turns both gates off |

A hardware shutdown stays latched in the timer until the converter is stopped with the button. Comparator
thresholds come from the internal DAC and are locked after setup.

**If the control interrupt stops, the last duty stays active** until the watchdog acts. Only the comparators
protect the converter during that time.

## Execution time

The interrupt and the controller run from zero-wait memory (CCM). Their code contains no loops and no library
calls, so the longest path through the compiled instructions can be found exactly. Each instruction is
charged its documented Cortex-M4 cost or more, and every memory access in the interrupt routine is charged
8 extra cycles for the peripheral bus.

| | Cycles at 170 MHz | Time |
|---|---|---|
| Longest path, interrupt and controller | 790 | 4.65 µs |
| Interrupt entry and exit, with floating-point registers | 47 | 0.28 µs |
| **Worst-case estimate** | **837** | **4.9 µs of 10 µs** |

The new duty is ready no later than 5.2 µs into the period. The longest path found while running startup, a
load step, and a short circuit has 724 cycles by the same count. The compensator itself takes 123 cycles in
fixed point and 129 in floating point, so **fixed point is used**.

This is an estimate: the bus cost is assumed, not measured. The firmware measures its own longest interrupt,
without entry and exit, and reports it. The first period after starting also waits for the period boundary,
which neither number includes.

## Checks in the emulator

The compiled program runs in the Unicorn processor emulator, with the peripherals replaced by simple stand-ins:

- **Setup:** the values written to the clock, timer, ADC, DAC, comparator, and pin registers match the shared
  parameters.
- **Control:** with the interrupt routine connected to the [converter model](software_loop.md), startup, a
  load step, a short circuit, and an input fault give the same duty and gate state in every period as the host
  library. The floating-point version differs by at most one timer step.
- **Operation:** the button starts the converter, a fault turns the gates off, and telemetry reports the state.

The emulator does not model the peripherals. It cannot show that the timer, ADC, or comparators behave as the
reference manual describes.

## Telemetry

Ten lines per second: state, fault, comparators, output (mV), input (mV), current (mA), duty (0.1 %), longest
interrupt (ns), and late updates. State and fault use the numbers in `controller/include/buck/controller.h`.
The comparator field adds 1 for current and 2 for voltage.

## Before connecting a power stage

These points are assumptions or need a measurement:

1. Check both gate signals and the dead time with an oscilloscope, without input voltage.
2. Check that sampling ends at the period start. The ADC trigger delay is assumed to be 3 ADC cycles.
3. Read the longest interrupt time and confirm that there are no late updates.
4. Raise each comparator input slowly and confirm the threshold and the shutdown delay, assumed to be 200 ns.
5. Start with a current-limited supply. Switching noise may trip the current comparator, which has 20 mV of
   hysteresis but no filter or blanking.
