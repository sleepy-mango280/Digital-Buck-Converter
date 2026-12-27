#include "control.h"

#include "buck/controller.h"
#include "power.h"

#ifdef BUCK_USE_FLOAT
#define ARITHMETIC BUCK_ARITHMETIC_FLOAT
#else
#define ARITHMETIC BUCK_ARITHMETIC_FIXED
#endif

#define FAST_CODE __attribute__((section(".fast_code"), noinline))

static buck_controller controller;
static volatile telemetry_sample latest;
static volatile bool enabled;
static bool gates_on;

void ADC1_2_IRQHandler(void);
void gates_on_at_next_period(void);

FAST_CODE void gates_on_at_next_period(void)
{
    while (!(POWER_TIMER.TIMxISR & HRTIM_TIMISR_REP)) {
    }
    power_gates_on();
}

FAST_CODE void ADC1_2_IRQHandler(void)
{
    const uint32_t start = DWT->CYCCNT;

    ADC1->ISR = ADC_ISR_JEOS;
    POWER_TIMER.TIMxICR = HRTIM_TIMICR_REPC;

    const uint32_t trips = POWER_COMMON.ISR & POWER_TRIPS;
    const buck_input in = {
        .vout = (uint16_t)ADC1->JDR2,
        .vin = (uint16_t)ADC1->JDR1,
        .il = (uint16_t)ADC2->JDR2,
        .enable = enabled,
        .hardware_trip = trips != 0u,
    };
    const buck_output out = buck_controller_step(&controller, &in);
    const bool turn_on = out.gates_on && !gates_on;

    if (out.gates_on) {
        POWER_TIMER.CMP1xR = out.compare;
        if (POWER_TIMER.TIMxISR & HRTIM_TIMISR_REP) {
            latest.late_updates++;
        }
    } else {
        power_gates_off();
        if (!in.enable) {
            POWER_COMMON.ICR = POWER_TRIPS;
        }
    }
    gates_on = out.gates_on;

    latest.vout = in.vout;
    latest.vin = in.vin;
    latest.il = in.il;
    latest.compare = out.compare;
    latest.gates_on = out.gates_on;
    latest.state = (uint8_t)controller.state;
    latest.fault = (uint8_t)controller.fault;
    latest.comparators = (uint8_t)(((trips & POWER_CURRENT_TRIP) ? 1u : 0u)
                                   | ((trips & POWER_VOLTAGE_TRIP) ? 2u : 0u));
    latest.periods++;

    const uint32_t cycles = DWT->CYCCNT - start;
    if (cycles > latest.longest_cycles) {
        latest.longest_cycles = cycles;
    }
    if (turn_on) {
        gates_on_at_next_period();
    }
}

void control_init(void)
{
    buck_controller_init(&controller, ARITHMETIC);
}

void control_enable(bool enable)
{
    enabled = enable;
}

telemetry_sample control_read(void)
{
    telemetry_sample copy;

    do {
        copy = latest;
    } while (copy.periods != latest.periods);
    return copy;
}
