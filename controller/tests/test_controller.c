#include <stdio.h>
#include <stdlib.h>

#include "buck/controller.h"
#include "buck_config.h"

#define CHECK(condition)                                                  \
    do {                                                                  \
        if (!(condition)) {                                               \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                      \
        }                                                                 \
    } while (0)

#define VIN_NORMAL ((BUCK_VIN_START + BUCK_VIN_OVER) / 2)
#define MIN_TICKS ((uint16_t)(BUCK_DUTY_MIN_F * BUCK_PWM_TICKS + 0.5f))
#define MAX_TICKS ((uint16_t)(BUCK_DUTY_MAX_F * BUCK_PWM_TICKS + 0.5f))

static buck_input normal(void)
{
    return (buck_input){.vout = BUCK_VOUT_REFERENCE, .vin = VIN_NORMAL, .il = BUCK_IL_ZERO,
                        .enable = true};
}

static buck_controller running(buck_arithmetic arithmetic)
{
    buck_controller c;
    const buck_input in = normal();

    buck_controller_init(&c, arithmetic);
    CHECK(buck_controller_step(&c, &in).gates_on);
    CHECK(c.state == BUCK_RUN);
    return c;
}

static int samples_until_fault(buck_controller *c, const buck_input *in, buck_fault expected)
{
    for (int n = 1; n <= 10; n++) {
        const buck_output out = buck_controller_step(c, in);
        if (c->state == BUCK_FAULT) {
            CHECK(!out.gates_on && out.compare == 0);
            CHECK(c->fault == expected);
            return n;
        }
        CHECK(out.gates_on);
    }
    return 0;
}

static void test_waits_for_valid_start(buck_arithmetic arithmetic)
{
    buck_controller c;
    buck_input in = normal();

    buck_controller_init(&c, arithmetic);
    in.enable = false;
    CHECK(!buck_controller_step(&c, &in).gates_on && c.state == BUCK_IDLE);
    in.enable = true;
    in.vin = BUCK_VIN_START - 1;
    CHECK(!buck_controller_step(&c, &in).gates_on && c.state == BUCK_IDLE);
    in.vin = 0;
    CHECK(!buck_controller_step(&c, &in).gates_on && c.state == BUCK_IDLE);
    in = normal();
    in.hardware_trip = true;
    CHECK(!buck_controller_step(&c, &in).gates_on && c.state == BUCK_IDLE);
}

static void test_soft_start_ramp(buck_arithmetic arithmetic)
{
    buck_controller c;
    buck_input in = normal();
    int32_t previous = 0;
    int periods = 0;

    buck_controller_init(&c, arithmetic);
    in.vout = 0;
    do {
        CHECK(buck_controller_step(&c, &in).gates_on);
        CHECK(c.reference_q16 > previous);
        CHECK(c.reference_q16 - previous <= BUCK_REFERENCE_STEP_Q16);
        previous = c.reference_q16;
        in.vout = (uint16_t)(previous / 65536);
        periods++;
    } while (c.state == BUCK_SOFT_START);
    CHECK(c.state == BUCK_RUN);
    CHECK(c.reference_q16 == BUCK_VOUT_REFERENCE * 65536);
    CHECK(abs(periods - 500) <= 1);
}

static void test_prebiased_start(buck_arithmetic arithmetic)
{
    buck_controller c;
    buck_input in = normal();

    buck_controller_init(&c, arithmetic);
    in.vout = BUCK_VOUT_REFERENCE / 2;
    const buck_output out = buck_controller_step(&c, &in);
    const double expected = (double)in.vout / in.vin * (double)BUCK_PREBIAS_F * BUCK_VIN_NOMINAL
                          * BUCK_PWM_TICKS;
    CHECK(c.reference_q16 >= in.vout * 65536);
    CHECK(abs((int)out.compare - (int)expected) < BUCK_PWM_TICKS / 25);
}

static void test_faults(buck_arithmetic arithmetic)
{
    buck_controller c = running(arithmetic);
    buck_input in = normal();

    in.hardware_trip = true;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_HARDWARE_TRIP) == 1);

    c = running(arithmetic);
    in = normal();
    in.il = BUCK_IL_HIGH + 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_OVERCURRENT) == 1);

    c = running(arithmetic);
    in.il = BUCK_IL_LOW - 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_OVERCURRENT) == 1);

    c = running(arithmetic);
    in = normal();
    in.vout = BUCK_VOUT_OVER + 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_OUTPUT_OVERVOLTAGE) == BUCK_FAULT_SAMPLES);

    c = running(arithmetic);
    in.vout = BUCK_VOUT_REFERENCE - BUCK_VOUT_SAG - 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_OUTPUT_UNDERVOLTAGE) == BUCK_FAULT_SAMPLES);

    c = running(arithmetic);
    in = normal();
    in.vin = BUCK_VIN_UNDER - 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_INPUT_UNDERVOLTAGE) == BUCK_FAULT_SAMPLES);

    c = running(arithmetic);
    in.vin = BUCK_VIN_OVER + 1;
    CHECK(samples_until_fault(&c, &in, BUCK_FAULT_INPUT_OVERVOLTAGE) == BUCK_FAULT_SAMPLES);
}

static void test_short_glitch_is_ignored(buck_arithmetic arithmetic)
{
    buck_controller c = running(arithmetic);
    const buck_input good = normal();
    buck_input bad = normal();

    bad.vout = BUCK_VOUT_OVER + 1;
    for (int repeat = 0; repeat < 5; repeat++) {
        for (int n = 1; n < BUCK_FAULT_SAMPLES; n++) {
            CHECK(buck_controller_step(&c, &bad).gates_on);
        }
        CHECK(buck_controller_step(&c, &good).gates_on);
    }
}

static void test_fault_is_latched_until_disabled(buck_arithmetic arithmetic)
{
    buck_controller c = running(arithmetic);
    buck_input in = normal();

    in.hardware_trip = true;
    CHECK(!buck_controller_step(&c, &in).gates_on);
    in = normal();
    for (int n = 0; n < 100; n++) {
        CHECK(!buck_controller_step(&c, &in).gates_on);
        CHECK(c.fault == BUCK_FAULT_HARDWARE_TRIP);
    }
    in.enable = false;
    CHECK(!buck_controller_step(&c, &in).gates_on && c.state == BUCK_IDLE);
    in.enable = true;
    CHECK(buck_controller_step(&c, &in).gates_on && c.fault == BUCK_FAULT_NONE);
}

static void test_recovers_from_saturation_without_windup(void)
{
    buck_compensator_float f;
    buck_compensator_fixed q;

    buck_compensator_float_init(&f, 0, VIN_NORMAL);
    buck_compensator_fixed_init(&q, 0, VIN_NORMAL);
    for (int n = 0; n < 100000; n++) {
        CHECK(buck_compensator_float_step(&f, 100, VIN_NORMAL) <= MAX_TICKS);
        CHECK(buck_compensator_fixed_step(&q, 100, VIN_NORMAL) <= MAX_TICKS);
    }
    CHECK(buck_compensator_float_step(&f, 100, VIN_NORMAL) == MAX_TICKS);
    CHECK(buck_compensator_fixed_step(&q, 100, VIN_NORMAL) == MAX_TICKS);
    CHECK(buck_compensator_float_step(&f, -10, VIN_NORMAL) < MAX_TICKS);
    CHECK(buck_compensator_fixed_step(&q, -10, VIN_NORMAL) < MAX_TICKS);
}

static void test_feedforward_keeps_duty_times_input_constant(void)
{
    buck_compensator_float f;
    buck_compensator_fixed q;

    buck_compensator_float_init(&f, BUCK_VOUT_REFERENCE, VIN_NORMAL);
    buck_compensator_fixed_init(&q, BUCK_VOUT_REFERENCE, VIN_NORMAL);
    const double volts = (double)buck_compensator_fixed_step(&q, 0, VIN_NORMAL) * VIN_NORMAL;
    for (int vin = BUCK_VIN_UNDER; vin <= BUCK_VIN_OVER; vin++) {
        const double expected = volts / vin;
        const int a = buck_compensator_float_step(&f, 0, (uint16_t)vin);
        const int b = buck_compensator_fixed_step(&q, 0, (uint16_t)vin);
        CHECK(a - expected < 1.5 && expected - a < 1.5);
        CHECK(b - expected < 1.5 && expected - b < 1.5);
    }
}

static void test_arithmetic_over_full_input_range(void)
{
    buck_compensator_float f;
    buck_compensator_fixed q;
    uint32_t random = 1;
    int largest = 0;

    buck_compensator_float_init(&f, 0, VIN_NORMAL);
    buck_compensator_fixed_init(&q, 0, VIN_NORMAL);
    for (int n = 0; n < 1000000; n++) {
        random = random * 1664525u + 1013904223u;
        const int32_t range = (n / 1000) % 2 ? 4095 : 20;
        const int32_t error = (int32_t)((random >> 8) % (uint32_t)(2 * range + 1)) - range;
        const uint16_t vin = (uint16_t)((n / 100) * 37 % 4096);
        const uint16_t a = buck_compensator_float_step(&f, error, vin);
        const uint16_t b = buck_compensator_fixed_step(&q, error, vin);
        CHECK(a >= MIN_TICKS && a <= MAX_TICKS);
        CHECK(b >= MIN_TICKS && b <= MAX_TICKS);
        largest = abs((int)a - (int)b) > largest ? abs((int)a - (int)b) : largest;
    }
    CHECK(largest <= 1);
}

int main(void)
{
    const buck_arithmetic both[] = {BUCK_ARITHMETIC_FLOAT, BUCK_ARITHMETIC_FIXED};

    for (int n = 0; n < 2; n++) {
        test_waits_for_valid_start(both[n]);
        test_soft_start_ramp(both[n]);
        test_prebiased_start(both[n]);
        test_faults(both[n]);
        test_short_glitch_is_ignored(both[n]);
        test_fault_is_latched_until_disabled(both[n]);
    }
    test_recovers_from_saturation_without_windup();
    test_feedforward_keeps_duty_times_input_constant();
    test_arithmetic_over_full_input_range();
    printf("all controller tests passed\n");
    return 0;
}
