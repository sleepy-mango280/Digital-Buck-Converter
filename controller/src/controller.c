#include "buck/controller.h"

#include "buck_config.h"

#define TARGET_Q16 ((int32_t)BUCK_VOUT_REFERENCE * 65536)

static const buck_output gates_off = {.compare = 0, .gates_on = false};

static bool current_out_of_range(const buck_input *in)
{
    return in->il > BUCK_IL_HIGH || in->il < BUCK_IL_LOW;
}

static int32_t reference_counts(const buck_controller *c)
{
    return (c->reference_q16 + 32768) / 65536;
}

static buck_fault voltage_fault(const buck_controller *c, const buck_input *in)
{
    if (in->vout > BUCK_VOUT_OVER) {
        return BUCK_FAULT_OUTPUT_OVERVOLTAGE;
    }
    if (in->vin > BUCK_VIN_OVER) {
        return BUCK_FAULT_INPUT_OVERVOLTAGE;
    }
    if (in->vin < BUCK_VIN_UNDER) {
        return BUCK_FAULT_INPUT_UNDERVOLTAGE;
    }
    if (in->vout + BUCK_VOUT_SAG < reference_counts(c)) {
        return BUCK_FAULT_OUTPUT_UNDERVOLTAGE;
    }
    return BUCK_FAULT_NONE;
}

static buck_fault detect_fault(buck_controller *c, const buck_input *in)
{
    if (in->hardware_trip) {
        return BUCK_FAULT_HARDWARE_TRIP;
    }
    if (current_out_of_range(in)) {
        return BUCK_FAULT_OVERCURRENT;
    }

    const buck_fault now = voltage_fault(c, in);
    if (now == BUCK_FAULT_NONE || now != c->pending) {
        c->pending = now;
        c->pending_samples = 0;
    }
    if (now == BUCK_FAULT_NONE) {
        return BUCK_FAULT_NONE;
    }
    c->pending_samples++;
    return c->pending_samples >= BUCK_FAULT_SAMPLES ? now : BUCK_FAULT_NONE;
}

static bool ready_to_start(const buck_input *in)
{
    return in->enable && !in->hardware_trip && !current_out_of_range(in)
        && in->vin >= BUCK_VIN_START && in->vin <= BUCK_VIN_OVER
        && in->vout <= BUCK_VOUT_OVER;
}

static void start(buck_controller *c, const buck_input *in)
{
    const int64_t ratio = (int64_t)BUCK_PREBIAS_GAIN_Q * in->vout / in->vin;
    const int32_t duty = ratio < BUCK_DUTY_MAX_Q ? (int32_t)ratio : BUCK_DUTY_MAX_Q;
    const int32_t measured = (int32_t)in->vout * 65536;

    c->reference_q16 = measured < TARGET_Q16 ? measured : TARGET_Q16;
    c->pending = BUCK_FAULT_NONE;
    c->pending_samples = 0;
    c->state = BUCK_SOFT_START;
    if (c->arithmetic == BUCK_ARITHMETIC_FIXED) {
        buck_compensator_fixed_init(&c->compensator.fixed, duty);
    } else {
        buck_compensator_float_init(&c->compensator.floating, duty);
    }
}

static void advance_reference(buck_controller *c)
{
    c->reference_q16 += BUCK_REFERENCE_STEP_Q16;
    if (c->reference_q16 >= TARGET_Q16) {
        c->reference_q16 = TARGET_Q16;
        c->state = BUCK_RUN;
    }
}

static uint16_t regulate(buck_controller *c, uint16_t vout)
{
    const int32_t error = reference_counts(c) - (int32_t)vout;

    if (c->arithmetic == BUCK_ARITHMETIC_FIXED) {
        return buck_compensator_fixed_step(&c->compensator.fixed, error);
    }
    return buck_compensator_float_step(&c->compensator.floating, error);
}

void buck_controller_init(buck_controller *c, buck_arithmetic arithmetic)
{
    *c = (buck_controller){.arithmetic = arithmetic};
}

buck_output buck_controller_step(buck_controller *c, const buck_input *in)
{
    if (!in->enable) {
        c->state = BUCK_IDLE;
        c->fault = BUCK_FAULT_NONE;
        return gates_off;
    }
    if (c->state == BUCK_FAULT) {
        return gates_off;
    }
    if (c->state == BUCK_IDLE) {
        if (!ready_to_start(in)) {
            return gates_off;
        }
        start(c, in);
    }

    const buck_fault fault = detect_fault(c, in);
    if (fault != BUCK_FAULT_NONE) {
        c->state = BUCK_FAULT;
        c->fault = fault;
        return gates_off;
    }
    if (c->state == BUCK_SOFT_START) {
        advance_reference(c);
    }
    return (buck_output){.compare = regulate(c, in->vout), .gates_on = true};
}
