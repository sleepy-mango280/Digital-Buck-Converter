#include "buck/compensator.h"

#include "buck_config.h"

#define ONE_Q ((int64_t)1 << BUCK_FRACTION_BITS)
#define HALF_Q (ONE_Q / 2)
#define ONE_RATIO_Q ((int64_t)1 << BUCK_RATIO_BITS)

static int32_t usable_input(uint16_t vin)
{
    if (vin < BUCK_VIN_UNDER) {
        return BUCK_VIN_UNDER;
    }
    if (vin > BUCK_VIN_OVER) {
        return BUCK_VIN_OVER;
    }
    return vin;
}

static int32_t clamp_fixed(int64_t command, int32_t input)
{
    const int32_t low = BUCK_COMMAND_MIN_Q * input;
    const int32_t high = BUCK_COMMAND_MAX_Q * input;

    if (command < low) {
        return low;
    }
    return command > high ? high : (int32_t)command;
}

static float clamp_float(float command, float input)
{
    const float low = BUCK_COMMAND_MIN_F * input;
    const float high = BUCK_COMMAND_MAX_F * input;

    if (command < low) {
        return low;
    }
    return command > high ? high : command;
}

void buck_compensator_float_init(buck_compensator_float *c, uint16_t vout, uint16_t vin)
{
    const float command = clamp_float(BUCK_PREBIAS_F * (float)vout, (float)usable_input(vin));
    *c = (buck_compensator_float){.u1 = command, .u2 = command};
}

void buck_compensator_fixed_init(buck_compensator_fixed *c, uint16_t vout, uint16_t vin)
{
    const int32_t command = clamp_fixed((int64_t)BUCK_PREBIAS_Q * vout, usable_input(vin));
    *c = (buck_compensator_fixed){.u1 = command, .u2 = command};
}

uint16_t buck_compensator_float_step(buck_compensator_float *c, int32_t error, uint16_t vin)
{
    const float input = (float)usable_input(vin);
    const float command = clamp_float(
        BUCK_B0_F * (float)error + BUCK_B1_F * (float)c->e1 + BUCK_B2_F * (float)c->e2
        + BUCK_F1_F * c->u1 + BUCK_F2_F * c->u2, input);

    c->e2 = c->e1;
    c->e1 = error;
    c->u2 = c->u1;
    c->u1 = command;
    return (uint16_t)(command * ((float)BUCK_VIN_NOMINAL * (float)BUCK_PWM_TICKS) / input + 0.5f);
}

uint16_t buck_compensator_fixed_step(buck_compensator_fixed *c, int32_t error, uint16_t vin)
{
    const int32_t input = usable_input(vin);
    const uint32_t ratio = ((uint32_t)BUCK_VIN_NOMINAL << BUCK_RATIO_BITS) / (uint32_t)input;
    const int64_t history = (int64_t)BUCK_F1_Q * c->u1 + (int64_t)BUCK_F2_Q * c->u2;
    const int64_t drive = (int64_t)BUCK_B0_Q * error + (int64_t)BUCK_B1_Q * c->e1
                        + (int64_t)BUCK_B2_Q * c->e2;
    const int32_t command = clamp_fixed(drive + (history + HALF_Q) / ONE_Q, input);
    const int64_t duty = (int64_t)command * ratio / ONE_RATIO_Q;

    c->e2 = c->e1;
    c->e1 = error;
    c->u2 = c->u1;
    c->u1 = command;
    return (uint16_t)((duty * BUCK_PWM_TICKS + HALF_Q) / ONE_Q);
}
