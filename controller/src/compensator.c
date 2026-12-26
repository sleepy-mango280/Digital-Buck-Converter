#include "buck/compensator.h"

#include "buck_config.h"

#define ONE_Q ((int64_t)1 << BUCK_FRACTION_BITS)
#define HALF_Q (ONE_Q / 2)

static int32_t clamp_q(int64_t duty)
{
    if (duty < BUCK_DUTY_MIN_Q) {
        return BUCK_DUTY_MIN_Q;
    }
    if (duty > BUCK_DUTY_MAX_Q) {
        return BUCK_DUTY_MAX_Q;
    }
    return (int32_t)duty;
}

void buck_compensator_float_init(buck_compensator_float *c, int32_t duty_q)
{
    const float duty = (float)clamp_q(duty_q) / (float)ONE_Q;
    *c = (buck_compensator_float){.u1 = duty, .u2 = duty};
}

void buck_compensator_fixed_init(buck_compensator_fixed *c, int32_t duty_q)
{
    const int32_t duty = clamp_q(duty_q);
    *c = (buck_compensator_fixed){.u1 = duty, .u2 = duty};
}

uint16_t buck_compensator_float_step(buck_compensator_float *c, int32_t error)
{
    float duty = BUCK_B0_F * (float)error + BUCK_B1_F * (float)c->e1 + BUCK_B2_F * (float)c->e2
               + BUCK_F1_F * c->u1 + BUCK_F2_F * c->u2;

    if (duty < BUCK_DUTY_MIN_F) {
        duty = BUCK_DUTY_MIN_F;
    } else if (duty > BUCK_DUTY_MAX_F) {
        duty = BUCK_DUTY_MAX_F;
    }
    c->e2 = c->e1;
    c->e1 = error;
    c->u2 = c->u1;
    c->u1 = duty;
    return (uint16_t)(duty * (float)BUCK_PWM_TICKS + 0.5f);
}

uint16_t buck_compensator_fixed_step(buck_compensator_fixed *c, int32_t error)
{
    const int64_t history = (int64_t)BUCK_F1_Q * c->u1 + (int64_t)BUCK_F2_Q * c->u2;
    const int64_t drive = (int64_t)BUCK_B0_Q * error + (int64_t)BUCK_B1_Q * c->e1
                        + (int64_t)BUCK_B2_Q * c->e2;
    const int32_t duty = clamp_q(drive + (history + HALF_Q) / ONE_Q);

    c->e2 = c->e1;
    c->e1 = error;
    c->u2 = c->u1;
    c->u1 = duty;
    return (uint16_t)(((int64_t)duty * BUCK_PWM_TICKS + HALF_Q) / ONE_Q);
}
