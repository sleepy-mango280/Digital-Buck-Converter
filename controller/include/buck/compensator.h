#ifndef BUCK_COMPENSATOR_H
#define BUCK_COMPENSATOR_H

#include <stdint.h>

typedef struct {
    int32_t e1, e2;
    float u1, u2;
} buck_compensator_float;

typedef struct {
    int32_t e1, e2;
    int32_t u1, u2;
} buck_compensator_fixed;

void buck_compensator_float_init(buck_compensator_float *c, uint16_t vout, uint16_t vin);
void buck_compensator_fixed_init(buck_compensator_fixed *c, uint16_t vout, uint16_t vin);

uint16_t buck_compensator_float_step(buck_compensator_float *c, int32_t error, uint16_t vin);
uint16_t buck_compensator_fixed_step(buck_compensator_fixed *c, int32_t error, uint16_t vin);

#endif
