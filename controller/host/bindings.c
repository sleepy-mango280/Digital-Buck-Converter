#include <stddef.h>

#include "buck/controller.h"

size_t buck_host_size(void);
void buck_host_init(buck_controller *c, bool fixed_point);
void buck_host_step(buck_controller *c, uint16_t vout, uint16_t vin, uint16_t il, bool enable,
                    bool trip, uint16_t result[4]);

size_t buck_host_size(void)
{
    return sizeof(buck_controller);
}

void buck_host_init(buck_controller *c, bool fixed_point)
{
    buck_controller_init(c, fixed_point ? BUCK_ARITHMETIC_FIXED : BUCK_ARITHMETIC_FLOAT);
}

void buck_host_step(buck_controller *c, uint16_t vout, uint16_t vin, uint16_t il, bool enable,
                    bool trip, uint16_t result[4])
{
    const buck_input in = {vout, vin, il, enable, trip};
    const buck_output out = buck_controller_step(c, &in);

    result[0] = out.compare;
    result[1] = out.gates_on;
    result[2] = (uint16_t)c->state;
    result[3] = (uint16_t)c->fault;
}
