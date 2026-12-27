#ifndef BUCK_CONTROL_H
#define BUCK_CONTROL_H

#include <stdbool.h>

#include "telemetry.h"

void control_init(void);
void control_enable(bool enable);
telemetry_sample control_read(void);

#endif
