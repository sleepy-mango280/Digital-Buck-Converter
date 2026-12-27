#ifndef BUCK_POWER_H
#define BUCK_POWER_H

#include "stm32g4xx.h"

#define POWER_TIMER (HRTIM1->sTimerxRegs[0])
#define POWER_COMMON (HRTIM1->sCommonRegs)
#define POWER_CURRENT_TRIP HRTIM_ISR_FLT4
#define POWER_VOLTAGE_TRIP HRTIM_ISR_FLT2
#define POWER_TRIPS (POWER_CURRENT_TRIP | POWER_VOLTAGE_TRIP)

void power_init(void);
void power_start(void);

static inline void power_gates_off(void)
{
    POWER_COMMON.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TA2ODIS;
}

static inline void power_gates_on(void)
{
    POWER_COMMON.OENR = HRTIM_OENR_TA1OEN | HRTIM_OENR_TA2OEN;
}

#endif
