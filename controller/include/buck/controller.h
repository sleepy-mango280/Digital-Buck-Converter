#ifndef BUCK_CONTROLLER_H
#define BUCK_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "buck/compensator.h"

typedef enum {
    BUCK_IDLE = 0,
    BUCK_SOFT_START = 1,
    BUCK_RUN = 2,
    BUCK_FAULT = 3
} buck_state;

typedef enum {
    BUCK_FAULT_NONE = 0,
    BUCK_FAULT_HARDWARE_TRIP = 1,
    BUCK_FAULT_OVERCURRENT = 2,
    BUCK_FAULT_OUTPUT_OVERVOLTAGE = 3,
    BUCK_FAULT_OUTPUT_UNDERVOLTAGE = 4,
    BUCK_FAULT_INPUT_UNDERVOLTAGE = 5,
    BUCK_FAULT_INPUT_OVERVOLTAGE = 6
} buck_fault;

typedef enum {
    BUCK_ARITHMETIC_FLOAT = 0,
    BUCK_ARITHMETIC_FIXED = 1
} buck_arithmetic;

typedef struct {
    uint16_t vout;
    uint16_t vin;
    uint16_t il;
    bool enable;
    bool hardware_trip;
} buck_input;

typedef struct {
    uint16_t compare;
    bool gates_on;
} buck_output;

typedef struct {
    buck_arithmetic arithmetic;
    buck_state state;
    buck_fault fault;
    buck_fault pending;
    uint8_t pending_samples;
    int32_t reference_q16;
    union {
        buck_compensator_float floating;
        buck_compensator_fixed fixed;
    } compensator;
} buck_controller;

void buck_controller_init(buck_controller *c, buck_arithmetic arithmetic);
buck_output buck_controller_step(buck_controller *c, const buck_input *in);

#endif
