#ifndef BUCK_TELEMETRY_H
#define BUCK_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TELEMETRY_LINE_SIZE 96

typedef struct {
    uint32_t periods;
    uint32_t late_updates;
    uint32_t longest_cycles;
    uint16_t vout, vin, il, compare;
    uint8_t state, fault, comparators;
    bool gates_on;
} telemetry_sample;

extern const char telemetry_header[];

size_t telemetry_format(char line[TELEMETRY_LINE_SIZE], const telemetry_sample *sample);

#endif
