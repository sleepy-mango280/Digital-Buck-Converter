#include <stdio.h>
#include <string.h>

#include "buck_config.h"
#include "telemetry.h"

static int check(const telemetry_sample *sample, const char *expected)
{
    char line[TELEMETRY_LINE_SIZE];
    const size_t length = telemetry_format(line, sample);

    if (length != strlen(expected) || strcmp(line, expected) != 0) {
        printf("expected %sreceived %s", expected, line);
        return 1;
    }
    return 0;
}

int main(void)
{
    const telemetry_sample running = {
        .vout = 3103, .vin = 2234, .il = BUCK_IL_ZERO - 310, .compare = BUCK_PWM_TICKS / 4,
        .longest_cycles = 170, .state = 2, .gates_on = true};
    const telemetry_sample largest = {
        .periods = UINT32_MAX, .late_updates = UINT32_MAX, .longest_cycles = UINT32_MAX,
        .vout = 4095, .vin = 4095, .il = 4095, .compare = 65535,
        .state = 255, .fault = 255, .comparators = 255, .gates_on = true};
    char line[TELEMETRY_LINE_SIZE];
    int failures = check(&running, "2,0,0,4998,11998,-999,250,1000,0\r\n");

    failures += check(&(telemetry_sample){.state = 3, .fault = 1, .comparators = 2,
                                          .il = BUCK_IL_ZERO, .compare = 100},
                      "3,1,2,0,0,0,0,0,0\r\n");
    failures += telemetry_format(line, &largest) >= sizeof line;
    if (failures == 0) {
        printf("all telemetry tests passed\n");
    }
    return failures != 0;
}
