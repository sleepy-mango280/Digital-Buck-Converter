#include "telemetry.h"

#include "buck_config.h"

const char telemetry_header[] =
    "state,fault,comparators,vout_mV,vin_mV,il_mA,duty_permille,longest_isr_ns,late_updates\r\n";

static char *append(char *at, int32_t value, char terminator)
{
    char digits[10];
    int count = 0;
    uint32_t rest = value < 0 ? 0u - (uint32_t)value : (uint32_t)value;

    if (value < 0) {
        *at++ = '-';
    }
    do {
        digits[count++] = (char)('0' + rest % 10u);
        rest /= 10u;
    } while (rest > 0u);
    while (count > 0) {
        *at++ = digits[--count];
    }
    *at++ = terminator;
    return at;
}

static int32_t nanoseconds(uint32_t cycles)
{
    const uint64_t time = (uint64_t)cycles * 1000000000u / BUCK_SYS_CLOCK;
    return time > INT32_MAX ? INT32_MAX : (int32_t)time;
}

size_t telemetry_format(char line[TELEMETRY_LINE_SIZE], const telemetry_sample *sample)
{
    const int32_t duty = sample->gates_on ? sample->compare * 1000 / BUCK_PWM_TICKS : 0;
    char *at = line;

    at = append(at, sample->state, ',');
    at = append(at, sample->fault, ',');
    at = append(at, sample->comparators, ',');
    at = append(at, sample->vout * BUCK_VOUT_MICROVOLTS / 1000, ',');
    at = append(at, sample->vin * BUCK_VIN_MICROVOLTS / 1000, ',');
    at = append(at, (sample->il - BUCK_IL_ZERO) * BUCK_IL_MICROAMPS / 1000, ',');
    at = append(at, duty, ',');
    at = append(at, nanoseconds(sample->longest_cycles), ',');
    at = append(at, (int32_t)(sample->late_updates & INT32_MAX), '\r');
    *at++ = '\n';
    *at = '\0';
    return (size_t)(at - line);
}
