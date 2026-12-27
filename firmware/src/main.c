#include <string.h>

#include "board.h"
#include "buck_config.h"
#include "control.h"
#include "power.h"
#include "telemetry.h"

#define POLL_PERIODS (BUCK_SWITCHING_FREQUENCY / 100)
#define REPORT_PERIODS (BUCK_SWITCHING_FREQUENCY / 10)

static void stop_on_exception(void)
{
    power_gates_off();
    for (;;) {
    }
}

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);

void NMI_Handler(void) { stop_on_exception(); }
void HardFault_Handler(void) { stop_on_exception(); }
void MemManage_Handler(void) { stop_on_exception(); }
void BusFault_Handler(void) { stop_on_exception(); }
void UsageFault_Handler(void) { stop_on_exception(); }

int main(void)
{
    char line[TELEMETRY_LINE_SIZE];
    uint32_t polled = 0, reported = 0;
    uint8_t button = 0;
    bool run = false;

    board_init();
    control_init();
    power_init();
    board_uart_send(telemetry_header, strlen(telemetry_header));
    board_watchdog_start();
    power_start();

    for (;;) {
        const telemetry_sample now = control_read();

        if (now.periods - polled >= POLL_PERIODS) {
            polled = now.periods;
            board_watchdog_refresh();
            button = (uint8_t)((button << 1) | (board_button_pressed() ? 1u : 0u));
            if ((button & 7u) == 3u) {
                run = !run;
                control_enable(run);
            }
        }
        if (now.periods - reported >= REPORT_PERIODS) {
            reported = now.periods;
            board_uart_send(line, telemetry_format(line, &now));
        }
    }
}
