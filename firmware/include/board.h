#ifndef BUCK_BOARD_H
#define BUCK_BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void board_init(void);
void board_delay_us(uint32_t microseconds);
bool board_button_pressed(void);
void board_uart_send(const char *data, size_t length);
void board_watchdog_start(void);
void board_watchdog_refresh(void);

#endif
