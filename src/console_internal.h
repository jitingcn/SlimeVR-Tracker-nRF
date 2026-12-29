#ifndef SLIMENRF_CONSOLE_INTERNAL_H
#define SLIMENRF_CONSOLE_INTERNAL_H

#include "usb_config.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_CONSOLE_EXISTS \
	(!USB_CONSOLE_IS_CDC && CONFIG_UART_CONSOLE && \
	 DT_NODE_HAS_STATUS(DT_CHOSEN(zephyr_console), okay))

#define SLIMENRF_CONSOLE_ENABLED \
	((USB_CONSOLE_IS_CDC || UART_CONSOLE_EXISTS || CONFIG_RTT_CONSOLE) && CONFIG_USE_SLIMENRF_CONSOLE)

#if SLIMENRF_CONSOLE_ENABLED

enum console_reset_target { CONSOLE_RESET_NONE, CONSOLE_RESET_ALL, CONSOLE_RESET_BAT };
bool console_reset_confirm(enum console_reset_target target);
void console_reset_cancel(void);

struct console_line {
	char *text;
#if CONFIG_SENSOR_USE_TCAL
	uint32_t input_generation;
#endif
#if CONFIG_LED_DEBUG
	uint32_t led_session;
#endif
};

void console_execute_line(const struct console_line *input);

#endif

#endif
