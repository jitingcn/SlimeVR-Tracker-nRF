#ifndef SLIMENRF_USB_CONFIG_H
#define SLIMENRF_USB_CONFIG_H

#include <zephyr/devicetree.h>
#include <zephyr/sys/util_macro.h>

#define USB_UDC_NODE DT_NODELABEL(zephyr_udc0)
#define USB_DEVICE_ENABLED (IS_ENABLED(CONFIG_USB_DEVICE_STACK_NEXT) && \
	IS_ENABLED(CONFIG_UART_CONSOLE) && DT_NODE_HAS_STATUS_OKAY(USB_UDC_NODE))
#define USB_CONSOLE_IS_CDC (USB_DEVICE_ENABLED && \
	DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_console), zephyr_cdc_acm_uart))

#endif
