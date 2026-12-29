#ifndef SLIMENRF_USB_H
#define SLIMENRF_USB_H

#include "usb_config.h"

#if USB_DEVICE_ENABLED
#include <stdint.h>

/* Run on the control thread. Returns an absolute uptime in ms, or 0 to wait for a USB event. */
int64_t usb_ctrl_step(void);
#endif

#endif
