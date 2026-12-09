/*
 * Nonintrusive RADIO event timestamp capture for TDMA diagnostics.
 */
#ifndef SLIMENRF_RADIO_CAPTURE_H
#define SLIMENRF_RADIO_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

int radio_capture_init(void);
/* Raw RX holds its own capture ownership, independently of diagnostics.
 * Acquire after claiming the raw radio; release only while raw RX is idle. */
int radio_capture_rx_acquire(void);
void radio_capture_rx_release(void);
/* Start/stop the hardware capture timer around an individual raw RX attempt.
 * Keeps GPPI ownership intact and leaves diagnostics continuous when enabled. */
void radio_capture_rx_window_start(void);
void radio_capture_rx_window_stop(void);
bool radio_capture_rx_end(uint32_t *kernel_ticks);
void radio_capture_deinit(void);
int radio_capture_user_set_enabled(bool enabled);
bool radio_capture_is_enabled(void);
bool radio_capture_user_active(void);
void radio_capture_record(
	uint8_t packet_type,
	uint8_t payload_length,
	bool no_ack,
	uint8_t attempts,
	bool success,
	bool transaction_start
);
void radio_capture_process(void);
void radio_capture_print_stats(void);

#endif
