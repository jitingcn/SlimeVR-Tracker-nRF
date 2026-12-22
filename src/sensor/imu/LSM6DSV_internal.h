/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#ifndef SLIMENRF_LSM6DSV_INTERNAL_H
#define SLIMENRF_LSM6DSV_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "LSM6DSV.h"
#include "../interface_internal.h"

#define LSM6DSV_PACKET_SIZE 7 // Hardware tag byte followed by six payload bytes.

int lsm_fifo_resync(const char *reason);

#if CONFIG_SENSOR_USE_MAGNETOMETER
void lsm_ext_invalidate_fifo(void);
int lsm_ext_stop_continuous(enum ssi_reporting reporting);
int lsm_ext_reset_stream(enum ssi_reporting reporting);
void lsm_ext_set_scanning_mode(bool scanning);
bool lsm_ext_is_continuous_active(void);
void lsm_ext_fifo_packet(const uint8_t packet[LSM6DSV_PACKET_SIZE]);
#endif

#endif /* SLIMENRF_LSM6DSV_INTERNAL_H */
