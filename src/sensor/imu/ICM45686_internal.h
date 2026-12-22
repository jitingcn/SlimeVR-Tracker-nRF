/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#ifndef SLIMENRF_ICM45686_INTERNAL_H
#define SLIMENRF_ICM45686_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "ICM45686.h"
#include "../interface_internal.h"

int icm45_bank_write(
	uint8_t bank, uint8_t reg, const uint8_t *buf, uint32_t num_bytes, enum ssi_reporting reporting
);
int icm45_bank_write_byte(uint8_t bank, uint8_t reg, uint8_t value, enum ssi_reporting reporting);
int icm45_bank_read(
	uint8_t bank, uint8_t reg, uint8_t *buf, uint32_t num_bytes, enum ssi_reporting reporting
);
int icm45_bank_read_byte(uint8_t bank, uint8_t reg, uint8_t *value, enum ssi_reporting reporting);
void icm45_invalidate_power_mode_cache(void);

#if CONFIG_SENSOR_USE_MAGNETOMETER
int icm45_ext_drain_read_ahead(enum ssi_reporting reporting);
void icm45_ext_set_scanning_mode(bool scanning);
#endif

#endif /* SLIMENRF_ICM45686_INTERNAL_H */
