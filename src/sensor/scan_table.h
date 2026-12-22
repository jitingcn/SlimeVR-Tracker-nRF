/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#ifndef SLIMENRF_SENSOR_SCAN_TABLE_H
#define SLIMENRF_SENSOR_SCAN_TABLE_H

#include <stdint.h>

#define SENSOR_SCAN_ADDR_START 8
/* Include high 7-bit addrs (e.g. QMC6309 0x7C); 0x7F is "ignored" sentinel elsewhere. */
#define SENSOR_SCAN_ADDR_STOP 0x7E

typedef void (*sensor_scan_addr_fn)(void *ctx, uint16_t addr);

/* Probe one (addr, reg) candidate set.
 * Return > 0 on match (writing *matched_id), 0 to try next register on this
 * address, or < 0 to stop probing this address (e.g. bus NACK/error). */
typedef int (*sensor_scan_probe_fn)(
	void *ctx, uint16_t addr, uint8_t reg, uint8_t preferred_reg, int id_cnt,
	const uint8_t *dev_id_slice, const int *dev_ids_slice, int *matched_id
);

int sensor_scan_table_walk(
	uint16_t *dev_addr_io, uint8_t *dev_reg_io, int dev_addr_count,
	const uint8_t dev_addr[], const uint8_t dev_reg[], const uint8_t dev_id[], const int dev_ids[],
	sensor_scan_addr_fn on_addr, sensor_scan_probe_fn probe_reg, void *ctx
);

#endif /* SLIMENRF_SENSOR_SCAN_TABLE_H */
