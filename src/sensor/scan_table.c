/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#include <stdbool.h>
#include <zephyr/logging/log.h>

#include "scan_table.h"

LOG_MODULE_REGISTER(sensor_scan_table, LOG_LEVEL_INF);

int sensor_scan_table_walk(
	uint16_t *dev_addr_io, uint8_t *dev_reg_io, int dev_addr_count,
	const uint8_t dev_addr[], const uint8_t dev_reg[], const uint8_t dev_id[], const int dev_ids[],
	sensor_scan_addr_fn on_addr, sensor_scan_probe_fn probe_reg, void *ctx
)
{
	if (*dev_addr_io >= 0x7F) {
		return -1;
	}

	bool full_scan = false;

	for (;;) {
		int addr_index = 0;
		int reg_index = 0;
		int id_index = 0;
		int found_id = 0;

		for (int i = 0; i < dev_addr_count; i++) {
			int addr_count = dev_addr[addr_index++];
			int reg_count = dev_reg[reg_index++];
			int id_count = dev_id[id_index++];

			for (int j = 0; j < addr_count; j++) {
				uint16_t addr = dev_addr[addr_index + j];
				if (!full_scan && *dev_addr_io >= SENSOR_SCAN_ADDR_START && *dev_addr_io <= SENSOR_SCAN_ADDR_STOP
					&& addr != *dev_addr_io) {
					continue;
				}
				LOG_DBG("Scanning address: 0x%02X", addr);
				if (on_addr) {
					on_addr(ctx, addr);
				}

				int id_cnt = id_count;
				int id_ind = id_index;
				int fnd_id = found_id;
				for (int k = 0; k < reg_count; k++) {
					uint8_t reg = dev_reg[reg_index + k];
					if (id_cnt > 0) {
						int matched_id = -1;
						int rc = probe_reg(
							ctx, addr, reg, *dev_reg_io, id_cnt,
							&dev_id[id_ind], &dev_ids[fnd_id], &matched_id
						);
						if (rc > 0) {
							*dev_addr_io = addr;
							*dev_reg_io = reg;
							return matched_id;
						}
						if (rc < 0) {
							break;
						}
					}
					id_ind += id_cnt;
					fnd_id += id_cnt;
					if (k + 1 < reg_count) {
						id_cnt = dev_id[id_ind++];
					}
				}
			}

			addr_index += addr_count;
			reg_index += reg_count;
			id_index += id_count;
			found_id += id_count;
			for (int j = 1; j < reg_count; j++) {
				id_count = dev_id[id_index++];
				id_index += id_count;
				found_id += id_count;
			}
		}

		if (!full_scan && ((*dev_addr_io >= SENSOR_SCAN_ADDR_START && *dev_addr_io <= SENSOR_SCAN_ADDR_STOP)
						   || *dev_reg_io != 0xFF)) {
			LOG_WRN("No device found at address: 0x%02X", *dev_addr_io);
			*dev_addr_io = 0;
			*dev_reg_io = 0xFF;
			full_scan = true;
			continue;
		}

		*dev_addr_io = 0xFF;
		return -1;
	}
}
