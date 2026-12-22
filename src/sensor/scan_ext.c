/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include <zephyr/logging/log.h>
#include <zephyr/types.h>
#include <string.h>

#include "interface.h"
#include "scan_table.h"
#include "sensors_enum.h"

#if defined(CONFIG_SENSOR_DRV_ICT153XX)
#include "mag/ICT153xx.h"
#endif

LOG_MODULE_REGISTER(sensor_scan_ext, LOG_LEVEL_INF);

static int sensor_scan_ext_read_byte(const sensor_ext_ssi_t *ext_ssi, uint16_t addr, uint8_t reg, uint8_t *id)
{
	if (addr >= 0x14 && addr <= 0x17) { /* BMM350 reads have two dummy bytes; keep verification reads framed. */
		uint8_t buf[3] = {0};
		int err = ext_ssi->ext_write_read(addr, &reg, 1, buf, 3);
		*id = buf[2];
		return err;
	}

	return ext_ssi->ext_write_read(addr, &reg, 1, id, 1);
}

static int scan_ext_probe_reg(
	void *ctx, uint16_t addr, uint8_t reg, uint8_t preferred_reg, int id_cnt,
	const uint8_t *dev_id_slice, const int *dev_ids_slice, int *matched_id
)
{
	const sensor_ext_ssi_t *ext_ssi = ctx;
	bool qmc5883l_probe = addr == 0x0d && reg == 0x0d && id_cnt == 1
		&& dev_id_slice[0] == 0xff && dev_ids_slice[0] == MAG_QMC5883L;
	bool ict_probe = false;
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
	ict_probe = addr == ICT153XX_I2C_ADDR && reg == ICT153XX_MANU_ID && id_cnt == 1
		&& dev_id_slice[0] == ICT153XX_MANU_ID_VALUE && dev_ids_slice[0] == MAG_ICT153XX;
#endif
	/* Check ICT identity before a retained legacy probe can read its magnetic data. */
	if (!(preferred_reg == 0xFF || preferred_reg == reg
		  || (ict_probe && (preferred_reg == 0x0A || preferred_reg == 0x0F || preferred_reg == 0x4F)))) {
		return 0;
	}

	uint8_t id = 0;
	int err;
	LOG_DBG("Scanning register: 0x%02X", reg);
	if (reg == 0x40 && addr >= 0x10 && addr <= 0x13) { /* edge case for BMM150 */
		err = ext_ssi->ext_write(addr, (const uint8_t[]){0x4B, 0x01}, 2);
		if (err) {
			return -1;
		}
		LOG_DBG("Power up BMM150");
		k_msleep(2); /* BMM150 start-up */
	}
	err = sensor_scan_ext_read_byte(ext_ssi, addr, reg, &id);
	/* ICT153xx may NACK its first power-up transaction; retry only this identity probe. */
	if (err && ict_probe) {
		err = sensor_scan_ext_read_byte(ext_ssi, addr, reg, &id);
	}
	LOG_DBG("Read value: 0x%02X", id);
	if (err) {
		return -1;
	}
	if ((id == 0xFF && !qmc5883l_probe) || id == 0x00) {
		LOG_DBG("Skipping bus idle value 0x%02X at address 0x%02X", id, addr);
		return 0;
	}

	for (int l = 0; l < id_cnt; l++) {
		if (id == dev_id_slice[l]) {
			int candidate = dev_ids_slice[l];
			/* QMC6309/H and QMC5883P reg 0x01 is X_L, which can equal the ID.
			 * Validate their identity with two successful reads of reg 0x00. */
			bool identity_only = reg == 0x00 && (candidate == MAG_QMC6309 || candidate == MAG_QMC5883P);
			if (!identity_only) {
				/* Some hubs return stale data rather than NACK for absent slaves. */
				uint8_t cross_reg = (reg == 0x00) ? 0x01 : 0x00;
				if (qmc5883l_probe) {
					cross_reg = 0x09;
				}
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
				if (ict_probe) {
					cross_reg = ICT153XX_CHIP_ID;
				}
#endif
				uint8_t cross_val = 0;
				int c_err = sensor_scan_ext_read_byte(ext_ssi, addr, cross_reg, &cross_val);
				/* QST Table 18 permits MODE and RNG only 00/01. */
				if (qmc5883l_probe && (c_err || (cross_val & 0x22))) {
					break;
				}
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
				if (ict_probe && (c_err || cross_val != ICT153XX_CHIP_ID_VALUE)) {
					break;
				}
#endif
				if (!c_err && cross_val == id) {
					LOG_WRN(
						"Ghost device at 0x%02X: reg 0x%02X and 0x%02X both return 0x%02X, likely stale data",
						addr, reg, cross_reg, id
					);
					break;
				}
			}
			/* Re-read WHO_AM_I to confirm consistency */
			uint8_t verify_id = 0;
			int v_err = sensor_scan_ext_read_byte(ext_ssi, addr, reg, &verify_id);
			if (v_err || verify_id != id) {
				LOG_WRN(
					"Verify failed at 0x%02X reg 0x%02X (expected 0x%02X, got 0x%02X, err %d)",
					addr, reg, id, verify_id, v_err
				);
				break;
			}
			LOG_INF("Valid device found at address: 0x%02X (register: 0x%02X, value: 0x%02X)", addr, reg, id);
			*matched_id = candidate;
			return 1;
		}
	}
	return 0;
}

int sensor_scan_ext(
	const sensor_ext_ssi_t *ext_ssi, uint16_t *ext_dev_addr, uint8_t *ext_dev_reg, int dev_addr_count,
	const uint8_t dev_addr[], const uint8_t dev_reg[], const uint8_t dev_id[], const int dev_ids[]
)
{
	return sensor_scan_table_walk(
		ext_dev_addr, ext_dev_reg, dev_addr_count, dev_addr, dev_reg, dev_id, dev_ids,
		NULL, scan_ext_probe_reg, (void *)ext_ssi
	);
}
