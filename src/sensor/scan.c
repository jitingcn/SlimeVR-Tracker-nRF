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
#include <zephyr/drivers/i2c.h>

#include "scan_table.h"
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
#include "mag/ICT153xx.h"
#include "sensors_enum.h"
#endif

LOG_MODULE_REGISTER(sensor_scan, LOG_LEVEL_INF);

static void scan_i2c_pre_addr(void *ctx, uint16_t addr)
{
	const struct device *dev = ctx;
	/* AN-000364: in I2C mode after power-up, ICM-45686 may NACK the first
	 * transaction, so issue a dummy read on each address before probing. */
	uint8_t dummy;
	i2c_reg_read_byte(dev, addr, 0x00, &dummy);
}

static int scan_i2c_probe_reg(
	void *ctx, uint16_t addr, uint8_t reg, uint8_t preferred_reg, int id_cnt,
	const uint8_t *dev_id_slice, const int *dev_ids_slice, int *matched_id
)
{
	const struct device *dev = ctx;
	bool ict_probe = false;
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
	/* Match the complete table row: IMU and magnetometer enum values overlap. */
	ict_probe = addr == ICT153XX_I2C_ADDR && reg == ICT153XX_MANU_ID && id_cnt == 1
		&& dev_id_slice[0] == ICT153XX_MANU_ID_VALUE && dev_ids_slice[0] == MAG_ICT153XX;
#endif
	/* A retained legacy 0x1E probe must not identify ICT magnetic data as another chip. */
	if (!(preferred_reg == 0xFF || preferred_reg == reg
		  || (ict_probe && (preferred_reg == 0x0A || preferred_reg == 0x0F || preferred_reg == 0x4F)))) {
		return 0;
	}

	uint8_t id = 0;
	int err;
	LOG_DBG("Scanning register: 0x%02X", reg);
	if (reg == 0x40 && addr >= 0x10 && addr <= 0x13) { /* edge case for BMM150 */
		err = i2c_reg_write_byte(dev, addr, 0x4B, 0x01); /* BMM150 needs power control enabled */
		if (err) {
			return -1;
		}
		LOG_DBG("Power up BMM150");
		k_msleep(2); /* BMM150 start-up */
	}
	if (reg == 0x00 && addr >= 0x14 && addr <= 0x17) { /* edge case for BMM350 */
		uint8_t buf[3] = {0};
		err = i2c_burst_read(dev, addr, reg, buf, 3); /* BMM350 has two dummy bytes on read */
		id = buf[2];
	} else {
		err = i2c_reg_read_byte(dev, addr, reg, &id);
	}
	LOG_DBG("Read value: 0x%02X", id);
	if (err) {
		return -1;
	}

	for (int l = 0; l < id_cnt; l++) {
		if (id == dev_id_slice[l]) {
#if defined(CONFIG_SENSOR_DRV_ICT153XX)
			if (ict_probe) {
				uint8_t chip_id = 0;
				if (i2c_reg_read_byte(dev, addr, ICT153XX_CHIP_ID, &chip_id)
					|| chip_id != ICT153XX_CHIP_ID_VALUE) {
					break;
				}
			}
#endif
			LOG_INF("Valid device found at address: 0x%02X (register: 0x%02X, value: 0x%02X)", addr, reg, id);
			*matched_id = dev_ids_slice[l];
			return 1;
		}
	}
	return 0;
}

int sensor_scan_i2c(
	struct i2c_dt_spec *i2c_dev, uint8_t *i2c_dev_reg, int dev_addr_count,
	const uint8_t dev_addr[], const uint8_t dev_reg[], const uint8_t dev_id[], const int dev_ids[]
)
{
	return sensor_scan_table_walk(
		&i2c_dev->addr, i2c_dev_reg, dev_addr_count, dev_addr, dev_reg, dev_id, dev_ids,
		scan_i2c_pre_addr, scan_i2c_probe_reg, (void *)i2c_dev->bus
	);
}
