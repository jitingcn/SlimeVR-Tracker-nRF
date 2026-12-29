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
#include "globals.h"
#include "system/system.h"
#include "sensors.h"
#include "sensor_internal.h"

#if DEBUG
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_DBG);
#else
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_INF);
#endif

#define SPI_OP SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_WORD_SET(8)

#if DT_NODE_HAS_STATUS(DT_NODELABEL(imu_spi), okay)
#define SENSOR_IMU_SPI_EXISTS true
#define SENSOR_IMU_SPI_NODE DT_NODELABEL(imu_spi)
static struct spi_dt_spec sensor_imu_spi_dev = SPI_DT_SPEC_GET(SENSOR_IMU_SPI_NODE, SPI_OP);
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(imu), okay)
#define SENSOR_IMU_EXISTS true
#define SENSOR_IMU_NODE DT_NODELABEL(imu)
static struct i2c_dt_spec sensor_imu_dev = I2C_DT_SPEC_GET(SENSOR_IMU_NODE);
#else
static struct i2c_dt_spec sensor_imu_dev = {0};
#endif
#if !SENSOR_IMU_SPI_EXISTS && !SENSOR_IMU_EXISTS
#error "IMU node does not exist"
#endif
static uint8_t sensor_imu_dev_reg = 0xFF;

#if CONFIG_SENSOR_USE_MAGNETOMETER
#if DT_NODE_HAS_STATUS(DT_NODELABEL(mag_spi), okay)
#define SENSOR_MAG_SPI_EXISTS true
#define SENSOR_MAG_SPI_NODE DT_NODELABEL(mag_spi)
static struct spi_dt_spec sensor_mag_spi_dev = SPI_DT_SPEC_GET(SENSOR_MAG_SPI_NODE, SPI_OP);
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(mag), okay)
#define SENSOR_MAG_EXISTS true
#define SENSOR_MAG_NODE DT_NODELABEL(mag)
static struct i2c_dt_spec sensor_mag_dev = I2C_DT_SPEC_GET(SENSOR_MAG_NODE);
#else
static struct i2c_dt_spec sensor_mag_dev = {0};
#endif
#if SENSOR_IMU_SPI_EXISTS // might exist
#define SENSOR_MAG_EXT_EXISTS true
#endif
#if !SENSOR_MAG_SPI_EXISTS && !SENSOR_MAG_EXISTS && !SENSOR_MAG_EXT_EXISTS
#warning "Magnetometer node does not exist"
#endif
static uint8_t sensor_mag_dev_reg = 0xFF;
#endif

/* 10 % above the 50 ms the IMUs need: one Smol missed its IMU on most boots. */
#define SENSOR_SCAN_COLD_POWER_UP_DELAY_MS 55

static int sensor_scan_last_power_up_delay_ms = SENSOR_SCAN_COLD_POWER_UP_DELAY_MS;

void sensor_scan_log_spi(enum sensor_interface_dev dev)
{
#if SENSOR_IMU_SPI_EXISTS
	if (dev == SENSOR_INTERFACE_DEV_IMU) {
		LOG_INF("Requested SPI frequency: %.2fMHz", (double)sensor_imu_spi_dev.config.frequency / 1000000.0);
	}
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER && SENSOR_MAG_SPI_EXISTS
	if (dev == SENSOR_INTERFACE_DEV_MAG) {
		LOG_INF("Requested SPI frequency: %.2fMHz", (double)sensor_mag_spi_dev.config.frequency / 1000000.0);
	}
#endif
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
bool sensor_mag_uses_i2c_passthrough(void)
{
	return (sensor_mag_dev.addr & 0x80) && !(sensor_imu_dev_reg & 0x80);
}

const char *sensor_mag_display_name(int mag_id)
{
	if (mag_id == MAG_QMC6309 && (sensor_mag_dev.addr & 0x7f) == 0x0c) {
		return "QMC6309H";
	}
	return dev_mag_names[mag_id];
}
#endif

void sensor_scan_reset_hints(void)
{
	sensor_imu_dev.addr = 0x00;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_mag_dev.addr = 0x00;
#endif
	sensor_imu_dev_reg = 0xFF;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_mag_dev_reg = 0xFF;
#endif
}

static void sensor_scan_read(void)
{
	if (retained->imu_addr != 0) {
		sensor_imu_dev.addr = retained->imu_addr;
		sensor_imu_dev_reg = retained->imu_reg;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (retained->mag_addr != 0) {
		sensor_mag_dev.addr = retained->mag_addr;
		sensor_mag_dev_reg = retained->mag_reg;
	}
	// If magnetometer is enabled but address indicates "not found/ignored" (>= 0x7F),
	// reset to 0 so scan functions perform a full bus search instead of skipping
	if (retained->mag_enabled && (sensor_mag_dev.addr & 0x7F) >= 0x7F) {
		LOG_INF("Magnetometer enabled but no valid address, will search");
		sensor_mag_dev.addr = 0x00;
		sensor_mag_dev_reg = 0xFF;
	}
#endif
	LOG_INF("IMU address: 0x%02X, register: 0x%02X", sensor_imu_dev.addr, sensor_imu_dev_reg);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	LOG_INF("Magnetometer address: 0x%02X, register: 0x%02X", sensor_mag_dev.addr, sensor_mag_dev_reg);
#endif
}

static void sensor_scan_write(void)
{
	retained->imu_addr = sensor_imu_dev.addr;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_addr = sensor_mag_dev.addr;
#endif
	retained->imu_reg = sensor_imu_dev_reg;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_reg = sensor_mag_dev_reg;
#endif
	retained_update();
}

static void sensor_scan_clear(void)
{
	retained->imu_addr = 0x00;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_addr = 0x00;
#endif
	retained->imu_reg = 0xFF;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_reg = 0xFF;
#endif
	retained_update();
}

static int sensor_scan_imu_once(void)
{
	int imu_id = -1;
#if SENSOR_IMU_SPI_EXISTS
	/* Bitbang has no controller frequency clamp; retain its DT validation cap. */
#if DT_NODE_HAS_COMPAT(DT_BUS(SENSOR_IMU_SPI_NODE), zephyr_spi_bitbang)
	sensor_imu_spi_dev.config.frequency = MIN(MHZ(10), DT_PROP(SENSOR_IMU_SPI_NODE, spi_max_frequency));
#else
	sensor_imu_spi_dev.config.frequency = MHZ(10);
#endif
	LOG_INF("Scanning SPI bus for IMU");
	imu_id = sensor_scan_imu_spi(&sensor_imu_spi_dev, &sensor_imu_dev_reg);
	if (imu_id >= 0) {
		sensor_interface_register_sensor_imu_spi(&sensor_imu_spi_dev);
	}
#endif
#if SENSOR_IMU_EXISTS
	if (imu_id < 0) {
		LOG_INF("Scanning I2C bus for IMU");
		imu_id = sensor_scan_imu(&sensor_imu_dev, &sensor_imu_dev_reg);
		if (imu_id >= 0) {
			sensor_interface_register_sensor_imu_i2c(&sensor_imu_dev);
		}
	}
#endif
#if !SENSOR_IMU_SPI_EXISTS && !SENSOR_IMU_EXISTS
	LOG_ERR("IMU node does not exist");
#endif
	return imu_id;
}

int sensor_scan(struct sensor_binding *binding)
{
	sensor_scan_read();
	// Enable external clock for IMU if hardware is available
	float clock_actual_rate = 0;
	int clock_err = set_sensor_clock(true, 32768, &clock_actual_rate);
	if (clock_err == 0 && clock_actual_rate != 0) {
		LOG_INF("Sensor clock enabled: %.2fHz", (double)clock_actual_rate);
	}

	bool retained_imu_known = sensor_imu_dev.addr != 0 || sensor_imu_dev_reg != 0xFF;
	sensor_scan_last_power_up_delay_ms
		= retained_imu_known ? CONFIG_SENSOR_RETAINED_SCAN_POWER_UP_DELAY_MS : SENSOR_SCAN_COLD_POWER_UP_DELAY_MS;
	if (sensor_scan_last_power_up_delay_ms > 0) {
		k_msleep(sensor_scan_last_power_up_delay_ms);
	}

	int imu_id = sensor_scan_imu_once();
	/* Failed boot probes need a real power-up retry, not another 5 ms.
	 * Keep the successful fast path unchanged. Both full rescans fit well
	 * within the existing 10 s scan watchdog and run only after failure. */
	for (unsigned retry = 0; imu_id < 0 && retry < 2; retry++) {
		unsigned delay_ms = retry ? 1000U : 250U;
		LOG_WRN("No IMU found; retrying full scan in %u ms", delay_ms);
		k_msleep(delay_ms);
		sensor_imu_dev.addr = 0x00;
		sensor_imu_dev_reg = 0xFF;
		imu_id = sensor_scan_imu_once();
	}
	if (imu_id >= (int)ARRAY_SIZE(dev_imu_names)) {
		LOG_WRN("Found unknown device");
	} else if (imu_id < 0) {
		LOG_ERR("No IMU detected");
	} else {
		LOG_INF("Found %s", dev_imu_names[imu_id]);
	}
	if (imu_id >= 0) {
		if (imu_id >= (int)ARRAY_SIZE(sensor_imus) || sensor_imus[imu_id] == NULL
			|| sensor_imus[imu_id] == &sensor_imu_none) {
			sensor_scan_clear(); // clear invalid sensor data
			binding->imu = &sensor_imu_none;
			LOG_ERR("IMU not supported");
			set_sensor_fault(SYS_SENSOR_FAULT_OTHER);
			return -1; // an IMU was detected but not supported
		}
		binding->imu = sensor_imus[imu_id];
	} else {
		sensor_scan_clear(); // clear invalid sensor data
		binding->imu = &sensor_imu_none;
		set_sensor_fault(SYS_SENSOR_FAULT_MISSING);
		return -1; // no IMU detected! something is very wrong
	}

#if CONFIG_SENSOR_USE_MAGNETOMETER
	int mag_id = -1;
#if SENSOR_MAG_SPI_EXISTS
	const uint32_t mag_spi_hz = MIN(DT_PROP(SENSOR_MAG_SPI_NODE, spi_max_frequency), MHZ(10));
	struct spi_dt_spec *probe_bus = &sensor_mag_spi_dev;
#if IS_ENABLED(CONFIG_SENSOR_DRV_AK09940) && DT_PROP(SENSOR_MAG_SPI_NODE, spi_max_frequency) > 2000000
	/* AK09940A needs >=150 ns per half-cycle. A separate config pointer lets
	 * the controller switch from slow discovery to full speed for other chips. */
	static struct spi_dt_spec slow_probe = SPI_DT_SPEC_GET(SENSOR_MAG_SPI_NODE, SPI_OP);
	slow_probe.config.frequency = MHZ(2);
	probe_bus = &slow_probe;
#endif
	sensor_mag_spi_dev.config.frequency = mag_spi_hz;
	LOG_INF("Scanning SPI bus for magnetometer");
	mag_id = sensor_scan_mag_spi(probe_bus, &sensor_mag_dev_reg);
	if (mag_id >= 0) {
		if (mag_id == MAG_AK09940)
			sensor_mag_spi_dev.config.frequency = probe_bus->config.frequency;
		sensor_interface_register_sensor_mag_spi(&sensor_mag_spi_dev);
	}
#endif
#if SENSOR_MAG_EXISTS
	if (mag_id < 0) {
		LOG_INF("Scanning bus for magnetometer");
		mag_id = sensor_scan_mag(&sensor_mag_dev, &sensor_mag_dev_reg);
		if (mag_id >= 0) {
			sensor_interface_register_sensor_mag_i2c(&sensor_mag_dev);
		}
	}
	if (mag_id < 0 && !(sensor_imu_dev_reg & 0x80)) // I2C IMU
	{
		// IMU may support passthrough mode if the magnetometer is connected through the IMU
		int err = binding->imu->ext_setup(SENSOR_EXT_MODE_I2C_PASSTHROUGH); // reset later ends scan mode
		if (!err) {
			LOG_INF("Scanning bus for magnetometer through IMU passthrough");
			if (sensor_mag_dev.addr > 0x80) // marked as external
			{
				sensor_mag_dev.addr &= 0x7F;
				/* 0x7F+ or <8 = invalid; allow high addrs e.g. QMC6309 0x7C */
				if (sensor_mag_dev.addr >= 0x7F || sensor_mag_dev.addr < 8) {
					sensor_mag_dev.addr = 0x00; // reset to trigger full scan
					sensor_mag_dev_reg = 0xFF;
				}
			} else {
				sensor_mag_dev.addr = 0x00; // reset magnetometer data
				sensor_mag_dev_reg = 0xFF;
			}
			mag_id = sensor_scan_mag(&sensor_mag_dev, &sensor_mag_dev_reg);
			if (mag_id >= 0) {
				sensor_mag_dev.addr |= 0x80;                               // mark as external
				sensor_interface_register_sensor_mag_i2c(&sensor_mag_dev); // can register as i2c
			}
		}
	}
#endif
#if SENSOR_MAG_EXT_EXISTS
	if (mag_id < 0 && (sensor_imu_dev_reg & 0x80)) // SPI IMU
	{
		// IMU may support I2CM if the magnetometer is connected through the IMU
		int err = binding->imu->ext_setup(SENSOR_EXT_MODE_I2CM_PROXY);
		if (!err) {
			LOG_INF("Scanning bus for magnetometer through IMU I2CM");
			if (sensor_mag_dev.addr > 0x80) // marked as external
			{
				sensor_mag_dev.addr &= 0x7F;
				/* 0x7F+ or <8 = invalid; allow high addrs e.g. QMC6309 0x7C */
				if (sensor_mag_dev.addr >= 0x7F || sensor_mag_dev.addr < 8) {
					sensor_mag_dev.addr = 0x00; // reset to trigger full scan
					sensor_mag_dev_reg = 0xFF;
				}
			} else {
				sensor_mag_dev.addr = 0x00; // reset magnetometer data
				sensor_mag_dev_reg = 0xFF;
			}
			mag_id = sensor_scan_mag_ext(sensor_interface_ext_get(), &sensor_mag_dev.addr, &sensor_mag_dev_reg);
			if (mag_id >= 0 && mag_id < (int)ARRAY_SIZE(sensor_mags) && sensor_mags[mag_id] != NULL
				&& sensor_mags[mag_id] != &sensor_mag_none) {
				err = sensor_interface_register_sensor_mag_ext(
					sensor_mag_dev.addr,
					sensor_mags[mag_id]->ext_min_burst,
					sensor_mags[mag_id]->ext_burst
				);
				sensor_mag_dev.addr |= 0x80; // mark as external
				if (err) {
					mag_id = -1;
					LOG_ERR("Failed to register magnetometer external interface");
				}
			}
		}
	}
#endif
#if !SENSOR_MAG_SPI_EXISTS && !SENSOR_MAG_EXISTS && !SENSOR_MAG_EXT_EXISTS
	LOG_WRN("Magnetometer node does not exist");
#endif
	if (mag_id >= (int)ARRAY_SIZE(dev_mag_names)) {
		LOG_WRN("Found unknown device");
	} else if (mag_id < 0) {
		LOG_WRN("No magnetometer detected");
	} else {
		LOG_INF("Found %s", sensor_mag_display_name(mag_id));
	}
	if (mag_id >= 0) // if there is no magnetometer we do not care as much
	{
		if (mag_id >= (int)ARRAY_SIZE(sensor_mags) || sensor_mags[mag_id] == NULL
			|| sensor_mags[mag_id] == &sensor_mag_none) {
			binding->mag = &sensor_mag_none;
			binding->mag_available = false;
			LOG_ERR("Magnetometer not supported");
		} else {
			binding->mag = sensor_mags[mag_id];
#if IS_ENABLED(CONFIG_SENSOR_DRV_QMC6309)
			if (mag_id == MAG_QMC6309) {
				qmc_set_variant((sensor_mag_dev.addr & 0x7f) == 0x0c);
			}
#endif
			binding->mag_available = true;
		}
	} else {
		binding->mag = &sensor_mag_none;
		binding->mag_available = false; // marked as not available
	}
#endif

	sensor_scan_write();
	binding->imu_id = imu_id;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	binding->mag_id = mag_id;
#endif
	return 0;
}
