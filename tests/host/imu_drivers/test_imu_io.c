#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <hal/nrf_gpio.h>

#include "sensor/imu/ICM42686.h"
#include "sensor/imu/ICM42688.h"
#include "sensor/imu/ICM56686.h"
#include "sensor/imu/LSM6DSM.h"
#include "sensor/imu/LSM6DSO.h"

#include "sensor/imu/LSM6DSV.h"

void host_bus_reset(void);
void host_bus_fail_read(int reg);
void host_bus_set_register(uint8_t reg, uint8_t value);
uint8_t host_bus_register(uint8_t reg);
size_t host_bus_read_transaction(uint8_t reg, unsigned occurrence);
uint32_t host_bus_write_ms(size_t index);
size_t host_bus_write_count(void);
size_t host_bus_write_transaction(size_t index);
uint8_t host_bus_write_reg(size_t index);
uint8_t host_bus_write_value(size_t index);
uint8_t host_bus_write_bank(size_t index);
void host_bus_fail_transaction(size_t transaction);
size_t host_bus_transaction_count(void);
void host_bus_icm_banked(bool applied_on_failure);
uint8_t host_bus_current_bank(void);
void host_bus_fifo(uint8_t reg, bool bytes);
void host_bus_fifo_load(const uint8_t *data, size_t bytes);
size_t host_bus_interval_bytes(void);
unsigned host_bus_gyro_discontinuities(void);

static unsigned writes_value(uint8_t reg, uint8_t value)
{
	unsigned count = 0;
	for (size_t i = 0; i < host_bus_write_count(); i++)
		count += host_bus_write_reg(i) == reg && host_bus_write_value(i) == value;
	return count;
}

static size_t write_index(uint8_t reg, uint8_t value)
{
	for (size_t i = 0; i < host_bus_write_count(); i++)
		if (host_bus_write_reg(i) == reg && host_bus_write_value(i) == value)
			return i;
	assert(false);
	return 0;
}

static void test_drdy_write_failures(uint8_t (*setup)(uint16_t), size_t writes)
{
	for (size_t i = 1; i <= writes; i++) {
		size_t failed = host_bus_transaction_count() + i;
		host_bus_fail_transaction(failed);
		assert(setup(0x123) == 0);
		assert(host_bus_transaction_count() == failed);
	}
}

struct icm_case {
	int (*init)(float, float, float, float *, float *);
	uint16_t (*fifo_read)(uint8_t *, uint16_t);
	void (*accel_read)(float *);
	void (*gyro_read)(float *);
	uint8_t (*drdy)(uint16_t);
	uint8_t count, clock_pin, accel, gyro, watermark, source;
	float accel_range, gyro_range;
	uint8_t fifo_config;
};

static void test_icm(const struct icm_case *d)
{
	float a, g;
	host_bus_reset();
	host_bus_fail_read(d->count);
	assert(d->init(32768, .0025f, .0025f, &a, &g) == -1);
	/* Failure must not trigger the internal-clock fallback writes. */
	assert(writes_value(d->clock_pin, 0) == 0);
	host_bus_reset();
	assert(d->init(32768, .0025f, .0025f, &a, &g) == 0);
	assert(writes_value(d->clock_pin, 0) == 1);
	host_bus_reset();
	host_bus_set_register(d->count + 1, 1);
	host_bus_set_register(ICM42688_INT_CONFIG1, 0x70);
	assert(d->init(32768, .0025f, .0025f, &a, &g) == SENSOR_IMU_CLOCK_EXTERNAL);
	assert(writes_value(d->clock_pin, 0) == 0);
	assert(host_bus_register(ICM42688_INT_CONFIG1) == 0x60);
	assert(host_bus_register(ICM42688_FIFO_CONFIG1) == d->fifo_config);
	assert((host_bus_register(ICM42688_ACCEL_CONFIG0) >> 5) == 0);
	assert((host_bus_register(ICM42688_GYRO_CONFIG0) >> 5) == 0);
	assert(fabsf(a - .002f * 32000 / 32768) < 1e-7f);

	float v[3];
	host_bus_reset();
	host_bus_set_register(d->accel, 0x40);
	host_bus_set_register(d->accel + 2, 0x80);
	d->accel_read(v);
	assert(v[0] == d->accel_range / 2 && v[1] == -d->accel_range && v[2] == 0);
	host_bus_set_register(d->gyro, 0x40);
	d->gyro_read(v);
	assert(v[0] == d->gyro_range / 2);
	host_bus_fail_read(d->accel);
	d->accel_read(v);
	assert(v[0] == 0 && v[1] == 0 && v[2] == 0);
	host_bus_fail_read(d->gyro);
	d->gyro_read(v);
	assert(v[0] == 0 && v[1] == 0 && v[2] == 0);
	host_bus_fail_read(-1);
	test_drdy_write_failures(d->drdy, 2);
	assert(d->drdy(0xFAB) == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
	assert(host_bus_register(d->watermark) == 0xAB);
	assert(host_bus_register(d->watermark + 1) == 0x0F);
	assert(host_bus_register(d->source) == 0x04);

	/* Large hardware counts are clamped before multiplication/narrowing. */
	uint8_t guarded[44];
	memset(guarded, 0xCC, sizeof(guarded));
	host_bus_reset();
	host_bus_fifo(d->count, false);
	host_bus_set_register(d->count, 0xFF);
	host_bus_set_register(d->count + 1, 0xFF);
	assert(d->fifo_read(guarded + 1, 41) == 2);
	assert(host_bus_interval_bytes() == 40);
	assert(guarded[0] == 0xCC && guarded[41] == 0xCC && guarded[42] == 0xCC);
}

static void test_icm56686_clock(void)
{
	const sensor_imu_t *imu = &sensor_imu_icm56686;
	float a, g;
	host_bus_reset();
	imu->update_fs(8, 1000, &a, &g);
	assert(a == 32 && g == 4000);
	host_bus_set_register(0x72, 0xe9);
	assert(imu->init(0, .01f, .0025f, &a, &g) == -ENODEV);
	host_bus_set_register(0x72, 0x08);
	host_bus_set_register(0x1d, 0x80);
	host_bus_fail_read(0x1d);
	assert(imu->shutdown() == -1);
	host_bus_fail_read(-1);
	assert(imu->shutdown() == 0);
	host_bus_fail_read(0x16);
	assert(imu->init(32768, .01f, .0025f, &a, &g) == -1);

	host_bus_fail_read(-1);
	assert(imu->init(32768, .01f, .0025f, &a, &g) == 0);
	assert(fabsf(a - .01f) < 1e-7f && fabsf(g - .0025f) < 1e-7f);
	host_bus_set_register(0x17, 1);
	assert(imu->init(32768, .01f, .0025f, &a, &g) == SENSOR_IMU_CLOCK_EXTERNAL);
	assert(host_bus_register(0x1f) == 9 && host_bus_register(0x20) == 7);
	assert(fabsf(a - 1 / 102.4f) < 1e-7f && fabsf(g - 1 / 409.6f) < 1e-7f);
}

static void test_icm56686_fifo(void)
{
	const sensor_imu_t *imu = &sensor_imu_icm56686;
	static const uint8_t frame[20] = {
		[0] = 0x78, [1] = 0x40, [7] = 0xc0, [13] = 0xff, [14] = 0x40, [18] = 0x84,
	};
	uint8_t data[41] = {0};
	float a[3], g[3], at, gt;
	host_bus_reset();
	host_bus_set_register(0x72, 0x08);
	host_bus_set_register(0x1d, 0x80);
	assert(imu->init(0, .01f, .0025f, &at, &gt) == 0);
	assert(host_bus_register(0x21) == 0x8f && host_bus_register(0x25) == 0x0f);
	host_bus_fifo(0x16, false);
	host_bus_set_register(0x17, 1);
	host_bus_fifo_load(frame, sizeof(frame));
	assert(imu->fifo_read(data, sizeof(data)) == 1);
	assert(host_bus_interval_bytes() == 20 && host_bus_register(0x17) == 0);
	assert(imu->temp_read() == 23.5f);
	for (uint8_t header = 0x78; header <= 0x7b; header++) {
		data[0] = header;
		assert(imu->fifo_process(0, data, a, g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
		assert(a[0] == 16 && g[0] == -2000);
		assert(a[1] == 8 * 32.0f / 524288 && g[1] == 4 * 4000.0f / 524288);
	}
	/* Start a new ODR epoch 156 ticks before wrap (one 400 Hz period). */
	data[0] = 0x79;
	for (int i = 1; i <= 5; i += 2)
		data[i] = 0x80;
	data[15] = 0xff;
	data[16] = 0x64;
	assert(imu->fifo_process(0, data, a, g) == SENSOR_FIFO_GYRO);
	assert(a[0] == 0 && g[0] == -2000);
	data[0] = 0x78;
	data[15] = data[16] = 0;
	assert(imu->fifo_process(0, data, a, g) == SENSOR_FIFO_GYRO);
	assert(host_bus_gyro_discontinuities() == 0);
	memcpy(data + 20, frame, sizeof(frame));
	data[20 + 15] = 0x20;
	assert(imu->fifo_process(1, data, a, g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
	assert(host_bus_gyro_discontinuities() == 1);
	data[0] = 0x7c;
	assert(imu->fifo_process(0, data, a, g) == 0);
	assert(host_bus_gyro_discontinuities() == 2);

	assert(imu->fifo_read(data, sizeof(data)) == 0);
	host_bus_set_register(0x0c, 1);
	assert(imu->temp_read() == 27);
	host_bus_set_register(0x17, 1);
	host_bus_fail_read(0x18);
	assert(imu->fifo_read(data, sizeof(data)) == 0);
	assert(host_bus_gyro_discontinuities() == 3);
}

static void test_icm56686_interrupts(void)
{
	const sensor_imu_t *imu = &sensor_imu_icm56686;
	const uint8_t active_low = NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW;
	host_bus_reset();
	host_bus_set_register(0x1d, 0x80);
	test_drdy_write_failures(imu->setup_DRDY, 2);
	assert(imu->setup_DRDY(0x123) == active_low);
	assert(host_bus_register(0x22) == 0x23 && host_bus_register(0x23) == 1);
	assert(host_bus_register(0x1a) == 0x02);
	host_bus_fail_transaction(host_bus_transaction_count() + 1);
	assert(imu->setup_WOM() == 0xff);
	assert(imu->setup_WOM() == active_low);
	assert(host_bus_register(0x1b) == 0x0e);
}

static void test_icm_state_isolation(void)
{
	float a, g;
	host_bus_reset();
	host_bus_set_register(ICM42686_FIFO_COUNTH + 1, 1);
	assert(icm42686_init(16000, .005f, .005f, &a, &g) == SENSOR_IMU_CLOCK_EXTERNAL);
	assert(icm_init(0, .005f, .005f, &a, &g) == 0);
	assert(icm42686_update_odr(.004f, .004f, &a, &g) == 0);
	assert(fabsf(a - .004f) < 1e-7f && fabsf(g - .004f) < 1e-7f);
	assert(icm_update_odr(.004f, .004f, &a, &g) == 0);
	assert(fabsf(a - .002f) < 1e-7f && fabsf(g - .002f) < 1e-7f);
}

struct wom_case {
	const char *name;
	const sensor_imu_t *imu;
	uint8_t who_am_i;
	uint8_t intf_config1_reset;
};

static void test_lsm_sensitivity(const sensor_imu_t *d, float accel_range, float gyro_range)
{
	float v[3];
	host_bus_set_register(0x29, 0x40);
	host_bus_set_register(0x23, 0x40);
	d->accel_read(v);
	assert(v[0] == accel_range / 2);
	d->gyro_read(v);
	assert(v[0] == 16384 * (35.0f * gyro_range / 1000000.0f));
}

static float lsm_accel_range(uint8_t ctrl1)
{
	/* Datasheet FS_XL[1:0] encoding, not the driver's range constants. */
	static const float ranges_g[] = {2, 16, 4, 8};
	return ranges_g[(ctrl1 >> 2) & 3];
}

static void test_lsm_wom(const struct wom_case *chip)
{
	const sensor_imu_t *d = chip->imu;
	bool dso = d == &sensor_imu_lsm6dso;
	bool ulp = chip->who_am_i == 0x6c;
	uint8_t ctrl1_reg = dso ? LSM6DSO_CTRL1 : LSM6DSM_CTRL1;
	uint8_t ctrl2_reg = dso ? LSM6DSO_CTRL2 : LSM6DSM_CTRL2;
	const float active_ranges[] = {2, 4, 8, 16};
	for (size_t i = 0; i < sizeof(active_ranges) / sizeof(active_ranges[0]); i++) {
		float a_range, g_range, a_period, g_period;
		host_bus_reset();
		d->update_fs(active_ranges[i], 1000, &a_range, &g_range);
		assert(a_range == active_ranges[i] && g_range == 1000);
		assert(d->init(0, .0025f, .0025f, &a_period, &g_period) == 0);
		uint8_t active_ctrl1 = host_bus_register(ctrl1_reg);
		uint8_t active_ctrl2 = host_bus_register(ctrl2_reg);
		assert(lsm_accel_range(active_ctrl1) == active_ranges[i]);
		test_lsm_sensitivity(d, a_range, g_range);

		/*
		 * Model the register reset performed by sensor_shutdown() before
		 * sensor_setup_WOM(). Keep the driver caches intact, as in RAM.
		 * WAKE_UP_DUR (0x5c) resets to zero, including DSO WAKE_THS_W.
		 */
		host_bus_reset();
		host_bus_set_register(0x0f, chip->who_am_i);
		assert(d->setup_WOM() == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
		uint8_t ctrl1 = host_bus_register(ctrl1_reg);
		uint8_t duration = host_bus_register(0x5c);
		unsigned divisor = dso && (duration & 0x10) ? 256 : 64;
		float threshold_mg = (host_bus_register(0x5b) & 0x3f) * lsm_accel_range(ctrl1) * 1000 / divisor;
		assert(threshold_mg == 31.25f);
		assert(ctrl1 == 0x20 && host_bus_register(ctrl2_reg) == 0); /* 26 Hz, ±2 g, gyro off */
		size_t gyro_off = write_index(ctrl2_reg, 0);
		size_t mode = write_index(0x15, ulp ? 0 : 0x10);
		size_t accel_on = write_index(ctrl1_reg, 0x20);
		if (ulp) {
			size_t accel_off = write_index(ctrl1_reg, 0);
			size_t enable_ulp = write_index(LSM6DSO_CTRL5, 0x80);
			assert(gyro_off < accel_off && accel_off < mode && mode < enable_ulp && enable_ulp < accel_on);
		} else {
			assert(gyro_off < mode && mode < accel_on);
			assert(writes_value(LSM6DSO_CTRL5, 0x80) == 0);
		}
		assert(host_bus_register(0x17) == (dso ? 0xf4 : 0x74));
		size_t filter = write_index(dso ? LSM6DSO_TAP_CFG0 : LSM6DSM_TAP_CFG, 0x10);
		size_t pin = write_index(0x12, 0x30);
		size_t enable = write_index(0x58, dso ? 0x80 : 0x90);
		size_t route = write_index(0x5e, 0x20);
		assert(pin < enable && enable < route && filter < enable);
		assert(host_bus_write_ms(enable) >= host_bus_write_ms(accel_on) + 80);
		size_t cleared = host_bus_read_transaction(0x1b, 1);
		assert(host_bus_write_transaction(filter) < cleared && cleared < host_bus_write_transaction(enable));
		assert(host_bus_write_transaction(route) < host_bus_read_transaction(0x1b, 2));
		assert(duration == 0); /* No extra wake duration or alternate scale. */
		test_lsm_sensitivity(d, a_range, g_range);

		/*
		 * Wake reinitialization must restore the saved active full scale
		 * even at the same ODR; WOM must not replace update_fs()'s cache.
		 */
		host_bus_reset();
		assert(d->init(0, .0025f, .0025f, &a_period, &g_period) == 0);
		assert(host_bus_register(ctrl1_reg) == active_ctrl1);
		assert(host_bus_register(ctrl2_reg) == active_ctrl2);
		assert(lsm_accel_range(host_bus_register(ctrl1_reg)) == active_ranges[i]);
		test_lsm_sensitivity(d, a_range, g_range);
		printf("%s: active=%.0fg, WOM=%.2fmg, restored=%.0fg\n",
		       chip->name, active_ranges[i], threshold_mg,
		       lsm_accel_range(host_bus_register(ctrl1_reg)));
	}
}

/* Bank 0 reset defaults from DS-000348 and DS-000347. */
enum { ICM42686_INTF_CONFIG1_RESET = 0x51, ICM42688_INTF_CONFIG1_RESET = 0x91 };

static void reset_wom_bus(const struct wom_case *chip, bool applied_on_failure)
{
	host_bus_reset();
	if (!chip->intf_config1_reset) {
		host_bus_set_register(0x0f, chip->who_am_i);
		return;
	}

	host_bus_icm_banked(applied_on_failure);
	host_bus_set_register(ICM42688_INT_STATUS, 0x10);
	host_bus_set_register(ICM42688_INT_SOURCE0, 0x10);
	host_bus_set_register(ICM42688_INT_CONFIG1, 0x10);
	host_bus_set_register(ICM42688_ACCEL_CONFIG0, 0x06);
	host_bus_set_register(ICM42688_INTF_CONFIG1, chip->intf_config1_reset);
}

static void test_icm_wom_clock(const struct wom_case *chip)
{
	uint8_t reset_value = chip->intf_config1_reset;
	uint8_t config = reset_value == ICM42686_INTF_CONFIG1_RESET ? 0x4a : 0x2a;
	for (unsigned clock_bits = 0; clock_bits <= 0x0c; clock_bits += 0x0c) {
		reset_wom_bus(chip, false);
		host_bus_set_register(ICM42688_INTF_CONFIG1, reset_value | clock_bits);
		assert(chip->imu->setup_WOM() == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
		assert(host_bus_register(ICM42688_ACCEL_CONFIG0) == config);
		uint8_t expected = reset_value | (clock_bits & 0x04);
		assert(host_bus_register(ICM42688_INTF_CONFIG1) == expected);
		assert(writes_value(ICM42688_INTF_CONFIG1, expected) == (clock_bits != 0));

		size_t accel = write_index(ICM42688_ACCEL_CONFIG0, config);
		size_t power = write_index(ICM42688_PWR_MGMT0, 0x02);
		size_t bank4 = write_index(ICM42688_REG_BANK_SEL, 4);
		size_t bank0 = write_index(ICM42688_REG_BANK_SEL, 0);
		size_t route = write_index(ICM42688_INT_SOURCE1, 0x07);
		size_t smd = write_index(ICM42688_SMD_CONFIG, 0x01);
		assert(write_index(ICM42688_INT_SOURCE0, 0) < accel);
		assert(write_index(ICM42688_INT_CONFIG1, 0) < accel);
		assert(accel < power && power < bank4);
		assert(host_bus_write_ms(power + 1) >= host_bus_write_ms(power) + 1);
		if (clock_bits)
			assert(write_index(ICM42688_INTF_CONFIG1, expected) < bank4);
		for (uint8_t reg = ICM42688_ACCEL_WOM_X_THR; reg <= ICM42688_ACCEL_WOM_Z_THR; reg++) {
			size_t threshold = write_index(reg, 0x08);
			assert(bank4 < threshold && threshold < bank0 && host_bus_write_bank(threshold) == 4);
			assert(host_bus_write_ms(bank0) >= host_bus_write_ms(threshold) + 1);
		}
		assert(bank0 < route && route < smd);
		assert(host_bus_write_ms(route) >= host_bus_write_ms(bank0) + 80);
		assert(host_bus_write_ms(smd) == host_bus_write_ms(route) + 50);
	}
}

static void test_wom(void)
{
	const struct wom_case drivers[] = {
		{"ICM42686", &sensor_imu_icm42686, 0, ICM42686_INTF_CONFIG1_RESET},
		{"ICM42688", &sensor_imu_icm42688, 0, ICM42688_INTF_CONFIG1_RESET},
		{"LSM6DSM", &sensor_imu_lsm6dsm, 0x6a, 0},
		{"LSM6DS3", &sensor_imu_lsm6dsm, 0x69, 0},
		{"LSM6DSO", &sensor_imu_lsm6dso, 0x6c, 0},
		{"LSM6DSR/ISM330DHCX", &sensor_imu_lsm6dso, 0x6b, 0},
	};
	for (size_t i = 0; i < sizeof(drivers) / sizeof(drivers[0]); i++) {
		const struct wom_case *chip = &drivers[i];
		uint8_t intf_config1_reset = chip->intf_config1_reset;
		if (intf_config1_reset)
			test_icm_wom_clock(chip);
		else
			test_lsm_wom(chip);
		reset_wom_bus(chip, false);
		assert(chip->imu->setup_WOM() == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
		size_t transactions = host_bus_transaction_count();
		assert(transactions > 0);
		size_t select_bank4 = 0, restore_bank0 = 0;
		if (intf_config1_reset) {
			assert(host_bus_current_bank() == 0);
			assert(host_bus_register(ICM42688_INT_CONFIG1) == 0);
			for (size_t j = 0; j < host_bus_write_count(); j++) {
				uint8_t reg = host_bus_write_reg(j);
				if (reg == ICM42688_REG_BANK_SEL) {
					if (host_bus_write_value(j) == 4)
						select_bank4 = host_bus_write_transaction(j);
					else if (host_bus_write_value(j) == 0)
						restore_bank0 = host_bus_write_transaction(j);
				}
				if (reg >= ICM42688_ACCEL_WOM_X_THR && reg <= ICM42688_ACCEL_WOM_Z_THR)
					assert(host_bus_write_bank(j) == 4);
			}
			assert(select_bank4 > 0 && restore_bank0 > select_bank4);
		}
		for (size_t failure = 1; failure <= transactions; failure++) {
			if (failure == select_bank4 || failure == restore_bank0)
				continue;
			reset_wom_bus(chip, false);
			host_bus_fail_transaction(failure);
			assert(chip->imu->setup_WOM() == 0xFF);
			if (intf_config1_reset) {
				for (size_t j = 0; j < host_bus_write_count(); j++) {
					uint8_t reg = host_bus_write_reg(j);
					if (reg >= ICM42688_ACCEL_WOM_X_THR && reg <= ICM42688_ACCEL_WOM_Z_THR)
						assert(host_bus_write_bank(j) == 4);
				}
				assert(host_bus_current_bank() == 0);
			}
		}
		if (intf_config1_reset) {
			const uint8_t rmw_regs[] = {ICM42688_INT_CONFIG1, ICM42688_INTF_CONFIG1};
			for (size_t j = 0; j < sizeof(rmw_regs) / sizeof(rmw_regs[0]); j++) {
				reset_wom_bus(chip, false);
				uint8_t reset_value = host_bus_register(rmw_regs[j]);
				host_bus_fail_read(rmw_regs[j]);
				assert(chip->imu->setup_WOM() == 0xFF);
				assert(host_bus_register(rmw_regs[j]) == reset_value);
				assert(writes_value(ICM42688_REG_BANK_SEL, 4) == 0);
			}
			for (unsigned applied = 0; applied < 2; applied++) {
				reset_wom_bus(chip, applied);
				host_bus_fail_transaction(select_bank4);
				assert(chip->imu->setup_WOM() == 0xFF && host_bus_current_bank() == 0);
				assert(writes_value(ICM42688_REG_BANK_SEL, 0) == 1);
				for (size_t j = 0; j < host_bus_write_count(); j++) {
					uint8_t reg = host_bus_write_reg(j);
					assert(reg < ICM42688_ACCEL_WOM_X_THR || reg > ICM42688_ACCEL_WOM_Z_THR);
				}
				reset_wom_bus(chip, applied);
				host_bus_fail_transaction(restore_bank0);
				assert(chip->imu->setup_WOM() == 0xFF);
				assert(host_bus_current_bank() == (applied ? 0 : 4));
				assert(writes_value(ICM42688_INT_SOURCE1, 0x07) == 0);
				assert(writes_value(ICM42688_SMD_CONFIG, 0x01) == 0);
			}
		}
		printf("%s WOM: %zu individual bus failures rejected\n", drivers[i].name, transactions);
	}
}

static void test_dso_fifo_discontinuity(void)
{
	const uint8_t flags[] = {0, 1U << 5, 1U << 3, 1U << 6};
	for (size_t i = 0; i < sizeof(flags); i++) {
		host_bus_reset();
		host_bus_fifo(LSM6DSO_FIFO_STATUS1, true);
		host_bus_set_register(LSM6DSO_FIFO_STATUS1, 1);
		host_bus_set_register(LSM6DSO_FIFO_STATUS1 + 1, flags[i]);
		uint8_t record[7];
		assert(lsm6dso_fifo_read(record, sizeof(record)) == 1);
		assert(host_bus_gyro_discontinuities() == (i >= 2 ? 1U : 0U));
	}
	host_bus_reset();
	host_bus_fail_read(LSM6DSO_FIFO_STATUS1);
	uint8_t record[7];
	assert(lsm6dso_fifo_read(record, sizeof(record)) == 0);
	assert(host_bus_gyro_discontinuities() == 0);
	host_bus_reset();
	host_bus_fifo(LSM6DSO_FIFO_STATUS1, true);
	host_bus_set_register(LSM6DSO_FIFO_STATUS1, 2);
	host_bus_fail_read(LSM6DSO_FIFO_DATA_OUT_TAG);
	assert(lsm6dso_fifo_read(record, sizeof(record)) == 0);
	assert(host_bus_gyro_discontinuities() == 1);
}

static void test_st_decode_isolation(void)
{
	host_bus_reset();
	float a_scale, g_scale;
	sensor_imu_lsm6dso.update_fs(8, 1000, &a_scale, &g_scale);
	sensor_imu_lsm6dsm.update_fs(4, 500, &a_scale, &g_scale);
	sensor_imu_lsm6dsv.update_fs(16, 2000, &a_scale, &g_scale);
	host_bus_set_register(LSM6DSV_WHO_AM_I, 0x71);
	assert(sensor_imu_lsm6dsv.init(0, .005f, .005f, &a_scale, &g_scale) == 0);

	uint8_t packet[7] = {0x10, 0, 0x40};
	float a[3], g[3];
	assert(sensor_imu_lsm6dsv.fifo_process(0, packet, a, g) == SENSOR_FIFO_ACCEL);
	assert(a[0] == 0 && a[2] == 8);
	assert(sensor_imu_lsm6dso.fifo_process(0, packet, a, g) == SENSOR_FIFO_ACCEL);
	assert(a[0] == 4 && a[2] == 0);
	packet[0] = 0x02; // DSM's software tag, not a DSO/DSV FIFO tag.
	assert(sensor_imu_lsm6dsm.fifo_process(0, packet, a, g) == SENSOR_FIFO_ACCEL);
	assert(a[0] == 2 && a[2] == 0);

	/* Legitimate all-zero gyro payloads must still report SENSOR_FIFO_GYRO. */
	uint8_t zero_gyro[7] = {0x08, 0, 0, 0, 0, 0, 0};
	g[0] = g[1] = g[2] = 99.0f;
	assert(sensor_imu_lsm6dsv.fifo_process(0, zero_gyro, a, g) == SENSOR_FIFO_GYRO);
	assert(g[0] == 0 && g[1] == 0 && g[2] == 0);
	g[0] = g[1] = g[2] = 99.0f;
	assert(sensor_imu_lsm6dso.fifo_process(0, zero_gyro, a, g) == SENSOR_FIFO_GYRO);
	assert(g[0] == 0 && g[1] == 0 && g[2] == 0);
	zero_gyro[0] = 0x01; // DSM software gyro tag.
	g[0] = g[1] = g[2] = 99.0f;
	assert(sensor_imu_lsm6dsm.fifo_process(0, zero_gyro, a, g) == SENSOR_FIFO_GYRO);
	assert(g[0] == 0 && g[1] == 0 && g[2] == 0);
}

static void test_lsm_gyro_standby_from_off(const sensor_imu_t *imu, uint8_t ctrl2, uint8_t ctrl4,
	uint8_t fifo_ctrl3)
{
	float a, g;
	host_bus_reset();
	assert(imu->init(0, 0, INFINITY, &a, &g) == 0 && a == 0 && g == INFINITY);
	assert((host_bus_register(ctrl2) & 0xf0) == 0x10);
	assert(host_bus_register(ctrl4) == 0x40 && host_bus_register(fifo_ctrl3) == 0);
	size_t writes = host_bus_write_count();
	assert(imu->update_odr(0, INFINITY, &a, &g) == 0 && g == INFINITY);
	assert(host_bus_write_count() == writes);

	assert(imu->update_odr(0, .08f, &a, &g) == 0 && g == .08f);
	uint8_t awake_batching = host_bus_register(fifo_ctrl3);
	assert(awake_batching != 0 && host_bus_register(ctrl4) == 0);
	assert((host_bus_register(ctrl2) & 0xf0) == 0x10);

	// A failed FIFO write leaves SLEEP_G set. The old configuration must be written again.
	host_bus_fail_transaction(host_bus_transaction_count() + 6);
	assert(imu->update_odr(0, INFINITY, &a, &g) < 0);
	assert(host_bus_register(ctrl4) == 0x40);
	assert(imu->update_odr(0, .08f, &a, &g) == 0 && g == .08f);
	assert(host_bus_register(ctrl4) == 0 && host_bus_register(fifo_ctrl3) == awake_batching);

	assert(imu->update_odr(0, .005f, &a, &g) == 0);
	assert(imu->update_odr(0, INFINITY, &a, &g) == 0 && g == INFINITY);
	assert(imu->update_odr(0, 0, &a, &g) == 0 && a == 0 && g == 0);
	assert((host_bus_register(ctrl2) & 0xf0) == 0);
	assert(host_bus_register(ctrl4) == 0 && host_bus_register(fifo_ctrl3) == 0);
	assert(imu->update_odr(0, INFINITY, &a, &g) == 0 && g == INFINITY);
	assert((host_bus_register(ctrl2) & 0xf0) == 0x10);
	assert(host_bus_register(ctrl4) == 0x40 && host_bus_register(fifo_ctrl3) == 0);
}

static void test_lsm_gyro_sleep(const sensor_imu_t *imu, uint8_t ctrl2, uint8_t gyro_odr_mask,
	uint8_t fifo_ctrl3, bool sleep_period_is_infinite)
{
	float a, g;
	host_bus_reset();
	assert(imu->update_odr(.01f, .0025f, &a, &g) == 0);
	uint8_t active_batching = host_bus_register(fifo_ctrl3);
	uint8_t gyro_odr = host_bus_register(ctrl2) & gyro_odr_mask;
	assert(gyro_odr != 0 && (active_batching & 0xf0) && (active_batching & 0x0f));
	test_drdy_write_failures(imu->setup_DRDY, 2);
	assert(imu->setup_DRDY(0x123) == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
	assert(host_bus_register(LSM6DSV_COUNTER_BDR_REG1) == 0x21);

	assert(imu->update_odr(.01f, INFINITY, &a, &g) == 0);
	assert(sleep_period_is_infinite ? isinf(g) : g == 0);
	assert((host_bus_register(ctrl2) & gyro_odr_mask) == gyro_odr);
	assert(host_bus_register(fifo_ctrl3) == (active_batching & 0x0f));
	assert(imu->setup_DRDY(0x123) == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
	assert(host_bus_register(LSM6DSV_COUNTER_BDR_REG1) == 0x01);

	assert(imu->update_odr(0, INFINITY, &a, &g) == 0);
	assert(host_bus_register(fifo_ctrl3) == 0);
	assert(imu->setup_DRDY(0x123) == 0);
	assert(host_bus_register(LSM6DSV_INT1_CTRL) == 0);

	assert(imu->update_odr(.01f, .0025f, &a, &g) == 0);
	assert(host_bus_register(fifo_ctrl3) == active_batching);
	assert(imu->setup_DRDY(0x123) == (NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW));
	assert(host_bus_register(LSM6DSV_COUNTER_BDR_REG1) == 0x21);
	assert(host_bus_register(LSM6DSV_INT1_CTRL) == 0x40);
}

int main(int argc, char **argv)
{
	const struct icm_case drivers[] = {
		{icm_init, icm_fifo_read, icm_accel_read, icm_gyro_read, icm_setup_DRDY,
		 ICM42688_FIFO_COUNTH, ICM42688_INTF_CONFIG5, ICM42688_ACCEL_DATA_X1,
		 ICM42688_GYRO_DATA_X1, ICM42688_FIFO_CONFIG2, ICM42688_INT_SOURCE0, 16, 2000, 0x14},
		{icm42686_init, icm42686_fifo_read, icm42686_accel_read, icm42686_gyro_read, icm42686_setup_DRDY,
		 ICM42686_FIFO_COUNTH, ICM42686_INTF_CONFIG5, ICM42686_ACCEL_DATA_X1,
		 ICM42686_GYRO_DATA_X1, ICM42686_FIFO_CONFIG2, ICM42686_INT_SOURCE0, 32, 4000, 0x17},
	};
	if (argc == 1 || !strcmp(argv[1], "icm")) {
		for (unsigned i = 0; i < sizeof(drivers) / sizeof(drivers[0]); i++) test_icm(&drivers[i]);
		test_icm_state_isolation();
		test_icm56686_clock();
		test_icm56686_fifo();
		test_icm56686_interrupts();
	}

	if (argc == 1 || !strcmp(argv[1], "lsm")) {
		test_lsm_gyro_standby_from_off(&sensor_imu_lsm6dsm, LSM6DSM_CTRL2, LSM6DSM_CTRL4, LSM6DSM_FIFO_CTRL3);
		test_drdy_write_failures(lsm6dsm_setup_DRDY, 3);
		test_lsm_gyro_standby_from_off(&sensor_imu_lsm6dso, LSM6DSO_CTRL2, LSM6DSO_CTRL4, LSM6DSO_FIFO_CTRL3);
		test_dso_fifo_discontinuity();
		float a = -42, g = -43;
		host_bus_reset();
		host_bus_fail_read(LSM6DSO_INTERNAL_FREQ_FINE);
		assert(lsm6dso_init(0, .0025f, .0025f, &a, &g) == -1);
		assert(a == -42 && g == -43);
		assert(host_bus_write_count() == 1); /* no ODR/FIFO writes after the failed probe */
		host_bus_reset();
		host_bus_set_register(LSM6DSO_INTERNAL_FREQ_FINE, (uint8_t)-10);
		assert(lsm6dso_init(0, .0025f, .0025f, &a, &g) == 0);
		assert(a > 0 && g > 0);
		test_lsm_gyro_sleep(&sensor_imu_lsm6dso, LSM6DSO_CTRL2, 0xf0, LSM6DSO_FIFO_CTRL3, true);
		test_lsm_gyro_sleep(&sensor_imu_lsm6dsv, LSM6DSV_CTRL2, 0x0f, LSM6DSV_FIFO_CTRL3, false);
		test_st_decode_isolation();
	}
	if (argc == 1 || !strcmp(argv[1], "wom")) {
		test_wom();
	}
	puts("IMU I/O: failed probes, zero-only fallback, full-packet capacity and family behavior pass");
	return 0;
}
