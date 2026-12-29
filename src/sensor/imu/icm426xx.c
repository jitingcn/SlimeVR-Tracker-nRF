/* 01/14/2022 Copyright Tlera Corporation
 * Created by Kris Winer. Library may be used freely and without limit with attribution.
 */
#include <math.h>

#include <zephyr/logging/log.h>
#include <hal/nrf_gpio.h>

#include "ICM42688.h"
#include "ICM42686.h"
#include "icm426xx_odr.h"
#include "sensor/sensor_none.h"

/* Both chips share the bank layout and use full-scale code zero in HiRes. */
#define FIFO_COUNT_RECORDS BIT(6)
#define INT_ASYNC_RESET BIT(4)
#define ACCEL_LP_CLK_SEL BIT(3)
#define FIFO_HIRES_TEMP (BIT(4) | BIT(2))
#define FIFO_ACCEL_GYRO (BIT(0) | BIT(1))
#define FIFO_MULT_I2C 0.00075f
#define FIFO_MULT_SPI 0.0001f

LOG_MODULE_REGISTER(ICM426XX, LOG_LEVEL_INF);

#include "icm426xx_io.h"

struct icm426xx_state {
	float clock_scale;
	float fifo_multiplier_factor;
	float fifo_multiplier;
	float fifo_temp;
	bool fifo_temp_valid;
	uint8_t accel_odr;
	uint8_t gyro_odr;
	uint8_t accel_mode;
	uint8_t gyro_mode;
};

static void invalidate_odr(struct icm426xx_state *state)
{
	state->accel_odr = 0xff;
	state->gyro_odr = 0xff;
	state->accel_mode = 0xff;
	state->gyro_mode = 0xff;
}

static int update_odr(struct icm426xx_state *state, float accel_period_s, float gyro_period_s,
	float *accel_actual_period_s, float *gyro_actual_period_s)
{
	uint8_t accel_mode = aMode_OFF;
	uint8_t gyro_mode = gMode_OFF;
	uint8_t accel_odr = 0;
	uint8_t gyro_odr = 0;

	if (accel_period_s <= 0 || accel_period_s == INFINITY) {
		accel_period_s = 0;
	} else {
		accel_mode = aMode_LN;
		accel_odr = icm426xx_select_odr((1.0f / accel_period_s) / state->clock_scale, &accel_period_s);
	}
	accel_period_s /= state->clock_scale;

	if (gyro_period_s <= 0) {
		gyro_period_s = 0;
	} else if (gyro_period_s == INFINITY) {
		gyro_mode = gMode_SBY;
		gyro_period_s = 0;
	} else {
		gyro_mode = gMode_LN;
		gyro_odr = icm426xx_select_odr((1.0f / gyro_period_s) / state->clock_scale, &gyro_period_s);
	}
	gyro_period_s /= state->clock_scale;

	bool mode_changed = state->accel_mode != accel_mode || state->gyro_mode != gyro_mode;
	if (mode_changed || state->accel_odr != accel_odr || state->gyro_odr != gyro_odr) {
		int err = 0;
		if (mode_changed) {
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_PWR_MGMT0, gyro_mode << 2 | accel_mode);
			k_busy_wait(250); // Allow >200 us after switching power modes.
		}
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_ACCEL_CONFIG0, accel_odr);
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_GYRO_CONFIG0, gyro_odr);
		if (err) {
			invalidate_odr(state);
			return err;
		}
		state->accel_mode = accel_mode;
		state->gyro_mode = gyro_mode;
		state->accel_odr = accel_odr;
		state->gyro_odr = gyro_odr;

		if (accel_period_s == gyro_period_s) {
			state->fifo_multiplier = 0;
		} else {
			float fastest = accel_period_s == 0 || (gyro_period_s > 0 && gyro_period_s < accel_period_s)
				? gyro_period_s : accel_period_s;
			state->fifo_multiplier = state->fifo_multiplier_factor / fastest;
		}
	}
	*accel_actual_period_s = accel_period_s;
	*gyro_actual_period_s = gyro_period_s;
	return 0;
}

static int set_clkin(bool enabled)
{
	uint8_t clkin = enabled ? 0x04 : 0x00;
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_REG_BANK_SEL, 1);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INTF_CONFIG5, clkin);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_REG_BANK_SEL, 0);
	err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INTF_CONFIG1, 0x04, clkin);
	return err;
}

static int init(struct icm426xx_state *state, bool fifo_inertial_bits, float clock_rate,
	float accel_period_s, float gyro_period_s, float *accel_actual_period_s, float *gyro_actual_period_s)
{
	state->fifo_temp_valid = false;
	state->fifo_multiplier_factor = sensor_interface_spi_configure(SENSOR_INTERFACE_DEV_IMU, MHZ(24), 0)
		? FIFO_MULT_I2C : FIFO_MULT_SPI;

	/* Keep each variant's reset and FIFO register sequence. */
	int err = 0;
	if (!fifo_inertial_bits) {
		err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_CONFIG1, INT_ASYNC_RESET, 0);
	}
	err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INTF_CONFIG0, FIFO_COUNT_RECORDS, FIFO_COUNT_RECORDS);
	if (fifo_inertial_bits) {
		err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_CONFIG1, INT_ASYNC_RESET, 0);
	}

	state->clock_scale = 1.0f;
	if (clock_rate > 0) {
		state->clock_scale = clock_rate / 32000.0f;
		err |= set_clkin(true);
	}
	invalidate_odr(state);
	err |= update_odr(state, accel_period_s, gyro_period_s, accel_actual_period_s, gyro_actual_period_s);

	k_msleep(1);
	uint8_t fifo_config = FIFO_HIRES_TEMP | (fifo_inertial_bits ? FIFO_ACCEL_GYRO : 0);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_FIFO_CONFIG1, fifo_config);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_FIFO_CONFIG, BIT(6));

	// FIFO activity is a CLKIN fallback heuristic, not a clock measurement.
	bool external_clock = false;
	if (clock_rate > 0) {
		k_msleep(10);
		uint8_t raw_count[2];
		int probe_err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, ICM42688_FIFO_COUNTH, raw_count, sizeof(raw_count));
		if (probe_err) {
			return probe_err;
		}
		uint16_t count = (uint16_t)(raw_count[0] << 8 | raw_count[1]);
		if (count == 0) {
			LOG_WRN("External CLKIN not working, falling back to internal clock");
			state->clock_scale = 1;
			err |= set_clkin(false);
			invalidate_odr(state);
			err |= update_odr(state, accel_period_s, gyro_period_s, accel_actual_period_s, gyro_actual_period_s);
		} else {
			LOG_INF("External CLKIN verified: FIFO count=%d", count);
			external_clock = true;
		}
	}
	return err < 0 ? err : (external_clock ? SENSOR_IMU_CLOCK_EXTERNAL : 0);
}

static int shutdown(struct icm426xx_state *state)
{
	state->fifo_temp_valid = false;
	invalidate_odr(state);
	return ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_DEVICE_CONFIG, 0x01);
}

static uint8_t setup_wom(uint8_t wom_fs)
{
	uint8_t interrupts;
	int err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_STATUS, &interrupts);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_SOURCE0, 0);
	err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_CONFIG1, INT_ASYNC_RESET, 0);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_ACCEL_CONFIG0, (wom_fs << 5) | AODR_25Hz);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_PWR_MGMT0, aMode_LP);
	k_msleep(1); // OFF to LP forbids writes for 200 us, including the WUOSC update.
	err |= ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INTF_CONFIG1, ACCEL_LP_CLK_SEL, 0);
	if (err) {
		return 0xff;
	}

	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_REG_BANK_SEL, 4);
	if (!err) {
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_ACCEL_WOM_X_THR, 0x08);
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_ACCEL_WOM_Y_THR, 0x08);
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_ACCEL_WOM_Z_THR, 0x08);
		k_msleep(1);
	}
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_REG_BANK_SEL, 0);
	if (err) {
		return 0xff;
	}
	k_msleep(80); // Two accelerometer samples at 25 Hz before routing WOM.
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_INT_SOURCE1, 0x07);
	if (err) {
		return 0xff;
	}
	k_msleep(50);
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM42688_SMD_CONFIG, 0x01);
	return err ? 0xff : NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW;
}

/* Bind each context-free vtable to its own state and constant conversion factors. */
#define ICM426XX_DRIVER(chip, prefix, accel_range, gyro_range, wom_fs, fifo_inertial_bits) \
	static struct icm426xx_state chip##_state = { \
		.clock_scale = 1.0f, .fifo_multiplier_factor = FIFO_MULT_I2C, \
		.accel_mode = 0xff, .gyro_mode = 0xff, .accel_odr = 0xff, .gyro_odr = 0xff, \
	}; \
	int prefix##_init(float clk, float a, float g, float *actual_a, float *actual_g) \
	{ \
		return init(&chip##_state, fifo_inertial_bits, clk, a, g, actual_a, actual_g); \
	} \
	int prefix##_shutdown(void) { return shutdown(&chip##_state); } \
	void prefix##_update_fs(float a, float g, float *actual_a, float *actual_g) \
	{ \
		ARG_UNUSED(a); \
		ARG_UNUSED(g); \
		*actual_a = (accel_range); \
		*actual_g = (gyro_range); \
	} \
	int prefix##_update_odr(float a, float g, float *actual_a, float *actual_g) \
	{ \
		return update_odr(&chip##_state, a, g, actual_a, actual_g); \
	} \
	uint16_t prefix##_fifo_read(uint8_t *data, uint16_t capacity_bytes) \
	{ \
		return icm426xx_fifo_read(ICM42688_FIFO_COUNTH, ICM42688_FIFO_DATA, chip##_state.fifo_multiplier, \
			data, capacity_bytes, &chip##_state.fifo_temp, &chip##_state.fifo_temp_valid); \
	} \
	int prefix##_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3]) \
	{ \
		return icm_hires_decode(data + index * ICM_HIRES_PACKET_SIZE, \
			(accel_range) / 2147483648.0f, (gyro_range) / 2147483648.0f, a, g); \
	} \
	void prefix##_accel_read(float a[3]) \
	{ \
		icm426xx_vector_read(ICM42688_ACCEL_DATA_X1, (accel_range) / 32768.0f, a); \
	} \
	void prefix##_gyro_read(float g[3]) \
	{ \
		icm426xx_vector_read(ICM42688_GYRO_DATA_X1, (gyro_range) / 32768.0f, g); \
	} \
	float prefix##_temp_read(void) \
	{ \
		return icm426xx_temp_read(ICM42688_TEMP_DATA1, chip##_state.fifo_temp, chip##_state.fifo_temp_valid); \
	} \
	uint8_t prefix##_setup_DRDY(uint16_t threshold) \
	{ \
		return icm426xx_setup_DRDY(ICM42688_FIFO_CONFIG2, ICM42688_INT_SOURCE0, threshold); \
	} \
	uint8_t prefix##_setup_WOM(void) { return setup_wom(wom_fs); } \
	const sensor_imu_t sensor_imu_##chip = { \
		prefix##_init, prefix##_shutdown, prefix##_update_fs, prefix##_update_odr, \
		prefix##_fifo_read, prefix##_fifo_process, prefix##_accel_read, prefix##_gyro_read, \
		prefix##_temp_read, prefix##_setup_DRDY, prefix##_setup_WOM, imu_none_ext_setup, \
		false, \
	}

#if CONFIG_SENSOR_DRV_ICM42688
ICM426XX_DRIVER(icm42688, icm, 16.0f, 2000.0f, AFS_8G, false);
#endif
#if CONFIG_SENSOR_DRV_ICM42686
ICM426XX_DRIVER(icm42686, icm42686, 32.0f, 4000.0f, ICM42686_AFS_8G, true);
#endif
