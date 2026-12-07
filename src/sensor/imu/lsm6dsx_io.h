#ifndef LSM6DSX_IO_H
#define LSM6DSX_IO_H

#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>

#include "sensor/interface.h"
#include "sensor/sensor.h"

#define LSM6DSX_OUTX_L_G 0x22
#define LSM6DSX_OUTX_L_A 0x28

static inline void lsm6dsx_decode_vector(const uint8_t raw[6], float sensitivity, bool reverse, float out[3])
{
	for (int axis = 0; axis < 3; axis++) {
		unsigned offset = 2 * (reverse ? 2 - axis : axis);
		out[axis] = (int16_t)((uint16_t)raw[offset + 1] << 8 | raw[offset]) * sensitivity;
	}
}

static inline void lsm6dsx_read_vector(uint8_t reg, float sensitivity, bool reverse, float out[3])
{
	uint8_t raw[6];
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, reg, raw, sizeof(raw))) {
		memset(out, 0, 3 * sizeof(*out));
		return;
	}
	lsm6dsx_decode_vector(raw, sensitivity, reverse, out);
}

static inline float lsm6dsx_temp_read(void)
{
	uint8_t raw[2];
	const uint8_t out_temp_l = 0x20;
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, out_temp_l, raw, sizeof(raw))) {
		return NAN;
	}
	return (int16_t)((uint16_t)raw[1] << 8 | raw[0]) / 256.0f + 25.0f;
}

static inline int lsm6dsx_reset(void)
{
	const uint8_t func_cfg_access = 0x01;
	const uint8_t ctrl3 = 0x12;
	/* CTRL3 is only safe to access once the main register page is selected. */
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, func_cfg_access, 0x00);
	if (!err) {
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ctrl3, 0x01);
	}
	k_msleep(2);
	return err;
}

/* DSO and DSV use the same uncompressed vector tags and 7-byte layout.
 * Return SENSOR_FIFO_ACCEL / SENSOR_FIFO_GYRO for valid inertial samples,
 * 0 for benign non-inertial/empty tags, and -1 for unknown tags. */
static inline int lsm6dsx_decode_tagged_fifo(const uint8_t packet[7], float accel_sensitivity,
	float gyro_sensitivity, bool reverse_accel, float a[3], float g[3])
{
	switch (packet[0] >> 3) {
	case 0x01: // Gyroscope
		lsm6dsx_decode_vector(packet + 1, gyro_sensitivity, false, g);
		return SENSOR_FIFO_GYRO;
	case 0x02: // Accelerometer
		lsm6dsx_decode_vector(packet + 1, accel_sensitivity, reverse_accel, a);
		return SENSOR_FIFO_ACCEL;
	case 0x00: // Empty
	case 0x03: // Temperature
	case 0x04: // Timestamp
	case 0x05: // Configuration change
	case 0x0e: // Sensor hub slaves 0–3
	case 0x0f:
	case 0x10:
	case 0x11:
	case 0x19: // Sensor hub NACK
		return 0;
	default:
		return -1;
	}
}

static inline bool lsm6dsx_setup_drdy(uint16_t threshold, uint8_t accel_odr, uint8_t gyro_odr)
{
	const uint8_t counter_bdr_reg1 = 0x0b;
	const uint8_t int1_ctrl = 0x0d;
	if (!accel_odr && !gyro_odr) {
		ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, int1_ctrl, 0);
		return false;
	}

	/* Keep the shared 10-bit threshold; DSO also supports an 11th bit. */
	uint8_t buf[] = {((threshold >> 8) & 0x03) | (gyro_odr > accel_odr ? 0x20 : 0), threshold & 0xff};
	ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, counter_bdr_reg1, buf, sizeof(buf));
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, int1_ctrl, 0x40);
	return true;
}

#endif
