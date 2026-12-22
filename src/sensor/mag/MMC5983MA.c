/* 09/23/2017 Copyright Tlera Corporation

	Created by Kris Winer

  The MMC5983MA is a low power magnetometer, here used as 3 DoF in a 9 DoF absolute orientation solution.

  Library may be used freely and without limit with attribution.

*/
#include <math.h>

#include "MMC5983MA.h"
#include "mmc5xxx_common.h"

static const float sensitivity = (1.0f / 16384.0f); // mag sensitivity if using 18 bit data (16384 Counts/G)
static const float offset = 131072.0f;              // mag range unsigned to signed

static struct mmc5xxx_state mmc5983_state = MMC5XXX_STATE_INIT;

static const struct mmc5xxx_desc mmc5983_desc = {
	.update_odr = mmc_update_odr,
	.mag_oneshot = mmc_mag_oneshot,
	.mag_read = mmc_mag_read,
	.mag_process = mmc_mag_process,
	.reg_xout0 = MMC5983MA_XOUT_0,
	.reg_tout = MMC5983MA_TOUT,
	.reg_status = MMC5983MA_STATUS,
	.reg_ctrl0 = MMC5983MA_CONTROL_0,
	.reg_ctrl1 = MMC5983MA_CONTROL_1,
	.ctrl0_auto_sr = MMC5983MA_CTRL0_AUTO_SR_EN,
	.ctrl0_take_m = MMC5983MA_CTRL0_TAKE_MEAS_M,
	.ctrl0_take_t = MMC5983MA_CTRL0_TAKE_MEAS_T,
	.ctrl0_set = MMC5983MA_CTRL0_SET,
	.ctrl0_reset = MMC5983MA_CTRL0_RESET,
	.ctrl1_sw_reset = MMC5983MA_CTRL1_SW_RESET,
	.status_meas_m_done = MMC5983MA_STATUS_MEAS_M_DONE,
	.odr_off_code = MODR_ONESHOT,
	.raw_len = 7,
	.oneshot_timeout_ms = 2,
	.sr_wait_us = 1, // Rev. A, Internal Control 0: SET/RESET self-clears after 500 ns pulse
};

int mmc_init(float period_s, float *actual_period_s)
{
	return mmc5xxx_init(&mmc5983_state, &mmc5983_desc, period_s, actual_period_s);
}

void mmc_shutdown(void)
{
	mmc5xxx_shutdown(&mmc5983_state, &mmc5983_desc);
}

int mmc_update_odr(float period_s, float *actual_period_s)
{
	int requested_odr_hz; // Truncate fractional Hz before selecting a supported rate.
	uint8_t odr_code;
	uint8_t bandwidth_code;
	uint8_t set_interval_code = MSET_2000;       // longest periodic SET interval: 2000 samples
	if (period_s <= 0 || period_s == INFINITY) { // off interpreted as oneshot
		requested_odr_hz = 0;
	} else {
		requested_odr_hz = 1 / period_s;
	}

	if (requested_odr_hz > 200) { // 1000Hz*0.5ms/1000ms = 50% active
		odr_code = MODR_1000Hz;
		bandwidth_code = MBW_800Hz; // Max MBW_800Hz
		period_s = 1.0f / 1000;
	} else if (requested_odr_hz > 100) { // 200Hz*0.5ms/1000ms = 10% active
		odr_code = MODR_200Hz;
		bandwidth_code = MBW_800Hz; // Existing BW=11 choice; Rev. A lists BW=01 for 200 Hz.
		period_s = 1.0f / 200;
	} else if (requested_odr_hz > 50) { // 100Hz*2ms/1000ms = 20% active
		odr_code = MODR_100Hz;
		bandwidth_code = MBW_400Hz; // 0.8mG
		period_s = 1.0f / 100;
	} else if (requested_odr_hz > 20) { // 50Hz*4ms/1000ms = 20% active
		odr_code = MODR_50Hz;
		bandwidth_code = MBW_200Hz; // 0.6mG
		period_s = 1.0f / 50;
	} else if (requested_odr_hz > 10) { // 20Hz*8ms/1000ms = 16% active
		odr_code = MODR_20Hz;
		bandwidth_code = MBW_100Hz; // 0.4mG
		period_s = 1.0f / 20;
	} else if (requested_odr_hz > 1) { // 10Hz*8ms/1000ms = 8% active
		odr_code = MODR_10Hz;
		bandwidth_code = MBW_100Hz;
		period_s = 1.0f / 10;
	} else if (requested_odr_hz > 0) { // 1Hz*8ms/1000ms = 0.8% active
		odr_code = MODR_1Hz;
		bandwidth_code = MBW_100Hz;
		period_s = 1.0f / 1;
	} else {
		odr_code = MODR_ONESHOT;
		bandwidth_code = MBW_800Hz;
		period_s = INFINITY;
	}

	uint16_t state = odr_code | ((uint16_t)bandwidth_code << 8);
	if (mmc5983_state.last_state == state) {
		*actual_period_s = period_s;
		return 0; /* already configured — success for err|= callers */
	}

	// Configure bandwidth before enabling the selected continuous rate.
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, MMC5983MA_CONTROL_1, bandwidth_code);
	if (err) {
		goto error;
	}
	err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_MAG,
		MMC5983MA_CONTROL_2,
		MMC5983MA_CTRL2_EN_PRD_SET | (set_interval_code << 4) | (odr_code ? MMC5983MA_CTRL2_CMM_EN : 0) | odr_code
	);
	if (err) {
		goto error;
	}

	mmc5xxx_odr_commit(&mmc5983_state, state, odr_code != MODR_ONESHOT, period_s, actual_period_s);
	return 0;

error:
	mmc5983_state.last_state = 0xffff;
	return err;
}

void mmc_mag_oneshot(void)
{
	mmc5xxx_mag_oneshot(&mmc5983_state, &mmc5983_desc);
}

bool mmc_mag_read(float m[3])
{
	return mmc5xxx_mag_read(&mmc5983_state, &mmc5983_desc, m);
}

float mmc_temp_read(float bias[3])
{
	return mmc5xxx_temp_read(&mmc5983_state, &mmc5983_desc, bias);
}

void mmc_mag_process(uint8_t *raw_m, float m[3])
{
	uint32_t rawMag[3];
	rawMag[0] = (uint32_t)(raw_m[0] << 10 | raw_m[1] << 2 | (raw_m[6] & 0xC0) >> 6);
	rawMag[1] = (uint32_t)(raw_m[2] << 10 | raw_m[3] << 2 | (raw_m[6] & 0x30) >> 4);
	rawMag[2] = (uint32_t)(raw_m[4] << 10 | raw_m[5] << 2 | (raw_m[6] & 0x0C) >> 2);
	for (int i = 0; i < 3; i++) {
		m[i] = ((float)rawMag[i] - offset) * sensitivity;
	}
}

const sensor_mag_t sensor_mag_mmc5983ma = {
	*mmc_init,
	*mmc_shutdown,

	*mmc_update_odr,

	*mmc_mag_oneshot,
	*mmc_mag_read,
	*mmc_temp_read,

	*mmc_mag_process,
	6,
	7, // if only reading 6 bytes, the data will be lower precision
	.cached_poll_safe = false,
};
