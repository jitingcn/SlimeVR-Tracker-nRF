#include <math.h>

#include "MMC5603NJ.h"
#include "mmc5xxx_common.h"

static const float sensitivity = (1.0f / 16384.0f); // mag sensitivity if using 20 bit data (16384 Counts/G)
static const float offset = 524288.0f;              // mag range unsigned to signed

static struct mmc5xxx_state mmc5603_state = MMC5XXX_STATE_INIT;

static const struct mmc5xxx_desc mmc5603_desc = {
	.update_odr = mmc5603_update_odr,
	.mag_oneshot = mmc5603_mag_oneshot,
	.mag_read = mmc5603_mag_read,
	.mag_process = mmc5603_mag_process,
	.reg_xout0 = MMC5603NJ_XOUT_0,
	.reg_tout = MMC5603NJ_TOUT,
	.reg_status = MMC5603NJ_STATUS,
	.reg_ctrl0 = MMC5603NJ_CONTROL_0,
	.reg_ctrl1 = MMC5603NJ_CONTROL_1,
	.ctrl0_auto_sr = MCTRL0_AUTO_SR_EN,
	.ctrl0_take_m = MCTRL0_TAKE_MEAS_M,
	.ctrl0_take_t = MCTRL0_TAKE_MEAS_T,
	.ctrl0_set = MCTRL0_DO_SET,
	.ctrl0_reset = MCTRL0_DO_RESET,
	.ctrl1_sw_reset = MCTRL1_SW_RESET,
	.status_meas_m_done = MSTAT_MEAS_M_DONE,
	.odr_off_code = 0,
	.raw_len = 9,
	.oneshot_timeout_ms = 4,
	.sr_wait_us = 1000, // Rev. B, p. 15: t_SR >= 1 ms; SET/RESET pulse is 375 ns
};

int mmc5603_init(float period_s, float *actual_period_s)
{
	return mmc5xxx_init(&mmc5603_state, &mmc5603_desc, period_s, actual_period_s);
}

void mmc5603_shutdown(void)
{
	mmc5xxx_shutdown(&mmc5603_state, &mmc5603_desc);
}

int mmc5603_update_odr(float period_s, float *actual_period_s)
{
	int requested_odr_hz; // Raise fractional Hz to the next integer ODR.
	uint8_t odr_code;
	uint8_t bandwidth_code;
	uint8_t high_power_bit = 0;
	uint8_t set_interval_code = MSET_2000; // longest periodic SET interval: 2000 samples

	if (period_s <= 0 || period_s == INFINITY) { // off interpreted as oneshot
		requested_odr_hz = 0;
	} else if (period_s < 1.0f / 1000) {
		requested_odr_hz = 1000;
	} else {
		requested_odr_hz = (int)ceilf(1 / period_s - 0.001f);
	}

	// The ODR register takes any integer rate in 1..255 Hz. Each bandwidth
	// is kept at or below about half active time.
	if (requested_odr_hz > 255) { // 1000Hz*1.2ms/1000ms = 120% active, hpower required
		odr_code = 255;
		bandwidth_code = MBW_1_2ms;
		high_power_bit = MCTRL2_HPOWER;
		period_s = 1.0f / 1000;
	} else if (requested_odr_hz > 0) {
		odr_code = requested_odr_hz;
		if (requested_odr_hz > 150) { // 255Hz*2ms/1000ms = 51% active
			bandwidth_code = MBW_2_0ms;
		} else if (requested_odr_hz > 75) { // 150Hz*3.5ms/1000ms = 52% active
			bandwidth_code = MBW_3_5ms;
		} else { // 75Hz*6.6ms/1000ms = 50% active, 1.5mG RMS noise
			bandwidth_code = MBW_6_6ms;
		}
		period_s = 1.0f / odr_code;
	} else { // oneshot uses the fastest measurement time
		odr_code = 0;
		bandwidth_code = MBW_1_2ms;
		period_s = INFINITY;
	}

	uint16_t state = odr_code | ((uint16_t)bandwidth_code << 8) | ((high_power_bit != 0) ? (1U << 10) : 0);
	if (mmc5603_state.last_state == state) {
		*actual_period_s = period_s;
		return 0; /* already configured — success for err|= callers */
	}

	// Set bandwidth, then ODR -> Cmm_freq_en -> Cmm_en (Rev. B, p. 13).
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, MMC5603NJ_CONTROL_1, bandwidth_code);
	if (err) {
		goto error;
	}
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, MMC5603NJ_ODR, odr_code);
	if (err) {
		goto error;
	}
	err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_MAG,
		MMC5603NJ_CONTROL_0,
		MCTRL0_AUTO_SR_EN | (odr_code ? MCTRL0_CMM_FREQ_EN : 0)
	);
	if (err) {
		goto error;
	}
	err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_MAG,
		MMC5603NJ_CONTROL_2,
		high_power_bit | (odr_code ? (MCTRL2_CMM_EN | MCTRL2_EN_PRD_SET | set_interval_code) : 0)
	);
	if (err) {
		goto error;
	}

	mmc5xxx_odr_commit(&mmc5603_state, state, odr_code != 0, period_s, actual_period_s);
	return 0;

error:
	mmc5603_state.last_state = 0xffff;
	return err;
}

void mmc5603_mag_oneshot(void)
{
	mmc5xxx_mag_oneshot(&mmc5603_state, &mmc5603_desc);
}

bool mmc5603_mag_read(float m[3])
{
	return mmc5xxx_mag_read(&mmc5603_state, &mmc5603_desc, m);
}

float mmc5603_temp_read(float bias[3])
{
	return mmc5xxx_temp_read(&mmc5603_state, &mmc5603_desc, bias);
}

void mmc5603_mag_process(uint8_t *raw_m, float m[3])
{
	uint32_t rawMag[3];
	rawMag[0] = (uint32_t)(raw_m[0] << 12 | raw_m[1] << 4 | (raw_m[6] & 0xF0) >> 4);
	rawMag[1] = (uint32_t)(raw_m[2] << 12 | raw_m[3] << 4 | (raw_m[7] & 0xF0) >> 4);
	rawMag[2] = (uint32_t)(raw_m[4] << 12 | raw_m[5] << 4 | (raw_m[8] & 0xF0) >> 4);
	for (int i = 0; i < 3; i++) {
		m[i] = ((float)rawMag[i] - offset) * sensitivity;
	}
}

const sensor_mag_t sensor_mag_mmc5603nj = {
	*mmc5603_init,
	*mmc5603_shutdown,

	*mmc5603_update_odr,

	*mmc5603_mag_oneshot,
	*mmc5603_mag_read,
	*mmc5603_temp_read,

	*mmc5603_mag_process,
	6,
	9, // if only reading 6 bytes, the data will be lower precision
	.cached_poll_safe = true,
};
