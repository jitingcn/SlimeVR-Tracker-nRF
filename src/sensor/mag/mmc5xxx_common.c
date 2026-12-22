/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/logging/log.h>

#include "mmc5xxx_common.h"
#include "sensor/sensor.h"

LOG_MODULE_REGISTER(mmc5xxx, LOG_LEVEL_INF);

static int mmc5xxx_pulse(const struct mmc5xxx_desc *d, uint8_t cmd)
{
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_ctrl0, cmd);
	if (err) {
		return err;
	}
	k_busy_wait(d->sr_wait_us);
	return 0;
}

int mmc5xxx_init(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float period_s, float *actual_period_s)
{
	int err = mmc5xxx_pulse(d, d->ctrl0_set);
	if (err) {
		return err;
	}

	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_ctrl0, d->ctrl0_auto_sr);
	if (err) {
		return err;
	}

	st->last_state = 0xffff;
	st->last_continuous_period_s = 0;
	st->last_offset_temperature_raw = 0xff;
	st->oneshot_trigger_ms = 0;
	st->oneshot_pending = false;
	st->oneshot_failed = false;
	st->auto_set_reset = true;
	return d->update_odr(period_s, actual_period_s);
}

void mmc5xxx_shutdown(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d)
{
	st->last_state = 0xffff;
	st->oneshot_trigger_ms = 0;
	st->oneshot_pending = false;
	st->oneshot_failed = false;
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_ctrl1, d->ctrl1_sw_reset);
}

void mmc5xxx_odr_commit(
	struct mmc5xxx_state *st, uint16_t state, bool continuous, float period_s, float *actual_period_s
)
{
	st->last_state = state;
	st->oneshot_trigger_ms = 0;
	st->oneshot_pending = false;
	st->oneshot_failed = false;
	mag_frame_reset(&st->frame_filter, continuous ? period_s : 0.0f);
	if (period_s == 0 || (period_s > 0 && period_s < INFINITY)) {
		st->last_continuous_period_s = period_s;
	}
	*actual_period_s = period_s;
}

void mmc5xxx_mag_oneshot(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d)
{
	/* Reapply rate configuration after this full-byte command. */
	st->last_state = 0xffff;
	int err = ssi_reg_write_byte(
		SENSOR_INTERFACE_DEV_MAG,
		d->reg_ctrl0,
		(st->auto_set_reset ? d->ctrl0_auto_sr : 0) | d->ctrl0_take_m
	);
	st->oneshot_failed = err != 0;
	st->oneshot_pending = true;
	st->oneshot_trigger_ms = k_uptime_get();
}

bool mmc5xxx_mag_read(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float m[3])
{
	bool was_oneshot = st->oneshot_pending;
	if (st->oneshot_pending) {
		if (st->oneshot_failed) {
			st->oneshot_pending = false;
			st->oneshot_failed = false;
			return false;
		}

		uint8_t status = 0;
		int64_t deadline_ms = st->oneshot_trigger_ms + d->oneshot_timeout_ms;
		while (!(status & d->status_meas_m_done)) {
			int err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_status, &status);
			if (err) {
				st->oneshot_pending = false;
				return false;
			}
			if (status & d->status_meas_m_done) {
				break;
			}
			if (k_uptime_get() >= deadline_ms) {
				LOG_ERR("Read timeout");
				st->oneshot_pending = false;
				return false;
			}
			k_usleep(100);
		}
		st->oneshot_pending = false;
	} else if (st->last_state == 0xffff || (st->last_state & 0xff) == d->odr_off_code) {
		return false;
	}

	uint8_t rawData[9];
	int err = was_oneshot
				? ssi_burst_read(SENSOR_INTERFACE_DEV_MAG, d->reg_xout0, rawData, d->raw_len)
				: ssi_burst_read_frame(SENSOR_INTERFACE_DEV_MAG, d->reg_xout0, 0, 1, rawData, d->raw_len);
	if (err) {
		return false;
	}
	/* Continuous output has no data-ready bit; the read schedule can repeat a sample. */
	if (!was_oneshot && !mag_frame_is_new(&st->frame_filter, rawData, d->raw_len)) {
		return false;
	}
	d->mag_process(rawData, m);
	return true;
}

float mmc5xxx_temp_read(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float bias[3])
{
	uint8_t rawTemp;
	int err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_tout, &rawTemp);
	if (err) {
		return NAN;
	}
	/* Unsigned format: -75..125 C at ~0.8 C/LSB (0x00 = -75 C). */
	float temp = (float)rawTemp * 0.8f - 75.0f;

	/* Using SET and RESET to remove bridge offset; gated by configured rate (<50 Hz). */
	if (st->last_offset_temperature_raw != rawTemp && st->last_continuous_period_s > 1.0f / 50) {
		float set_sample[3], reset_sample[3];
		float new_bias[3];
		float actual_period_s;
		float restore_period_s = st->last_continuous_period_s;

		err = d->update_odr(INFINITY, &actual_period_s);
		st->auto_set_reset = false;
		if (!err) {
			err = mmc5xxx_pulse(d, d->ctrl0_reset);
		}
		if (!err) {
			d->mag_oneshot();
			err = d->mag_read(reset_sample) ? 0 : -EIO;
		}
		if (!err) {
			err = mmc5xxx_pulse(d, d->ctrl0_set);
		}
		if (!err) {
			d->mag_oneshot();
			err = d->mag_read(set_sample) ? 0 : -EIO;
		}
		if (!err) {
			for (int i = 0; i < 3; i++) {
				new_bias[i] = (set_sample[i] + reset_sample[i]) / 2;
			}
		}

		st->auto_set_reset = true;
		int restore_err = d->update_odr(restore_period_s, &actual_period_s);
		if (err || restore_err) {
			return NAN;
		}
		memcpy(bias, new_bias, sizeof(new_bias));
		st->last_offset_temperature_raw = rawTemp;
	}

	/* Enable auto SET/RESET and trigger the next temperature measurement. */
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, d->reg_ctrl0, d->ctrl0_auto_sr | d->ctrl0_take_t);
	if (err) {
		return NAN;
	}
	return temp;
}
