/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#ifndef SLIMENRF_MMC5XXX_COMMON_H
#define SLIMENRF_MMC5XXX_COMMON_H

#include <stdbool.h>
#include <stdint.h>

#include "mag_frame.h"

struct mmc5xxx_desc {
	int (*update_odr)(float period_s, float *actual_period_s);
	void (*mag_oneshot)(void);
	bool (*mag_read)(float m[3]);
	void (*mag_process)(uint8_t *raw_m, float m[3]);
	uint8_t reg_xout0;
	uint8_t reg_tout;
	uint8_t reg_status;
	uint8_t reg_ctrl0;
	uint8_t reg_ctrl1;
	uint8_t ctrl0_auto_sr;
	uint8_t ctrl0_take_m;
	uint8_t ctrl0_take_t;
	uint8_t ctrl0_set;
	uint8_t ctrl0_reset;
	uint8_t ctrl1_sw_reset;
	uint8_t status_meas_m_done;
	uint8_t odr_off_code;
	uint8_t raw_len;
	uint8_t oneshot_timeout_ms;
	uint16_t sr_wait_us;
};

struct mmc5xxx_state {
	int64_t oneshot_trigger_ms;
	struct mag_frame_filter frame_filter;
	float last_continuous_period_s;
	uint16_t last_state;
	uint8_t last_offset_temperature_raw;
	bool oneshot_pending;
	bool oneshot_failed;
	bool auto_set_reset;
};

#define MMC5XXX_STATE_INIT                                                                                             \
	{                                                                                                                  \
		.last_state = 0xffff,                                                                                          \
		.last_offset_temperature_raw = 0xff,                                                                           \
		.auto_set_reset = true,                                                                                        \
	}

int mmc5xxx_init(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float period_s, float *actual_period_s);
void mmc5xxx_shutdown(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d);
void mmc5xxx_odr_commit(
	struct mmc5xxx_state *st, uint16_t state, bool continuous, float period_s, float *actual_period_s
);
void mmc5xxx_mag_oneshot(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d);
bool mmc5xxx_mag_read(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float m[3]);
float mmc5xxx_temp_read(struct mmc5xxx_state *st, const struct mmc5xxx_desc *d, float bias[3]);

#endif /* SLIMENRF_MMC5XXX_COMMON_H */
