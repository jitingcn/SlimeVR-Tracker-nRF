/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#include "ICM45686_internal.h"

#if CONFIG_SENSOR_USE_MAGNETOMETER

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sensor/sensor_none.h"

LOG_MODULE_REGISTER(ICM45686_i2cm, LOG_LEVEL_INF);

// Host-triggered, one-read-ahead I2CM state, not autonomous sensor-hub sampling.
// A matching request validates completion, reads I2CM_RD_DATA, then starts the
// next GO. External data is not enabled in FIFO_CONFIG3 or decoded by FIFO APIs.
static int64_t ext_read_ahead_deadline_ms = 0;
static uint8_t ext_read_ahead_addr = 0;
static uint8_t ext_read_ahead_reg = 0;
static uint8_t ext_read_ahead_len = 0;
static bool ext_read_ahead_active = false;
static bool ext_scanning_mode = true;
static bool ext_prefetch_enabled = true;

// A 15-byte read is about 0.4 ms at 400 kHz; poll BUSY instead of a nominal delay.
#define ICM45686_I2CM_POLL_US 50
#define ICM45686_I2CM_TIMEOUT_MS 10
#define ICM45686_I2CM_MAX_READ 15

void icm45_ext_set_scanning_mode(bool scanning)
{
	ext_scanning_mode = scanning;
}

/** Capture the terminal STATUS once: DONE is cleared by a STATUS read. */
static int icm45_i2cm_wait_done(uint8_t *status, enum ssi_reporting reporting)
{
	int64_t deadline = k_uptime_get() + ICM45686_I2CM_TIMEOUT_MS;
	for (;;) {
		int err = icm45_bank_read_byte(ICM45686_IPREG_TOP1, ICM45686_I2CM_STATUS, status, reporting);
		if (err) {
			return err;
		}
		if (!(*status & ICM45686_BIT_I2CM_STATUS_BUSY)) {
			return 0;
		}
		if (k_uptime_get() >= deadline) {
			if (reporting == SSI_REPORT) {
				LOG_ERR("I2CM busy timeout");
			}
			return -ETIMEDOUT;
		}
		k_usleep(ICM45686_I2CM_POLL_US);
	}
}

/** Validate captured terminal STATUS flags (excluding EXT_DEV_STATUS). */
static int icm45_i2cm_validate_status(uint8_t status)
{
	if (status & ICM45686_BIT_I2CM_STATUS_TIMEOUT_ERR) {
		return -ETIMEDOUT;
	}
	if (!(status & ICM45686_BIT_I2CM_STATUS_DONE)
		|| (status
			& (ICM45686_BIT_I2CM_STATUS_SDA_ERR | ICM45686_BIT_I2CM_STATUS_SCL_ERR
			   | ICM45686_BIT_I2CM_STATUS_SRST_ERR))) {
		return -EIO;
	}
	return 0;
}

/** Validate a captured terminal STATUS without re-reading its read-clear bits. */
static int icm45_i2cm_validate(uint8_t status)
{
	int err = icm45_i2cm_validate_status(status);
	if (err) {
		return err;
	}

	uint8_t dev_status;
	err = icm45_bank_read_byte(ICM45686_IPREG_TOP1, ICM45686_I2CM_EXT_DEV_STATUS, &dev_status, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	return (dev_status & 0x01) ? -ENXIO : 0;
}

static int icm45_i2cm_complete(void)
{
	uint8_t status;
	int err = icm45_i2cm_wait_done(&status, SSI_UNREPORTED);
	return err ? err : icm45_i2cm_validate(status);
}

static int icm45_i2cm_complete_status(void)
{
	uint8_t status;
	int err = icm45_i2cm_wait_done(&status, SSI_UNREPORTED);
	return err ? err : icm45_i2cm_validate_status(status);
}

/** Poll a pending acquisition once; terminal status wins over the deadline. */
static int icm45_i2cm_poll_complete_status(int64_t deadline, bool *pending)
{
	*pending = false;
	uint8_t status;
	int err = icm45_bank_read_byte(ICM45686_IPREG_TOP1, ICM45686_I2CM_STATUS, &status, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	if (status & ICM45686_BIT_I2CM_STATUS_BUSY) {
		if (k_uptime_get() >= deadline) {
			return -ETIMEDOUT;
		}
		*pending = true;
		return 0;
	}
	return icm45_i2cm_validate_status(status);
}

/** Drain even an uncertain GO before changing its command; discarded data is never reused. */
int icm45_ext_drain_read_ahead(enum ssi_reporting reporting)
{
	ext_read_ahead_active = false;
	uint8_t status;
	return icm45_i2cm_wait_done(&status, reporting);
}

static int icm45_ext_set_prefetch(bool enabled)
{
	int err = icm45_ext_drain_read_ahead(SSI_UNREPORTED);
	if (!err) {
		ext_prefetch_enabled = enabled;
	}
	return err;
}

static int icm45_i2cm_go(void)
{
	return icm45_bank_write_byte(
		ICM45686_IPREG_TOP1,
		ICM45686_I2CM_CONTROL,
		ICM45686_I2CM_CONTROL_RESTART_EN | ICM45686_I2CM_CONTROL_GO,
		SSI_UNREPORTED
	);
}

static int icm45_i2cm_configure_read(uint8_t addr, uint8_t reg, uint8_t len)
{
	uint8_t dev_profile[2] = {reg, addr};
	int err = icm45_bank_write(ICM45686_IPREG_TOP1, ICM45686_DEV_PROFILE_0, dev_profile, 2, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	return icm45_bank_write_byte(
		ICM45686_IPREG_TOP1,
		ICM45686_I2CM_COMMAND_0,
		ICM45686_I2CM_CMD_ENDFLAG | ICM45686_I2CM_CMD_RW_READ_REG | len,
		SSI_UNREPORTED
	);
}

static int icm45_ext_arm_read_ahead(uint8_t addr, uint8_t reg, uint8_t len)
{
	// GO may reach the device even when its transport reports failure.
	ext_read_ahead_active = false;
	int64_t deadline = k_uptime_get() + ICM45686_I2CM_TIMEOUT_MS;
	int err = icm45_i2cm_go();
	if (err) {
		return err;
	}
	ext_read_ahead_addr = addr;
	ext_read_ahead_reg = reg;
	ext_read_ahead_len = len;
	ext_read_ahead_deadline_ms = deadline;
	ext_read_ahead_active = true;
	return 0;
}

int icm45_ext_write(const uint8_t addr, const uint8_t *buf, uint32_t num_bytes)
{
	if (num_bytes == 0 || num_bytes > 6 || buf == NULL) {
		return -EINVAL;
	}

	int err = icm45_ext_drain_read_ahead(SSI_UNREPORTED);
	if (err) {
		return err;
	}

	uint8_t dev_profile[2] = {0x00, addr};
	err = icm45_bank_write(ICM45686_IPREG_TOP1, ICM45686_DEV_PROFILE_0, dev_profile, 2, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	err = icm45_bank_write(ICM45686_IPREG_TOP1, ICM45686_I2CM_WR_DATA_0, buf, num_bytes, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	err = icm45_bank_write_byte(
		ICM45686_IPREG_TOP1,
		ICM45686_I2CM_COMMAND_0,
		ICM45686_I2CM_CMD_ENDFLAG | ICM45686_I2CM_CMD_RW_WRITE | num_bytes,
		SSI_UNREPORTED
	);
	if (err) {
		return err;
	}
	err = icm45_i2cm_go();
	if (err) {
		return err;
	}
	err = icm45_i2cm_complete();
	if (err) {
		return err; // Never replay a write whose side effects may already have happened.
	}

	return 0;
}

/* Periodic frames poll the previous GO without waiting; ordinary register
 * reads always acquire synchronously, even for an identical profile. */
static int icm45_ext_read(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf, bool periodic)
{
	bool had_read_ahead = ext_prefetch_enabled && ext_read_ahead_active;
	uint8_t saved_addr = ext_read_ahead_addr;
	uint8_t saved_reg = ext_read_ahead_reg;
	uint8_t saved_len = ext_read_ahead_len;
	bool same_profile = had_read_ahead && addr == saved_addr && reg == saved_reg && len == saved_len;
	bool asynchronous = periodic && !ext_scanning_mode && ext_prefetch_enabled;
	bool matching = asynchronous && same_profile;

	// Revoke ownership before any fallible I/O, including terminal status.
	ext_read_ahead_active = false;
	int err;
	if (matching) {
		bool pending;
		err = icm45_i2cm_poll_complete_status(ext_read_ahead_deadline_ms, &pending);
		if (err) {
			return err;
		}
		if (pending) {
			ext_read_ahead_active = true;
			return -EAGAIN;
		}
	} else {
		// Also drains a GO whose transport failed and may have reached hardware.
		err = icm45_ext_drain_read_ahead(SSI_UNREPORTED);
		if (err) {
			return err;
		}
		if (!same_profile) {
			err = icm45_i2cm_configure_read(addr, reg, len);
			if (err) {
				return err;
			}
		}
		if (asynchronous) {
			err = icm45_ext_arm_read_ahead(addr, reg, len);
			return err ? err : -EAGAIN;
		}
		err = icm45_i2cm_go();
		if (err) {
			return err;
		}
		err = icm45_i2cm_complete_status();
		if (err) {
			return err;
		}
	}

	_Static_assert(ICM45686_I2CM_EXT_DEV_STATUS + 1 == ICM45686_I2CM_RD_DATA_0,
		"EXT_DEV_STATUS must precede RD_DATA_0");
	uint8_t tmp[1 + ICM45686_I2CM_MAX_READ];
	err = icm45_bank_read(ICM45686_IPREG_TOP1, ICM45686_I2CM_EXT_DEV_STATUS, tmp, 1U + len, SSI_UNREPORTED);
	if (err) {
		return err;
	}
	if (tmp[0] & 0x01) {
		return -ENXIO;
	}
	memcpy(buf, tmp + 1, len);
	if (asynchronous) {
		return icm45_ext_arm_read_ahead(addr, reg, len);
	}
	if (ext_scanning_mode || !ext_prefetch_enabled || !had_read_ahead) {
		return 0;
	}

	// Incidental reads may restore only the periodic acquisition active on entry.
	if (!same_profile) {
		err = icm45_i2cm_configure_read(saved_addr, saved_reg, saved_len);
		if (err) {
			return err;
		}
	}
	return icm45_ext_arm_read_ahead(saved_addr, saved_reg, saved_len);
}

int icm45_ext_write_read(const uint8_t addr, const void *write_buf, size_t num_write, void *read_buf, size_t num_read)
{
	if (num_write != 1 || num_read < 1 || num_read > ICM45686_I2CM_MAX_READ || write_buf == NULL || read_buf == NULL) {
		return -EINVAL;
	}
	return icm45_ext_read(addr, ((const uint8_t *)write_buf)[0], num_read, read_buf, false);
}

static int icm45_ext_read_frame(
	const uint8_t addr, uint8_t reg, uint8_t dummy_bytes, uint8_t word_bytes, uint8_t *buf, uint8_t num_bytes
)
{
	if (!buf || num_bytes == 0 || word_bytes == 0) {
		return -EINVAL;
	}
	// Larger shapes use SSI's existing whole-word segmented synchronous path.
	if (dummy_bytes >= ICM45686_I2CM_MAX_READ || word_bytes > ICM45686_I2CM_MAX_READ - dummy_bytes
		|| num_bytes > ICM45686_I2CM_MAX_READ - dummy_bytes) {
		return -E2BIG;
	}
	if (dummy_bytes == 0) {
		return icm45_ext_read(addr, reg, num_bytes, buf, true);
	}

	uint8_t raw[ICM45686_I2CM_MAX_READ];
	int err = icm45_ext_read(addr, reg, dummy_bytes + num_bytes, raw, true);
	if (!err) {
		memcpy(buf, raw + dummy_bytes, num_bytes);
	}
	return err;
}

const sensor_ext_ssi_t sensor_ext_icm45686 = {
	.ext_write = icm45_ext_write,
	.ext_write_read = icm45_ext_write_read,
	.ext_burst = ICM45686_I2CM_MAX_READ,
	.ext_set_prefetch = icm45_ext_set_prefetch,
	.ext_read_frame = icm45_ext_read_frame,
};

int icm45_ext_setup(enum sensor_ext_mode mode)
{
	int err = icm45_ext_drain_read_ahead(SSI_REPORT);
	if (err) {
		return err;
	}

	if (mode == SENSOR_EXT_MODE_OFF || mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH) {
		err = ssi_reg_write_byte(
			SENSOR_INTERFACE_DEV_IMU,
			ICM45686_IOC_PAD_SCENARIO_AUX_OVRD,
			mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH ? 0x18 : 0x00
		);
		return err;
	}

	if (mode != SENSOR_EXT_MODE_I2CM_PROXY) {
		return -EINVAL;
	}

	// Select the gyro oscillator below. If gyro is off after WOM/shutdown,
	// use standby during discovery; retain the existing 1 ms startup delay.
	uint8_t pwr = 0;
	err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, ICM45686_PWR_MGMT0, &pwr);
	if (err) {
		return err;
	}
	uint8_t gyro_mode = (pwr >> 2) & 0x03;
	if (gyro_mode == GYRO_MODE_OFF) {
		pwr = (pwr & ~(0x03 << 2)) | (GYRO_MODE_STANDBY << 2);
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM45686_PWR_MGMT0, pwr);
		icm45_invalidate_power_mode_cache();
		if (err) {
			return err;
		}
		k_msleep(1);
	}

	err = icm45_bank_write_byte(
		ICM45686_IPREG_BAR, ICM45686_IPREG_BAR_REG_60, ICM45686_BIT_AUX1_I2CM_MODE, SSI_REPORT
	);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, ICM45686_IOC_PAD_SCENARIO_AUX_OVRD, 0x17);
	if (err) {
		return err;
	}
	err = ssi_reg_update_byte(SENSOR_INTERFACE_DEV_IMU, ICM45686_REG_MISC1, 0x0F, 0x02);
	if (err) {
		return err;
	}

	ext_scanning_mode = true;
	ext_prefetch_enabled = true;
	sensor_interface_ext_configure(&sensor_ext_icm45686);
	return 0;
}

#else

typedef int icm45686_i2cm_empty_unit_t;

#endif /* CONFIG_SENSOR_USE_MAGNETOMETER */
