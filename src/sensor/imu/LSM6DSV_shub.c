/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
#include "LSM6DSV_internal.h"

#if CONFIG_SENSOR_USE_MAGNETOMETER

#include <errno.h>
#include <string.h>

#include "sensor/sensor_none.h"

struct lsm_ext_read {
	uint8_t addr;
	uint8_t sub;
	uint8_t dummy;
	uint8_t word;
	uint8_t len; // register-data bytes, excluding dummy prefixes
};

struct lsm_ext_layout {
	uint8_t slots;
	uint8_t dummy;
	uint8_t data[LSM6DSV_SHUB_SLOTS];
	uint8_t total; // SENSOR_HUB_x bytes, including every dummy prefix
};

/* One configured stream owns the hardware master. A ready frame and an
 * in-progress group are separate so a new SLV0 cannot overwrite an unread
 * complete frame. All bytes include the per-slot dummy prefixes. */
static struct lsm_ext_read ext_cont;
static struct lsm_ext_layout ext_cont_layout;
static uint8_t ext_partial[LSM6DSV_SHUB_OUTPUT_BYTES];
static uint8_t ext_ready[LSM6DSV_SHUB_OUTPUT_BYTES];
static uint16_t ext_fifo_fence;
static struct lsm_ext_read ext_frame;
static uint8_t ext_partial_next;
static uint8_t ext_partial_bytes;
static uint8_t ext_active_nack_mask = LSM6DSV_SLAVE0_NACK;
// Slots of a master that may still be running; unknown after boot.
static uint8_t ext_running_slots = LSM6DSV_SHUB_SLOTS;
static bool ext_partial_bad;
static bool ext_ready_valid;
static bool ext_continuous_active = false;
// The magnetometer frame stays configured across incidental reads.
static bool ext_frame_valid = false;
static bool ext_prefetch_enabled = true;
// Scanning mode: when true, synchronous reads never start continuous mode.
// Set during ext_setup() for device scanning, cleared by lsm_init() for normal operation.
static bool ext_scanning_mode = true;

// The hub triggers from accel/gyro data-ready, so this also bounds a stopped trigger.
#define LSM6DSV_SHUB_TIMEOUT_MS 100
#define LSM6DSV_SHUB_POLL_US 250

bool lsm_ext_is_continuous_active(void)
{
	return ext_continuous_active;
}

void lsm_ext_set_scanning_mode(bool scanning)
{
	ext_scanning_mode = scanning;
}

void lsm_ext_invalidate_fifo(void)
{
	ext_partial_next = 0;
	ext_partial_bytes = 0;
	ext_partial_bad = false;
	ext_ready_valid = false;
	ext_fifo_fence = 0;
}

void lsm_ext_fifo_packet(const uint8_t packet[LSM6DSV_PACKET_SIZE])
{
	if (ext_fifo_fence) {
		/* Count every physical pop, not just sensor-hub packets. */
		ext_fifo_fence--;
		return;
	}
	if (!ext_continuous_active) {
		return;
	}

	uint8_t tag = packet[0] >> 3;
	bool nack = tag == LSM6DSV_TAG_SENSORHUB_NACK;
	uint8_t slot;
	if (nack) {
		slot = packet[1] & 0x03;
	} else if (tag >= LSM6DSV_TAG_SENSORHUB_SLAVE0 && tag <= LSM6DSV_TAG_SENSORHUB_SLAVE3) {
		slot = tag - LSM6DSV_TAG_SENSORHUB_SLAVE0;
	} else {
		switch (tag) {
		case LSM6DSV_TAG_FIFO_EMPTY:
		case LSM6DSV_TAG_GYRO_NC:
		case LSM6DSV_TAG_ACCEL_NC:
		case LSM6DSV_TAG_TEMP:
		case LSM6DSV_TAG_TIMESTAMP:
		case LSM6DSV_TAG_CFG_CHANGE:
			break;
		default:
			/* An unsupported record can indicate a damaged group. */
			lsm_ext_invalidate_fifo();
			break;
		}
		return;
	}

	if (slot == 0) {
		if (ext_partial_next) {
			ext_ready_valid = false;
		}
		/* SLV0 begins a new group, even after an incomplete prior group. */
		ext_partial_next = 0;
		ext_partial_bytes = 0;
		ext_partial_bad = false;
	}
	if (slot >= ext_cont_layout.slots || slot != ext_partial_next) {
		lsm_ext_invalidate_fifo();
		return;
	}

	uint8_t bytes = ext_cont_layout.dummy + ext_cont_layout.data[slot];
	if (nack) {
		ext_partial_bad = true;
	} else {
		memcpy(ext_partial + ext_partial_bytes, packet + 1, bytes);
	}
	ext_partial_bytes += bytes;
	if (++ext_partial_next == ext_cont_layout.slots) {
		if (!ext_partial_bad) {
			memcpy(ext_ready, ext_partial, ext_cont_layout.total);
			ext_ready_valid = true;
		}
		ext_partial_next = 0;
		ext_partial_bytes = 0;
		ext_partial_bad = false;
	}
}

/**
 * Let an epoch already in flight finish after MASTER_ON is cleared: about
 * 250 us per 7-byte slot at 400 kHz, plus the single-slot margin.
 */
static void lsm_ext_settle(bool stopped)
{
	if (ext_running_slots) {
		k_usleep(100 + 250 * ext_running_slots);
	}
	if (stopped) {
		ext_running_slots = 0;
	}
}

/** Quiesce the hub, including a transaction left running by a failed transfer. */
int lsm_ext_stop_continuous(enum ssi_reporting reporting)
{
	// Invalidate before any fallible I/O: the physical master may stop even if
	// restoring the main page fails, or its state may be unknown after an error.
	ext_continuous_active = false;
	lsm_ext_invalidate_fifo();
	int err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, reporting
	);
	if (!err) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, reporting);
	}
	int restore_err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, err ? SSI_UNREPORTED : reporting
	);
	lsm_ext_settle(!err);
	if (err || restore_err) {
		return err ? err : restore_err;
	}
	return 0;
}

int lsm_ext_reset_stream(enum ssi_reporting reporting)
{
	ext_frame_valid = false;
	return lsm_ext_stop_continuous(reporting);
}

int lsm_ext_setup(enum sensor_ext_mode mode)
{
	if (mode != SENSOR_EXT_MODE_OFF && mode != SENSOR_EXT_MODE_I2C_PASSTHROUGH && mode != SENSOR_EXT_MODE_I2CM_PROXY) {
		return -EINVAL;
	}
	int err = lsm_ext_reset_stream(SSI_REPORT);
	if (err) {
		return err;
	}
	if (mode == SENSOR_EXT_MODE_OFF || mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH) {
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS);
		if (!err) {
			err = ssi_reg_write_byte(
				SENSOR_INTERFACE_DEV_IMU,
				LSM6DSV_MASTER_CONFIG,
				mode == SENSOR_EXT_MODE_I2C_PASSTHROUGH ? 0x10 : 0x00
			);
		}
		int restore_err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, err ? SSI_UNREPORTED : SSI_REPORT
		);
		if (!err) {
			err = restore_err;
		}
		if (err) {
			lsm_ext_stop_continuous(SSI_UNREPORTED);
		}
		return err;
	}

	// Synchronous sensor-hub transactions need an accel data-ready trigger.
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, (OP_MODE_XL_HP << 4) | ODR_480Hz);
	if (err) {
		return err;
	}
	k_msleep(5);
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x58);
	if (err) {
		return err;
	}

	ext_prefetch_enabled = true;
	ext_scanning_mode = true;
	sensor_interface_ext_configure(&sensor_ext_lsm6dsv);
	return 0;
}

static int lsm_ext_set_prefetch(bool enabled)
{
	int err = lsm_ext_reset_stream(SSI_UNREPORTED);
	if (!err) {
		ext_prefetch_enabled = enabled;
	}
	return err;
}

/** Error cleanup never replays an external transaction. */
static int lsm_ext_fail(int err)
{
	int stop_err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	return err ? err : stop_err;
}

/** Poll completion against a deadline that includes hub setup. */
static int lsm_ext_wait(uint8_t reg, uint8_t mask, uint8_t *status, int64_t deadline)
{
	while (true) {
		if (k_uptime_get() >= deadline) {
			return -ETIMEDOUT;
		}
		int err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, reg, status, SSI_UNREPORTED);
		if (err) {
			return err;
		}
		if (*status & ext_active_nack_mask) {
			return -EIO;
		}
		/* A terminal snapshot remains authoritative even if the bus call
		 * returned after the deadline; never report a completed write as timed out. */
		if (*status & mask) {
			return 0;
		}
		if (k_uptime_get() >= deadline) {
			return -ETIMEDOUT;
		}
		k_usleep(LSM6DSV_SHUB_POLL_US);
	}
}

/** Split a read into slots of whole words, each repeating the dummy prefix. */
static int lsm_ext_layout(const struct lsm_ext_read *read, struct lsm_ext_layout *layout, bool fifo)
{
	if (read->addr > 0x7f || read->len == 0 || read->word == 0 || read->dummy >= LSM6DSV_SHUB_SLOT_BYTES) {
		return -EINVAL;
	}
	uint8_t slot_bytes = fifo ? LSM6DSV_SHUB_FIFO_SLOT_BYTES : LSM6DSV_SHUB_SLOT_BYTES;
	if (read->dummy >= slot_bytes) {
		return -E2BIG;
	}
	uint8_t per_slot = (slot_bytes - read->dummy) / read->word * read->word;
	if (per_slot == 0) {
		return -E2BIG;
	}
	layout->slots = 0;
	layout->dummy = read->dummy;
	layout->total = 0;
	for (unsigned offset = 0; offset < read->len;) {
		if (layout->slots == LSM6DSV_SHUB_SLOTS) {
			return -E2BIG;
		}
		unsigned data = read->len - offset;
		if (data > per_slot) {
			data = per_slot;
		}
		layout->data[layout->slots++] = data;
		layout->total += read->dummy + data;
		offset += data;
	}
	return layout->total > LSM6DSV_SHUB_OUTPUT_BYTES ? -E2BIG : 0;
}

static void lsm_ext_extract(const struct lsm_ext_layout *layout, const uint8_t *staged, uint8_t *buf)
{
	for (unsigned slot = 0, pos = 0, offset = 0; slot < layout->slots; slot++) {
		memcpy(buf + offset, staged + pos + layout->dummy, layout->data[slot]);
		pos += layout->dummy + layout->data[slot];
		offset += layout->data[slot];
	}
}

static bool lsm_ext_same_read(const struct lsm_ext_read *a, const struct lsm_ext_read *b)
{
	return a->addr == b->addr && a->sub == b->sub && a->dummy == b->dummy && a->word == b->word
		&& a->len == b->len;
}

/**
 * Start a new acquisition epoch, leaving the sensor-hub page selected.
 * The master must already be stopped/settled and the hub page selected.
 * Clear the old read-clear ENDOP after settling, then reset master registers
 * and verify that the completion and error baseline is clean before arming.
 */
static int lsm_ext_arm_quiesced(
	uint8_t addr, uint8_t sub_addr, const struct lsm_ext_layout *layout, const uint8_t *write_data, bool fifo
)
{
	uint8_t slots = write_data ? 1 : layout->slots;
	ext_active_nack_mask = ((1u << slots) - 1) << 3;
	uint8_t status = 0;
	int err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status, SSI_UNREPORTED);
	if (!err) {
		err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, LSM6DSV_RST_MASTER_REGS, SSI_UNREPORTED
		);
	}
	if (!err) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, SSI_UNREPORTED);
	}
	if (!err) {
		err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status, SSI_UNREPORTED);
	}
	if (!err && (status & (LSM6DSV_SENS_HUB_ENDOP | LSM6DSV_WR_ONCE_DONE | ext_active_nack_mask))) {
		err = -EIO;
	}
	for (uint8_t slot = 0, offset = 0; !err && slot < slots; slot++) {
		uint8_t data = write_data ? 0 : layout->data[slot];
		uint8_t numop = write_data ? 0 : layout->dummy + data;
		uint8_t config = slot == 0 ? LSM6DSV_SHUB_ODR_240HZ : (slot == 1 ? LSM6DSV_SLV1_CONFIG_FIXED : 0);
		if (fifo) {
			config |= LSM6DSV_SHUB_BATCH_EXT_SENS;
		}
		uint8_t slave[3] = {(addr << 1) | (write_data ? 0 : 1), sub_addr + offset, config | numop};
		err = ssi_burst_write_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD + 3 * slot, slave, sizeof(slave), SSI_UNREPORTED
		);
		offset += data;
	}
	if (!err && write_data) {
		err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_DATAWRITE_SLV0, *write_data, SSI_UNREPORTED);
	}
	if (!err) {
		ext_running_slots = slots; // A failed enable may still have reached the device.
		err = ssi_reg_write_byte_io(
			SENSOR_INTERFACE_DEV_IMU,
			LSM6DSV_MASTER_CONFIG,
			LSM6DSV_MASTER_ON | LSM6DSV_WRITE_ONCE | (slots - 1),
			SSI_UNREPORTED
		);
	}
	return err ? lsm_ext_fail(err) : 0;
}

static int lsm_ext_begin(
	uint8_t addr, uint8_t sub_addr, const struct lsm_ext_layout *layout, const uint8_t *write_data
)
{
	int err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, SSI_UNREPORTED
	);
	return err ? lsm_ext_fail(err) : lsm_ext_arm_quiesced(addr, sub_addr, layout, write_data, false);
}

/** Start batching a frame after fencing all records from the old master. */
static int lsm_ext_start_continuous(const struct lsm_ext_read *read)
{
	struct lsm_ext_layout layout;
	int err = ext_prefetch_enabled ? lsm_ext_layout(read, &layout, true) : -EINVAL;
	if (err) {
		return err;
	}
	err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}

	/* The old master is stopped and settled. Inertial records may still be
	 * arriving, but no old external records can be appended after this count. */
	uint8_t status[2];
	err = ssi_burst_read_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, status, 2, SSI_UNREPORTED);
	if (err || (status[1] & LSM6DSV_FIFO_OVR_LATCHED)) {
		lsm_fifo_resync(err ? "FIFO fence status failed" : "FIFO overflow before hub start");
		return lsm_ext_fail(err ? err : -EOVERFLOW);
	}
	uint16_t fence = (uint16_t)((status[1] & LSM6DSV_FIFO_DIFF_8) << 8 | status[0]);
	err = ssi_reg_write_byte_io(
		SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, LSM6DSV_SHUB_REG_ACCESS, SSI_UNREPORTED
	);
	if (err) {
		return lsm_ext_fail(err);
	}
	err = lsm_ext_arm_quiesced(read->addr, read->sub, &layout, NULL, true);
	if (err) {
		return err;
	}
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	ext_cont = *read;
	ext_cont_layout = layout;
	ext_fifo_fence = fence;
	ext_continuous_active = true;
	return 0;
}

int lsm_ext_write(const uint8_t addr, const uint8_t *buf, uint32_t num_bytes)
{
	if (!buf || addr > 0x7f || num_bytes != 2) {
		return -EINVAL;
	}
	int64_t deadline = k_uptime_get() + LSM6DSV_SHUB_TIMEOUT_MS;
	int err = lsm_ext_begin(addr, buf[0], NULL, &buf[1]);
	if (err) {
		return err;
	}
	uint8_t status;
	err = lsm_ext_wait(LSM6DSV_STATUS_MASTER, LSM6DSV_WR_ONCE_DONE, &status, deadline);
	// Keep the terminal DONE+NACK snapshot; never replay an ambiguous write.
	if (err) {
		return lsm_ext_fail(err);
	}
	err = lsm_ext_stop_continuous(SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	/* A command can start a destructive or single-shot operation. Leave the
	 * hub stopped until the caller explicitly asks for another frame. */
	return 0;
}

/** Run a checked one-epoch read for scanning and incidental operations. */
static int lsm_ext_read(const struct lsm_ext_read *read, uint8_t *buf)
{
	struct lsm_ext_layout layout;
	int err = lsm_ext_layout(read, &layout, false);
	if (err) {
		return err;
	}
	/* Restore only a stream this incidental read actually interrupted. A
	 * descriptor left dormant by a command must wait for the next frame read. */
	bool restore_stream = ext_continuous_active && ext_frame_valid && ext_prefetch_enabled && !ext_scanning_mode;
	int64_t deadline = k_uptime_get() + LSM6DSV_SHUB_TIMEOUT_MS;
	uint8_t status = 0;
	err = lsm_ext_begin(read->addr, read->sub, &layout, NULL);
	if (!err) {
		err = lsm_ext_wait(LSM6DSV_STATUS_MASTER, LSM6DSV_SENS_HUB_ENDOP, &status, deadline);
	}
	if (err) {
		return lsm_ext_fail(err);
	}

	// Freeze the output before copying it. WRITE_ONCE limits writes only:
	// under preemption the periodic hub may perform multiple physical reads
	// before this disable, even with prefetch disabled (e.g. ICT single mode).
	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	lsm_ext_settle(true);
	// A later operation could have failed between completion and stopping.
	// Check its error without requiring DONE again: the captured completion
	// above remains authoritative even if reading STATUS clears it.
	uint8_t stopped_status;
	err = ssi_reg_read_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &stopped_status, SSI_UNREPORTED);
	if (!err && ((status | stopped_status) & ext_active_nack_mask)) {
		err = -EIO;
	}
	uint8_t staged[LSM6DSV_SHUB_OUTPUT_BYTES];
	if (!err) {
		err = ssi_burst_read_io(
			SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SENSOR_HUB_1, staged, layout.total, SSI_UNREPORTED
		);
	}
	if (err) {
		return lsm_ext_fail(err);
	}

	err = ssi_reg_write_byte_io(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00, SSI_UNREPORTED);
	if (err) {
		return lsm_ext_fail(err);
	}
	if (restore_stream) {
		err = lsm_ext_start_continuous(&ext_frame);
	}
	if (!err) {
		lsm_ext_extract(&layout, staged, buf);
	}
	return err;
}

int lsm_ext_write_read(const uint8_t addr, const void *write_buf, size_t num_write, void *read_buf, size_t num_read)
{
	if (!write_buf || !read_buf || addr > 0x7f || num_write != 1 || num_read < 1
		|| num_read > LSM6DSV_SHUB_OUTPUT_BYTES) {
		return -EINVAL;
	}
	struct lsm_ext_read read = {addr, ((const uint8_t *)write_buf)[0], 0, 1, num_read};
	return lsm_ext_read(&read, read_buf);
}

static bool lsm_ext_frame_ready(void)
{
	return ext_prefetch_enabled && !ext_scanning_mode && ext_frame_valid &&
		ext_continuous_active && ext_ready_valid;
}

static int lsm_ext_read_frame(
	const uint8_t addr, uint8_t reg, uint8_t dummy_bytes, uint8_t word_bytes, uint8_t *buf, uint8_t num_bytes
)
{
	if (!buf) {
		return -EINVAL;
	}
	struct lsm_ext_read read = {addr, reg, dummy_bytes, word_bytes, num_bytes};
	if (ext_scanning_mode || !ext_prefetch_enabled) {
		return lsm_ext_read(&read, buf);
	}
	if (!ext_frame_valid || !ext_continuous_active || !lsm_ext_same_read(&read, &ext_cont)) {
		struct lsm_ext_layout layout;
		int err = lsm_ext_layout(&read, &layout, true);
		if (err) {
			return err;
		}
		ext_frame = read;
		ext_frame_valid = true;
		err = lsm_ext_start_continuous(&ext_frame);
		return err ? err : -EAGAIN;
	}
	if (!ext_ready_valid) {
		return -EAGAIN;
	}
	lsm_ext_extract(&ext_cont_layout, ext_ready, buf);
	ext_ready_valid = false;
	return 0;
}

const sensor_ext_ssi_t sensor_ext_lsm6dsv = {
	.ext_write = lsm_ext_write,
	.ext_write_read = lsm_ext_write_read,
	.ext_burst = LSM6DSV_SHUB_OUTPUT_BYTES,
	.ext_single_burst = LSM6DSV_SHUB_SLOT_BYTES,
	.ext_set_prefetch = lsm_ext_set_prefetch,
	.ext_read_frame = lsm_ext_read_frame,
	.ext_free_running = true,
	.ext_frame_ready = lsm_ext_frame_ready,
};

#else

typedef int lsm6dsv_shub_empty_unit_t;

#endif /* CONFIG_SENSOR_USE_MAGNETOMETER */
