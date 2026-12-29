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
#include "connection.h"
#include "connection_internal.h"

#if CONFIG_CONNECTION_RAW_COLLECTION
#include "globals.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "sensor/calibration/online_mag.h"
#endif
#include "esb.h"
#include "relay.h"
#include "raw_retx.h"
#include "retained.h"
#include "system/esb_ota.h"
#include "system/esb_ota_flash.h"

#include <errno.h>
#include <string.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_DECLARE(connection, LOG_LEVEL_INF);

/*
 * Raw sensor data collection subsystem.
 *
 * Runtime-controlled: activated via ESB_PONG_FLAG_DATA_COLLECT_ON command.
 * Sensor thread queues raw IMU/mag samples via message queues.
 * Connection thread drains them and sends ESB packets with floats.
 *
 * ESB raw meta (ESB_RAW_META_TYPE, RAW_PACKET_SIZE):
 *   [2-5]   gyro_range
 *   [6-9]   accel_range
 *   [10-13] gyro_odr / raw TX Hz (equals fusion INT_merge rate; host gyrTs)
 *   [14-17] accel_odr
 *   [18-21] mag_odr
 *   [22]    imu_id
 *   [23]    mag_id
 *   [24-27] chip_gyro_hz
 *   [28-31] fusion_gyro_hz (0 = omit)
 *
 * ESB raw IMU + gyrQuat (ESB_RAW_IMU_QUAT_TYPE, RAW_PACKET_SIZE):
 *   [0]    packet type
 *   [1]    tracker_id
 *   [2-3]  sequence (16-bit BE)
 *   [4-19] gyr_quat w,x,y,z (float × 4, accumulated raw integration)
 *   [20-31] accel x,y,z (float × 3, g)
 *   [32-43] mag x,y,z (float × 3, or zeros)
 *   [44]   flags (bit0: has_new_mag)
 *   [45-48] T-Cal temperature (float, deg C)
 *   [49-51] reserved
 */

#define RAW_IMU_QUEUE_SIZE 16

struct raw_imu_queued {
	float gyr_quat[4];
	float accel[3];
	float temp_c;
	uint32_t session;
};

static char __noinit __aligned(4) _k_fifo_buf_raw_imu_msgq[
	RAW_IMU_QUEUE_SIZE * sizeof(struct raw_imu_queued)];
static STRUCT_SECTION_ITERABLE(k_msgq, raw_imu_msgq) =
	Z_MSGQ_INITIALIZER(raw_imu_msgq, _k_fifo_buf_raw_imu_msgq,
			   sizeof(struct raw_imu_queued), RAW_IMU_QUEUE_SIZE);

static uint16_t raw_sequence = 0;
static atomic_t data_collection_active;
static atomic_t data_collection_batch_active;
static uint16_t data_collection_batch_rate_hz;
static int64_t dc_conn_error_start;

/*
 * ARQ ring buffer: stores the last RAW_RING_SIZE sent packets for
 * retransmission. The packet's existing big-endian sequence at bytes 2..3 is
 * authoritative; the bitmap only records whether a slot contains a published
 * packet for the current collection session.
 */
union raw_ota_scratch raw_ota_scratch;
uint8_t raw_ota_scratch_owner;
static uint8_t raw_ring_valid_bits[(RAW_RING_SIZE + 7) / 8];
static uint8_t *raw_ring_get(uint16_t sequence)
{
	if (raw_ota_scratch_owner != RAW_OTA_SCRATCH_RAW) {
		return NULL;
	}
	uint16_t index = sequence % RAW_RING_SIZE;
	uint8_t mask = (uint8_t)BIT(index & 7U);
	if ((raw_ring_valid_bits[index >> 3] & mask) == 0
		|| sys_get_be16(&raw_ota_scratch.raw_ring[index][2]) != sequence) {
		return NULL;
	}
	return raw_ota_scratch.raw_ring[index];
}

static void raw_ring_store(const uint8_t packet[RAW_PACKET_SIZE])
{
	if (raw_ota_scratch_owner != RAW_OTA_SCRATCH_RAW) {
		return;
	}
	uint16_t sequence = sys_get_be16(&packet[2]);
	uint16_t index = sequence % RAW_RING_SIZE;
	uint8_t mask = (uint8_t)BIT(index & 7U);
	uint8_t *valid_byte = &raw_ring_valid_bits[index >> 3];

	/* Invalidate before overwrite, then publish only after the complete
	 * packet (including its BE sequence) is in the slot. */
	*valid_byte &= (uint8_t)~mask;
	memcpy(raw_ota_scratch.raw_ring[index], packet, RAW_PACKET_SIZE);
	*valid_byte |= mask;
}

/*
 * Retransmit queue: filled by ESB event handler when ACK payload carries
 * retransmit requests (RAW_ARQ_MARKER). Up to RAW_RETX_MAX entries.
 * Connection thread drains this before sending new data.
 */
static struct raw_retx_requests raw_retx;

int connection_request_raw_retransmit(uint16_t sequence)
{
	unsigned key = irq_lock();
	int err = -EACCES;
	if (connection_get_data_collection() && !connection_get_data_collection_batch()) {
		err = raw_retx_submit(&raw_retx, sequence);
	}
	irq_unlock(key);
	return err;
}
static bool raw_metadata_sent = false;

/* Metadata and calibration are captured once at collection-session start.
 * Subsequent requests select bytes from this immutable snapshot, so a live
 * calibration update cannot mix generations within one recording. */
static bool raw_metadata_pending = false;
static uint8_t raw_metadata_buf[RAW_PACKET_SIZE];
static bool raw_snapshot_ready;
static bool raw_snapshot_capturing;
static int64_t raw_meta_cal_last_ms;
static uint8_t raw_cal_pending_mask;
static uint8_t raw_cal_pending_chunk;
static struct k_spinlock raw_request_lock;
static uint8_t raw_request_mask;
static uint8_t raw_request_chunk;
static uint16_t raw_request_token;
static bool raw_cal_points_all;
static bool raw_request_token_valid;


#define RAW_META_MASK_BASIC      0x01
#define RAW_META_MASK_ACCEL      0x02
#define RAW_META_MASK_MAG        0x04
#define RAW_META_MASK_GYRO       0x08
#define RAW_META_MASK_TCAL_STATE 0x10
#define RAW_META_MASK_TCAL_POINTS 0x20
#define RAW_META_MASK_ALL        0x3f
static int64_t raw_collection_start_ms;
#if CONFIG_SENSOR_USE_MAGNETOMETER
static void connection_align_mag_BAinv_body(float out[4][3], const float in[4][3]);
#endif

struct raw_cal_snapshot {
	sensor_imu_calibration_t imu;
	float mag_BAinv[4][3];
	float gyro_scale[3];
	uint8_t tcal_flags;
	uint16_t tcal_count;
	float tcal_temp_min;
	float tcal_temp_max;
	uint8_t tcal_apply_mode;
#if CONFIG_SENSOR_USE_TCAL
	struct TempCalPoint tcal_points[TCAL_BUFFER_SIZE];
#endif
};
static struct raw_cal_snapshot raw_cal_snapshot;

#if CONFIG_SENSOR_USE_MAGNETOMETER
static struct k_spinlock latest_mag_lock;
static float latest_mag[3];
static uint32_t latest_mag_session;
static bool latest_mag_valid;
#endif
static atomic_t raw_collection_session;


static void connection_schedule_calibration(uint8_t mask, uint8_t chunk)
{
	if ((mask & RAW_META_MASK_ALL) == 0 || (mask & ~RAW_META_MASK_ALL) != 0) {
		return;
	}
	if (mask & RAW_META_MASK_BASIC) {
		raw_metadata_pending = true;
	}
	raw_cal_pending_mask |= mask & (uint8_t)~RAW_META_MASK_BASIC;
	if (mask & RAW_META_MASK_TCAL_POINTS) {
		raw_cal_points_all = chunk == 255;
		raw_cal_pending_chunk = raw_cal_points_all ? 0 : chunk;
	}
}

static void connection_capture_calibration_snapshot(struct raw_cal_snapshot *snapshot)
{
	sensor_calibration_snapshot(&snapshot->imu);
	memcpy(snapshot->gyro_scale, retained->gyroSensScale, sizeof(snapshot->gyro_scale));
#if CONFIG_SENSOR_USE_MAGNETOMETER
	float mag_BAinv[4][3];
	magneto_online_snapshot_BAinv(mag_BAinv);
	connection_align_mag_BAinv_body(snapshot->mag_BAinv, mag_BAinv);
#else
	memset(snapshot->mag_BAinv, 0, sizeof(snapshot->mag_BAinv));
#endif
	snapshot->tcal_flags = 0;
	snapshot->tcal_count = 0;
	snapshot->tcal_temp_min = 0.0f;
	snapshot->tcal_temp_max = 0.0f;
	snapshot->tcal_apply_mode = 0;
#if CONFIG_SENSOR_USE_TCAL
	bool enabled;
	sensor_tcal_apply_mode_t mode = sensor_tcal_snapshot(
		&enabled, snapshot->tcal_points, &snapshot->tcal_count);
	if (enabled) snapshot->tcal_flags |= 0x01;
	switch (mode) {
	case SENSOR_TCAL_APPLY_CURVE: snapshot->tcal_flags |= 0x02; break;
	case SENSOR_TCAL_APPLY_ZRO_FALLBACK: snapshot->tcal_flags |= 0x04; break;
	default: break;
	}
	snapshot->tcal_apply_mode = (uint8_t)mode;
	snapshot->tcal_temp_min = (float)CONFIG_SENSOR_POLY_TEMP_MIN;
	snapshot->tcal_temp_max = (float)CONFIG_SENSOR_POLY_TEMP_MAX;
#endif
}

void connection_request_raw_metadata(uint8_t mask, uint8_t chunk, uint16_t token)
{
	if (mask == 0 || (mask & ~RAW_META_MASK_ALL) != 0) {
		return;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
	if (!connection_raw_collection_active()
	    || session != (uint32_t)atomic_get(&raw_collection_session)) {
		k_spin_unlock(&raw_request_lock, key);
		return;
	}
	if (!raw_request_token_valid || raw_request_token != token) {
		raw_request_token = token;
		raw_request_token_valid = true;
		if ((raw_request_mask & mask & RAW_META_MASK_TCAL_POINTS) != 0
		    && raw_request_chunk != chunk) {
			raw_request_chunk = 255;
		} else if (mask & RAW_META_MASK_TCAL_POINTS) {
			raw_request_chunk = chunk;
		}
		raw_request_mask |= mask;
	}
	k_spin_unlock(&raw_request_lock, key);
	connection_signal_wake();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void connection_align_mag_body(const float in[3], float out[3])
{
	float mx = in[0];
	float my = in[1];
	float mz = in[2];
	float aligned[3] = {SENSOR_MAGNETOMETER_AXES_ALIGNMENT};

	memcpy(out, aligned, sizeof(aligned));
}

static void connection_align_mag_BAinv_body(float out[4][3], const float in[4][3])
{
	float basis[3][3] = {
		{1.0f, 0.0f, 0.0f},
		{0.0f, 1.0f, 0.0f},
		{0.0f, 0.0f, 1.0f},
	};
	float R[3][3];

	for (int col = 0; col < 3; col++) {
		float aligned[3];
		connection_align_mag_body(basis[col], aligned);
		for (int row = 0; row < 3; row++) {
			R[row][col] = aligned[row];
		}
	}

	connection_align_mag_body(in[0], out[0]);

	for (int row = 0; row < 3; row++) {
		for (int col = 0; col < 3; col++) {
			float v = 0.0f;
			for (int i = 0; i < 3; i++) {
				for (int j = 0; j < 3; j++) {
					v += R[row][i] * in[i + 1][j] * R[col][j];
				}
			}
			out[row + 1][col] = v;
		}
	}
}
#endif

bool connection_raw_collection_active(void)
{
	return connection_get_data_collection() || connection_get_data_collection_batch();
}

static void connection_reset_raw_collection(bool reset_arq)
{
	k_msgq_purge(&raw_imu_msgq);
	k_spinlock_key_t request_key = k_spin_lock(&raw_request_lock);
	raw_sequence = 0;
	raw_metadata_sent = false;
	raw_metadata_pending = false;
	raw_meta_cal_last_ms = 0;
	raw_cal_pending_mask = 0;
	raw_snapshot_ready = false;
	raw_request_mask = 0;
	raw_request_chunk = 0;
	raw_request_token_valid = false;
	raw_collection_start_ms = k_uptime_get();
	atomic_inc(&raw_collection_session);
	if (reset_arq) {
		memset(raw_ring_valid_bits, 0, sizeof(raw_ring_valid_bits));
		unsigned key = irq_lock();
		raw_retx_reset(&raw_retx);
		irq_unlock(key);
	}
	k_spin_unlock(&raw_request_lock, request_key);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	k_spinlock_key_t mag_key = k_spin_lock(&latest_mag_lock);
	latest_mag_valid = false;
	k_spin_unlock(&latest_mag_lock, mag_key);
#endif
}
uint32_t connection_get_raw_collection_session(void)
{
	return (uint32_t)atomic_get(&raw_collection_session);
}

/* Serialize ESB command START with the connection owner's OTA handoff. */
static K_MUTEX_DEFINE(raw_collection_lock);

int connection_set_data_collection(bool enable)
{
	k_mutex_lock(&raw_collection_lock, K_FOREVER);
	if (enable && (esb_ota_is_active() || connection_get_ota_suppressed())) {
		k_mutex_unlock(&raw_collection_lock);
		return -EBUSY;
	}
	if (enable) {
		unsigned scratch_key = irq_lock();
		if (raw_ota_scratch_owner == RAW_OTA_SCRATCH_OTA) {
			irq_unlock(scratch_key);
			k_mutex_unlock(&raw_collection_lock);
			return -EBUSY;
		}
		raw_ota_scratch_owner = RAW_OTA_SCRATCH_RAW;
#if defined(CONFIG_CONNECTION_RELAY)
		relay_release_scratch_locked();
#endif
		irq_unlock(scratch_key);
	}
	bool was_active = connection_get_data_collection();
	if (enable && connection_get_data_collection_batch()) {
		atomic_set(&data_collection_batch_active, 0);
		data_collection_batch_rate_hz = 0;
		sensor_set_batch_collect(false, 0.0f);
	}
	if (!enable) {
		atomic_set(&data_collection_active, 0);
		if (!connection_get_data_collection_batch()) {
			unsigned scratch_key = irq_lock();
			if (raw_ota_scratch_owner == RAW_OTA_SCRATCH_RAW) {
				raw_ota_scratch_owner = RAW_OTA_SCRATCH_NONE;
			}
			irq_unlock(scratch_key);
		}
	}
	if (enable && !was_active) connection_reset_raw_collection(true);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (!enable && was_active) {
		k_spinlock_key_t mag_key = k_spin_lock(&latest_mag_lock);
		latest_mag_valid = false;
		k_spin_unlock(&latest_mag_lock, mag_key);
	}
#endif
	if (enable) atomic_set(&data_collection_active, 1);
	LOG_INF("Data collection %s", enable ? "STARTED" : "STOPPED");
	connection_feedback_maintenance_update();
	k_mutex_unlock(&raw_collection_lock);
	return 0;
}
#endif

bool connection_get_data_collection(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return atomic_get(&data_collection_active) != 0;
#else
	return false;
#endif
}

#if CONFIG_CONNECTION_RAW_COLLECTION
int connection_set_data_collection_batch(bool enable, uint16_t rate_hz)
{
	k_mutex_lock(&raw_collection_lock, K_FOREVER);
	if (enable && (esb_ota_is_active() || connection_get_ota_suppressed())) {
		k_mutex_unlock(&raw_collection_lock);
		return -EBUSY;
	}
	bool was_active = connection_get_data_collection_batch();
	if (enable && was_active) {
		if (data_collection_batch_rate_hz != rate_hz) {
			LOG_WRN("Stop batch collection before changing its rate");
			k_mutex_unlock(&raw_collection_lock);
			return -EBUSY;
		}
		/* Same-rate retries must not change the session or sensor accumulator. */
		k_mutex_unlock(&raw_collection_lock);
		return 0;
	}
	if (enable && connection_get_data_collection()) {
		connection_set_data_collection(false);
	}
	if (!enable) {
		atomic_set(&data_collection_batch_active, 0);
		data_collection_batch_rate_hz = 0;
		sensor_set_batch_collect(false, 0.0f);
		if (!connection_get_data_collection()) {
			unsigned scratch_key = irq_lock();
			if (raw_ota_scratch_owner == RAW_OTA_SCRATCH_RAW) {
				raw_ota_scratch_owner = RAW_OTA_SCRATCH_NONE;
			}
			irq_unlock(scratch_key);
		}
	} else {
		unsigned scratch_key = irq_lock();
		if (raw_ota_scratch_owner == RAW_OTA_SCRATCH_OTA) {
			irq_unlock(scratch_key);
			k_mutex_unlock(&raw_collection_lock);
			return -EBUSY;
		}
		raw_ota_scratch_owner = RAW_OTA_SCRATCH_RAW;
#if defined(CONFIG_CONNECTION_RELAY)
		relay_release_scratch_locked();
#endif
		irq_unlock(scratch_key);
		data_collection_batch_rate_hz = rate_hz;
		if (!was_active) {
			connection_reset_raw_collection(false);
		}
		atomic_set(&data_collection_batch_active, 1);
		sensor_set_batch_collect(true, (float)rate_hz);
		if (rate_hz == 0) LOG_INF("Batch data collection STARTED at accelerometer ODR");
		else LOG_INF("Batch data collection STARTED at %u Hz", rate_hz);
	}
	if (!enable) {
		LOG_INF("Batch data collection STOPPED");
	}
	connection_feedback_maintenance_update();
	k_mutex_unlock(&raw_collection_lock);
	return 0;
}

void connection_stop_raw_collection(void)
{
	k_mutex_lock(&raw_collection_lock, K_FOREVER);
	if (connection_get_data_collection()) {
		connection_set_data_collection(false);
	}
	if (connection_get_data_collection_batch()) {
		connection_set_data_collection_batch(false, 0);
	}
	k_mutex_unlock(&raw_collection_lock);
}

void connection_raw_check_timeout(int64_t now, bool connection_error)
{
	if (connection_error) {
		if (connection_raw_collection_active()) {
			if (dc_conn_error_start == 0) {
				dc_conn_error_start = now;
			} else if (now - dc_conn_error_start > 60000) {
				connection_stop_raw_collection();
				dc_conn_error_start = 0;
				LOG_WRN("Data collection auto-stopped (connection error for 60s)");
			}
		}
	} else {
		dc_conn_error_start = 0;
	}
}

bool connection_raw_collection_startup_done(void)
{
	return connection_raw_collection_active() && (k_uptime_get() - raw_collection_start_ms >= 5000);
}

void connection_queue_raw_sample(const struct raw_imu_sample *sample)
{
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	/* The raw gyro integrator intentionally continues through warmup; only
	 * producer admission is gated, so the first transmitted sample is seq 0
	 * after five seconds without a backlog burst. */
	if (!connection_raw_collection_active() || !connection_raw_collection_startup_done()) return;
	struct raw_imu_queued entry;
	memcpy(entry.gyr_quat, sample->gyr_quat, sizeof(entry.gyr_quat));
	memcpy(entry.accel, sample->accel, sizeof(entry.accel));
	entry.temp_c = sample->temp_c;
	entry.session = session;
	if (k_msgq_put(&raw_imu_msgq, &entry, K_NO_WAIT) != 0) {
		struct raw_imu_queued discard;
		k_msgq_get(&raw_imu_msgq, &discard, K_NO_WAIT);
		k_msgq_put(&raw_imu_msgq, &entry, K_NO_WAIT);
	}
	connection_signal_wake();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
void connection_queue_raw_mag(const float mag[3])
{
	if (!connection_raw_collection_active()) {
		return;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);

	float aligned[3];
	connection_align_mag_body(mag, aligned);
	k_spinlock_key_t key = k_spin_lock(&latest_mag_lock);
	if (connection_raw_collection_active()
	    && session == (uint32_t)atomic_get(&raw_collection_session)) {
		memcpy(latest_mag, aligned, sizeof(latest_mag));
		latest_mag_session = session;
		latest_mag_valid = true;
	}
	k_spin_unlock(&latest_mag_lock, key);
}
#endif

void connection_send_raw_metadata(
	float gyro_range, float accel_range, float gyro_odr, float accel_odr,
	float mag_odr, uint8_t imu, uint8_t mag, float chip_gyro_hz, float fusion_gyro_hz)
{
	/* The sensor loop or its suspend owner can publish, never both at once. */
	k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
	if (!connection_raw_collection_active() || raw_snapshot_ready || raw_snapshot_capturing) {
		k_spin_unlock(&raw_request_lock, key);
		return;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	raw_snapshot_capturing = true;
	k_spin_unlock(&raw_request_lock, key);

	/* T-Cal can block; readers cannot access the slot until it is published. */
	connection_capture_calibration_snapshot(&raw_cal_snapshot);

	key = k_spin_lock(&raw_request_lock);
	raw_snapshot_capturing = false;
	if (!connection_raw_collection_active()
	    || session != (uint32_t)atomic_get(&raw_collection_session)) {
		k_spin_unlock(&raw_request_lock, key);
		return;
	}
	memset(raw_metadata_buf, 0, sizeof(raw_metadata_buf));
	raw_metadata_buf[0] = ESB_RAW_META_TYPE;
	raw_metadata_buf[1] = connection_get_id();
	memcpy(&raw_metadata_buf[2], &gyro_range, 4);
	memcpy(&raw_metadata_buf[6], &accel_range, 4);
	memcpy(&raw_metadata_buf[10], &gyro_odr, 4);
	memcpy(&raw_metadata_buf[14], &accel_odr, 4);
	memcpy(&raw_metadata_buf[18], &mag_odr, 4);
	raw_metadata_buf[22] = imu;
	raw_metadata_buf[23] = mag;
	memcpy(&raw_metadata_buf[24], &chip_gyro_hz, 4);
	memcpy(&raw_metadata_buf[28], &fusion_gyro_hz, 4);
	raw_request_mask = RAW_META_MASK_ALL;
	raw_request_chunk = 255;
	raw_snapshot_ready = true;
	k_spin_unlock(&raw_request_lock, key);
	connection_signal_wake();
}

static bool connection_prepare_calibration_packet(uint8_t buf[RAW_PACKET_SIZE], uint8_t subtype, uint8_t chunk)
{
	memset(buf, 0, RAW_PACKET_SIZE);
	buf[0] = ESB_RAW_CAL_TYPE;
	buf[1] = connection_get_id();
	if (subtype == RAW_META_MASK_ACCEL) {
		buf[2] = RAW_CAL_SUB_ACCEL;
		memcpy(&buf[3], raw_cal_snapshot.imu.accel_matrix, sizeof(raw_cal_snapshot.imu.accel_matrix));
	} else if (subtype == RAW_META_MASK_MAG) {
		buf[2] = RAW_CAL_SUB_MAG;
		memcpy(&buf[3], raw_cal_snapshot.mag_BAinv, sizeof(raw_cal_snapshot.mag_BAinv));
	} else if (subtype == RAW_META_MASK_GYRO) {
		buf[2] = RAW_CAL_SUB_GYRO;
		memcpy(&buf[3], raw_cal_snapshot.imu.gyro_bias, sizeof(raw_cal_snapshot.imu.gyro_bias));
		memcpy(&buf[15], raw_cal_snapshot.gyro_scale, sizeof(raw_cal_snapshot.gyro_scale));
	} else if (subtype == RAW_META_MASK_TCAL_STATE) {
		buf[2] = RAW_CAL_SUB_TCAL;
		buf[3] = raw_cal_snapshot.tcal_flags;
		memcpy(&buf[4], &raw_cal_snapshot.tcal_count, 2);
		memcpy(&buf[6], &raw_cal_snapshot.tcal_temp_min, 4);
		memcpy(&buf[10], &raw_cal_snapshot.tcal_temp_max, 4);
		buf[14] = raw_cal_snapshot.tcal_apply_mode;
	} else if (subtype == RAW_META_MASK_TCAL_POINTS) {
#if CONFIG_SENSOR_USE_TCAL
		uint16_t count = raw_cal_snapshot.tcal_count;
		uint16_t start = (uint16_t)chunk * 2U;
		if (start >= count) return false;
		uint8_t n = (uint8_t)((count - start) > 2 ? 2 : count - start);
		buf[2] = RAW_CAL_SUB_TCAL_POINTS;
		buf[3] = chunk;
		memcpy(&buf[4], &count, 2);
		buf[6] = n;
		memcpy(&buf[7], &raw_cal_snapshot.tcal_points[start], (size_t)n * sizeof(struct TempCalPoint));
#else
		buf[2] = RAW_CAL_SUB_TCAL_POINTS;
#endif
	} else {
		return false;
	}
	return true;
}


bool connection_process_raw_data(void)
{
	k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
	if (!connection_raw_collection_active() || !raw_snapshot_ready) {
		k_spin_unlock(&raw_request_lock, key);
		return false;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	if (!raw_metadata_pending && !raw_cal_pending_mask && raw_request_mask) {
		connection_schedule_calibration(raw_request_mask, raw_request_chunk);
		raw_request_mask = 0;
	}

	/* Priority 1: Process retransmit requests from ARQ ACK payloads */
	uint16_t retx_seq = 0;
	bool have_retx = false;
	if (!connection_get_data_collection_batch()) {
		unsigned irq_key = irq_lock();
		have_retx = raw_retx_take(&raw_retx, &retx_seq);
		irq_unlock(irq_key);
	}
	uint8_t buf[RAW_PACKET_SIZE];
	if (have_retx) {
		uint8_t *packet = raw_ring_get(retx_seq);
		bool have_packet = packet != NULL;
		if (have_packet) {
			memcpy(buf, packet, RAW_PACKET_SIZE);
		}
		k_spin_unlock(&raw_request_lock, key);
		if (have_packet) {
			/* Retransmit from local copy so raw_ota_scratch is never read unlocked. */
			int err = esb_write(buf, false, RAW_PACKET_SIZE);
			if (err != 0) {
				k_msleep(1);
			}
		}
		return true;
	}

	/* Priority 2: metadata and stable calibration requests. Admission failures
	 * leave the exact packet selected and are retried after the pacing interval. */
	if (raw_metadata_pending || raw_cal_pending_mask) {
		int64_t now = k_uptime_get();
		int64_t drip_ms = connection_raw_collection_startup_done() ? 200 : 50;
		if (now - raw_meta_cal_last_ms >= drip_ms) {
			bool metadata = raw_metadata_pending;
			bool send = true;
			bool next_point = false;
			uint8_t subtype = raw_cal_pending_mask & (uint8_t)(0U - raw_cal_pending_mask);
			if (metadata) {
				memcpy(buf, raw_metadata_buf, sizeof(buf));
			} else {
				send = connection_prepare_calibration_packet(buf, subtype, raw_cal_pending_chunk);
				next_point = subtype == RAW_META_MASK_TCAL_POINTS && raw_cal_points_all
					&& (uint16_t)(raw_cal_pending_chunk + 1U) * 2U < raw_cal_snapshot.tcal_count;
			}
			k_spin_unlock(&raw_request_lock, key);

			bool sent = !send || esb_write(buf, false, RAW_PACKET_SIZE) == 0;
			if (!sent) k_msleep(1);

			key = k_spin_lock(&raw_request_lock);
			/* A blocked write can outlive the snapshot used to build its packet. */
			if (!connection_raw_collection_active()
			    || session != (uint32_t)atomic_get(&raw_collection_session)) {
				k_spin_unlock(&raw_request_lock, key);
				return true;
			}
			raw_meta_cal_last_ms = now;
			if (sent) {
				if (metadata) {
					raw_metadata_pending = false;
					raw_metadata_sent = true;
				} else if (next_point) {
					raw_cal_pending_chunk++;
				} else {
					raw_cal_pending_mask &= (uint8_t)~subtype;
				}
				k_spin_unlock(&raw_request_lock, key);
				return true;
			}
		}
	}

	/* Wait for metadata before sending data */
	/* Metadata may be queued immediately, but raw samples are not admitted
	 * until the complete five-second startup window has elapsed. */
	if (!connection_raw_collection_startup_done() || !raw_metadata_sent) {
		k_spin_unlock(&raw_request_lock, key);
		return false;
	}
	k_spin_unlock(&raw_request_lock, key);
	/* Priority 3: Send new IMU sample */
	struct raw_imu_queued sample;
	if (k_msgq_get(&raw_imu_msgq, &sample, K_NO_WAIT) == 0) {
		/* A collection reset purges the queue, but a producer can be
		 * preempted between its active check and k_msgq_put(). Reject such
		 * a stale sample instead of leaking it into the new session. */
		if (sample.session != session) {
			return true;
		}

		memset(buf, 0, sizeof(buf));

		buf[0] = ESB_RAW_IMU_QUAT_TYPE;
		buf[1] = connection_get_id();

		/* GyrQuat float × 4 (w, x, y, z) */
		memcpy(&buf[4], sample.gyr_quat, sizeof(sample.gyr_quat));
		/* Accel float × 3 */
		memcpy(&buf[20], sample.accel, sizeof(sample.accel));
#if CONFIG_SENSOR_USE_MAGNETOMETER
		k_spinlock_key_t mag_key = k_spin_lock(&latest_mag_lock);
		if (latest_mag_valid && latest_mag_session == session) {
			memcpy(&buf[32], latest_mag, sizeof(latest_mag));
			buf[44] = 0x01;
			latest_mag_valid = false;
		}
		k_spin_unlock(&latest_mag_lock, mag_key);
#endif
		memcpy(&buf[45], &sample.temp_c, sizeof(sample.temp_c));

		key = k_spin_lock(&raw_request_lock);
		if (!connection_raw_collection_active()
		    || session != (uint32_t)atomic_get(&raw_collection_session)) {
			k_spin_unlock(&raw_request_lock, key);
			return true;
		}
		sys_put_be16(raw_sequence++, &buf[2]);

		/* Only reliable single-target collection retains ARQ history. */
		if (!connection_get_data_collection_batch()) {
			raw_ring_store(buf);
		}
		k_spin_unlock(&raw_request_lock, key);

		int err = esb_write(buf, false, RAW_PACKET_SIZE);
		if (err != 0) {
			/* Batch mode intentionally drops FIFO/admission failures; all
			 * failed sends still yield before the next queued sample. */
			k_msleep(1);
		}
		return true;
	}

	return false;
}
#endif

bool connection_get_data_collection_batch(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return atomic_get(&data_collection_batch_active) != 0;
#else
	return false;
#endif
}

uint16_t connection_get_data_collection_batch_rate(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return data_collection_batch_rate_hz;
#else
	return 0;
#endif
}
