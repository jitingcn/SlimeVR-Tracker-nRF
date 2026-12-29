#include "frame_ledger.h"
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
#include "globals.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_SENSOR_TCAL_HEATED
#include "sensor/calibration/tcal_heated.h"
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "sensor/calibration/mag_common.h"
#endif
#include "connection.h"
#include "connection_internal.h"
#include "util.h"
#include "esb.h"
#include "relay.h"
#ifdef CONFIG_RELAY_LEDGER_TIMING
#include "relay_timing.h"
#endif
#include "network_ticks.h"
#include "sensor_data_snapshot.h"
#include "tracker_events.h"
#include "tdma.h"
#include "build_defines.h"
#include "hid.h"
#include "system/power_battery.h"
#include "system/watchdog.h"
#include "system/test_mode.h"
#include "system/esb_ota.h"
#include "system/led.h"
#if defined(CONFIG_TDMA_DIAGNOSTICS)
#include "radio_capture.h"
#endif

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>

static uint8_t tracker_id, batt, batt_v, sensor_temp, imu_id, mag_id, tracker_status;
static uint8_t tracker_svr_status = SVR_STATUS_OK;
static volatile uint32_t battery_generation, status_generation;
static uint32_t battery_accepted, status_accepted;
static sensor_data_snapshot_t sensor_data_snapshot;
#if defined(CONFIG_CONNECTION_RELAY)
static bool relay_native_test_requested;
#endif
static float sensor_last_q[4];
static bool sensor_ids_set = false; /* true after connection_update_sensor_ids() first called */
static K_SEM_DEFINE(connection_wake_sem, 0, 1);

static uint8_t packet_sequence = 0;
static atomic_t next_ping_deadline_ms = ATOMIC_INIT(0);
static atomic_t ping_server_phase_aligned = ATOMIC_INIT(0);
static uint32_t ping_interval_ms = PING_INTERVAL_MS;
static uint32_t ping_aligned_interval_ms;

#define PING_RESYNC_MIN_INTERVAL_MS 500
#define PING_QUEUE_RETRY_MS 50
#define PING_SERVER_PHASE_TOLERANCE_MS 2

static struct {
	atomic_t due;
	atomic_t attempts;
	atomic_t queue_ok;
	atomic_t queue_fail;
	atomic_t retry_deferred;
	atomic_t attempts_in_window;
	atomic_t attempts_rate_max;
	atomic_t window_started_ms;
} ping_sched_stats;
static atomic_t ping_resync_requested;

static uint32_t ping_phase_ms(uint32_t interval_ms)
{
	if (interval_ms == 0) {
		return 0;
	}
	return ((uint32_t)(tracker_id % TDMA_MAX_TRACKERS) * interval_ms) / TDMA_MAX_TRACKERS;
}

static uint32_t ping_next_periodic_deadline(uint32_t previous_deadline, uint32_t now, uint32_t interval_ms)
{
	uint32_t next = previous_deadline + interval_ms;
	if ((int32_t)(next - now) <= 0) {
		next = now + interval_ms;
	}
	return next;
}

static uint32_t ping_server_phase_delay_ms(uint32_t interval_ms)
{
	struct esb_network_clock clock;
	if (interval_ms == 0 || !esb_get_network_clock(&clock)) {
		return 0;
	}

	uint32_t interval_ticks = net_ticks_from_ms_near32(interval_ms);
	uint32_t phase_ticks
		= net_ticks_from_ms_near32(ping_phase_ms(interval_ms));
	uint32_t server_phase_ticks = clock.receiver_ticks % interval_ticks;
	uint32_t delay_ticks = phase_ticks >= server_phase_ticks ? phase_ticks - server_phase_ticks
											  : interval_ticks - server_phase_ticks + phase_ticks;
	uint32_t delay_ms = net_ticks_to_ms_ceil32(delay_ticks);
	if (delay_ms <= PING_SERVER_PHASE_TOLERANCE_MS) {
		delay_ms += interval_ms;
	}
	return delay_ms;
}

static void ping_stats_attempt(uint32_t now)
{
	uint32_t window_started_ms = (uint32_t)atomic_get(&ping_sched_stats.window_started_ms);
	if (window_started_ms == 0) {
		atomic_set(&ping_sched_stats.window_started_ms, (atomic_val_t)now);
	} else if (now - window_started_ms >= 1000) {
		uint32_t attempts = (uint32_t)atomic_set(&ping_sched_stats.attempts_in_window, 0);
		uint32_t max_rate = (uint32_t)atomic_get(&ping_sched_stats.attempts_rate_max);
		if (attempts > max_rate) {
			atomic_set(&ping_sched_stats.attempts_rate_max, (atomic_val_t)attempts);
		}
		atomic_set(&ping_sched_stats.window_started_ms, (atomic_val_t)now);
	}
	atomic_inc(&ping_sched_stats.attempts_in_window);
}

void connection_request_ping_resync(void)
{
	/* Called from ESB event context. The connection thread owns the deadline. */
	atomic_set(&ping_resync_requested, 1);
	atomic_set(&ping_server_phase_aligned, 0);
	ping_aligned_interval_ms = 0;
	atomic_set(&next_ping_deadline_ms, (atomic_val_t)k_uptime_get_32());
	connection_request_info_burst();
	connection_signal_wake();
}

void connection_print_ping_stats(void)
{
	uint32_t attempts_in_window = (uint32_t)atomic_get(&ping_sched_stats.attempts_in_window);
	uint32_t max_rate = (uint32_t)atomic_get(&ping_sched_stats.attempts_rate_max);
	if (attempts_in_window > max_rate) {
		max_rate = attempts_in_window;
	}
	printk(
		"PING SCHED due=%u attempt=%u queue_ok=%u queue_fail=%u retry_deferred=%u rate_max=%u/s next_ms=%u phase_ms=%u aligned=%u resync_pending=%u\n",
		(uint32_t)atomic_get(&ping_sched_stats.due),
		(uint32_t)atomic_get(&ping_sched_stats.attempts),
		(uint32_t)atomic_get(&ping_sched_stats.queue_ok),
		(uint32_t)atomic_get(&ping_sched_stats.queue_fail),
		(uint32_t)atomic_get(&ping_sched_stats.retry_deferred),
		max_rate,
		(uint32_t)atomic_get(&next_ping_deadline_ms),
		ping_phase_ms(get_ping_interval_ms()),
		(uint32_t)atomic_get(&ping_server_phase_aligned),
		(uint32_t)atomic_get(&ping_resync_requested)
	);
}

LOG_MODULE_REGISTER(connection, LOG_LEVEL_INF);

#ifndef CONFIG_CONNECTION_ENABLE_ACK
static bool no_ack = true;
#else
static bool no_ack = false;
#endif

uint32_t get_ping_interval_ms(void)
{
	return ping_interval_ms + esb_get_ping_backoff_ms();
}

static void connection_thread(void);
K_THREAD_DEFINE(connection_thread_id, 2048, connection_thread, NULL, NULL, NULL, CONNECTION_THREAD_PRIORITY, K_FP_REGS, 0);

uint8_t connection_get_id(void)
{
	return tracker_id;
}

void connection_set_id(uint8_t id)
{
	tracker_id = id;
	atomic_set(&ping_server_phase_aligned, 0);
	ping_aligned_interval_ms = 0;
	atomic_set(
		&next_ping_deadline_ms,
		(atomic_val_t)(k_uptime_get_32() + ping_phase_ms(PING_INTERVAL_MS))
	);
	tdma_init(id);
}

enum sub_packet_type {
	SUB_PACKET_INFO = 0,
	SUB_PACKET_QUAT_ACCEL = 1,
	SUB_PACKET_COMPACT_QUAT = 2,
	SUB_PACKET_STATUS = 3,
	SUB_PACKET_QUAT_MAG = 4,
	SUB_PACKET_RUNTIME = 5,
};

/*
 * Sub-packet data sizes (payload only, excluding type byte).
 * These define how much data each sub-packet type contributes
 * when embedded inside a composite packet.
 */
#define SUB_DATA_LEN_INFO 13    /* type 0: batt..patch (no rssi) */
#define SUB_DATA_LEN_QUAT 14    /* type 1: q0-q3 + a0-a2 */
#define SUB_DATA_LEN_COMPACT 13 /* type 2: batt+temp+q_buf+a (no rssi) */
#define SUB_DATA_LEN_STATUS 2   /* type 3: svr_stat + status */
#define SUB_DATA_LEN_MAG 14     /* type 4: q0-q3 + m0-m2 */
#define SUB_DATA_LEN_RUNTIME 8  /* type 5: remaining runtime estimate */

static void fill_battery(uint8_t *buf)
{
	unsigned key = irq_lock();
	buf[0] = batt;
	buf[1] = batt_v;
	irq_unlock(key);
}

/* Fill sub-packet payload (without type/id prefix) into buf, return bytes written */
static int fill_sub_info(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	fill_battery(buf);
	buf[2] = sensor_temp;
	buf[3] = FW_BOARD;
	buf[4] = FW_MCU;
#if defined(CONFIG_CONNECTION_RELAY)
	/* The receiver strips capabilities before forwarding INFO to HID. */
	buf[5] = relay_info_caps() | (relay_native_test_requested ? RELAY_CAP_NATIVE_TEST : 0U);
#else
	buf[5] = 0; /* resv */
#endif
	buf[6] = imu_id;
	buf[7] = mag_id;
	sys_put_le16(((BUILD_YEAR - 2020) & 127) << 9 | (BUILD_MONTH & 15) << 5 | (BUILD_DAY & 31), &buf[8]);
	buf[10] = FW_VERSION_MAJOR & 255;
	buf[11] = FW_VERSION_MINOR & 255;
	buf[12] = FW_VERSION_PATCH & 255;
	return SUB_DATA_LEN_INFO;
}

static int fill_sub_quat_accel(uint8_t *buf, const sensor_data_capture_t *capture)
{
	sys_put_le16(TO_FIXED_15(capture->q[1]), &buf[0]);
	sys_put_le16(TO_FIXED_15(capture->q[2]), &buf[2]);
	sys_put_le16(TO_FIXED_15(capture->q[3]), &buf[4]);
	sys_put_le16(TO_FIXED_15(capture->q[0]), &buf[6]);
	sys_put_le16(TO_FIXED_7(capture->a[0]), &buf[8]);
	sys_put_le16(TO_FIXED_7(capture->a[1]), &buf[10]);
	sys_put_le16(TO_FIXED_7(capture->a[2]), &buf[12]);
	return SUB_DATA_LEN_QUAT;
}

static int fill_sub_compact_quat(uint8_t *buf, const sensor_data_capture_t *capture)
{
	fill_battery(buf);
	buf[2] = sensor_temp;
	float v[3] = {0};
	q_fem(capture->q, v);
	for (int i = 0; i < 3; i++) {
		v[i] = (v[i] + 1) / 2;
	}
	uint16_t v_buf[3]
		= {SATURATE_UINT10((1 << 10) * v[0]), SATURATE_UINT11((1 << 11) * v[1]), SATURATE_UINT11((1 << 11) * v[2])};
	uint32_t q_buf = (uint32_t)v_buf[0] | ((uint32_t)v_buf[1] << 10) | ((uint32_t)v_buf[2] << 21);
	sys_put_le32(q_buf, &buf[3]);
	sys_put_le16(TO_FIXED_7(capture->a[0]), &buf[7]);
	sys_put_le16(TO_FIXED_7(capture->a[1]), &buf[9]);
	sys_put_le16(TO_FIXED_7(capture->a[2]), &buf[11]);
	return SUB_DATA_LEN_COMPACT;
}

static int fill_sub_status(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	unsigned key = irq_lock();
	buf[0] = tracker_svr_status;
	buf[1] = tracker_status;
	irq_unlock(key);
	return SUB_DATA_LEN_STATUS;
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static int fill_sub_mag(uint8_t *buf, const sensor_data_capture_t *capture)
{
	sys_put_le16(TO_FIXED_15(capture->q[1]), &buf[0]);
	sys_put_le16(TO_FIXED_15(capture->q[2]), &buf[2]);
	sys_put_le16(TO_FIXED_15(capture->q[3]), &buf[4]);
	sys_put_le16(TO_FIXED_15(capture->q[0]), &buf[6]);
	sys_put_le16(TO_FIXED_10(capture->m[0]), &buf[8]);
	sys_put_le16(TO_FIXED_10(capture->m[1]), &buf[10]);
	sys_put_le16(TO_FIXED_10(capture->m[2]), &buf[12]);
	return SUB_DATA_LEN_MAG;
}
#endif

static int fill_sub_runtime(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	uint64_t runtime_us = power_battery_runtime_us();
	memcpy(buf, &runtime_us, sizeof(runtime_us));
	return SUB_DATA_LEN_RUNTIME;
}

struct composite_builder {
	int64_t stamp;
	int64_t *last_times[5];
	struct tracker_event_tx event;
	uint8_t types[5];
	uint8_t sub_max; /* sub-packet bytes; relay lowers it to the slot's payload cap - 4 */
	uint8_t n;
	uint8_t used;
	bool has_event, event_checked;
};

typedef int (*sub_fill_fn)(uint8_t *buf, const sensor_data_capture_t *capture);

struct sub_packet_desc {
	uint8_t data_len;
	bool pad_byte15; /* normal 16-byte packet: force data[15]=0 after fill */
	uint8_t streams;
	sub_fill_fn fill;
};

static const struct sub_packet_desc sub_packet_table[] = {
	[SUB_PACKET_INFO] = {SUB_DATA_LEN_INFO, true, 0, fill_sub_info},
	[SUB_PACKET_QUAT_ACCEL] = {SUB_DATA_LEN_QUAT, false, SENSOR_STREAM_QA, fill_sub_quat_accel},
	[SUB_PACKET_COMPACT_QUAT] = {SUB_DATA_LEN_COMPACT, true, SENSOR_STREAM_QA, fill_sub_compact_quat},
	[SUB_PACKET_STATUS] = {SUB_DATA_LEN_STATUS, true, 0, fill_sub_status},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	[SUB_PACKET_QUAT_MAG] = {SUB_DATA_LEN_MAG, false, SENSOR_STREAM_M, fill_sub_mag},
#endif
	[SUB_PACKET_RUNTIME] = {SUB_DATA_LEN_RUNTIME, true, 0, fill_sub_runtime},
};

static const struct sub_packet_desc *sub_packet_get(uint8_t type)
{
	if (type >= ARRAY_SIZE(sub_packet_table) || sub_packet_table[type].fill == NULL) {
		return NULL;
	}
	return &sub_packet_table[type];
}

static int sub_data_len(uint8_t type)
{
	const struct sub_packet_desc *d = sub_packet_get(type);
	return d ? d->data_len : 0;
}

static bool connection_hid_output_ready(void)
{
#if CONFIG_CONNECTION_OVER_HID
	return get_status(SYS_STATUS_USB_CONNECTED);
#else
	return false;
#endif
}

static void fill_normal_packet(uint8_t type, uint8_t data[16], const sensor_data_capture_t *capture)
{
	memset(data, 0, 16);
	const struct sub_packet_desc *d = sub_packet_get(type);
	data[0] = type;
	data[1] = tracker_id;
	d->fill(&data[2], capture);
	if (d->pad_byte15) {
		data[15] = 0;
	}
}

#if CONFIG_CONNECTION_OVER_HID
static bool connection_hid_write_normal(const uint8_t data[16])
{
	if (data[0] != SUB_PACKET_INFO) {
		return hid_write_packet_n(data);
	}
	uint8_t info[16];
	memcpy(info, data, sizeof(info));
	info[RELAY_INFO_CAPS_INDEX] = 0;
	return hid_write_packet_n(info);
}

static uint8_t write_hid_composite_as_normal_packets(const uint8_t *encoded, int business_count)
{
	uint8_t accepted = 0;
	int pos = 3;
	for (int i = 0; i < business_count; i++) {
		uint8_t type = encoded[pos++];
		const struct sub_packet_desc *d = sub_packet_get(type);
		uint8_t data[16] = {0};
		data[0] = type;
		data[1] = encoded[1];
		memcpy(&data[2], &encoded[pos], d->data_len);
		if (d->pad_byte15) {
			data[15] = 0;
		}
		if (connection_hid_output_ready() && connection_hid_write_normal(data)) {
			accepted |= (uint8_t)(1u << type);
		}
		pos += d->data_len;
	}
	return accepted;
}
#endif

static uint8_t get_server_constant_imu_id(int id)
{
	switch (id)
	{
	case IMU_BMI160:
		return SVR_IMU_BMI160;
	case IMU_BMI270:
		return SVR_IMU_BMI270;
	case IMU_BMI323:
		return 0;
	case IMU_MPU6050:
		return SVR_IMU_MPU6050;
	case IMU_MPU6500:
		return SVR_IMU_MPU6500;
	case IMU_MPU9250:
		return SVR_IMU_MPU9250;
	case IMU_ICM20948:
		return SVR_IMU_ICM20948;
	case IMU_ICM42688:
		return SVR_IMU_ICM42688;
	case IMU_ICM42686:
		// currently just report as 42688 since it's close enough and doesn't have a server constant yet
		// todo: add a proper constant for it in the server and update this
		return SVR_IMU_ICM42688;
	case IMU_ICM45686:
		return SVR_IMU_ICM45686;
	case IMU_ICM45688:
		return SVR_IMU_ICM45686; // compatible with driver, but not really
	case IMU_ISM330IS:
		return 0;
	case IMU_LSM6DS3:
		return 0;
	case IMU_LSM6DSM:
		return SVR_IMU_LSM6DS3TRC;
	case IMU_LSM6DSR:
		return SVR_IMU_LSM6DSR;
	case IMU_LSM6DSO:
		return SVR_IMU_LSM6DSO;
	case IMU_LSM6DST:
		return 0;
	case IMU_LSM6DSV:
		return SVR_IMU_LSM6DSV;
	case IMU_ISM330BX:
		return SVR_IMU_ISM330BX;
	case IMU_ICM56686:
		return SVR_IMU_ICM56686;
	default:
		return SVR_IMU_UNKNOWN;
	}
}

static uint8_t get_server_constant_mag_id(int id)
{
	if (id < 0)
		return SVR_MAG_STATUS_NOT_SUPPORTED;
	return sensor_get_mag_enabled() ? SVR_MAG_STATUS_ENABLED : SVR_MAG_STATUS_DISABLED;
}

static uint8_t get_server_constant_tracker_status(int status)
{
	if (status & (SYS_STATUS_SENSOR_ERROR | SYS_STATUS_SYSTEM_ERROR))
		return SVR_STATUS_ERROR;
	return SVR_STATUS_OK;
}

void connection_update_sensor_ids(int imu, int mag)
{
	imu_id = get_server_constant_imu_id(imu);
	mag_id = get_server_constant_mag_id(mag);
	sensor_ids_set = true;
	connection_request_info_burst();
	connection_signal_wake();
}

void connection_update_sensor_data(float *q, float *a)
{
	// Reject non-finite quaternions to prevent sending invalid data to server
	if (!v_finite(q, 4)) {
		LOG_WRN("Rejected non-finite quaternion");
		return;
	}

	float safe_a[3] = {0};
	if (v_finite(a, 3)) {
		memcpy(safe_a, a, sizeof(safe_a));
	}

	bool precise = q_epsilon(q, sensor_last_q, 0.005f);
	memcpy(sensor_last_q, q, sizeof(sensor_last_q));
#ifdef CONFIG_RELAY_PRODUCER_DIAGNOSTICS
	sensor_data_snapshot_publish_qa(&sensor_data_snapshot, q, safe_a, precise, k_uptime_get_32());
#else
	sensor_data_snapshot_publish_qa(&sensor_data_snapshot, q, safe_a, precise, 0);
#endif
	connection_signal_wake();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static int64_t last_mag_time = 0;
static atomic_t last_mag_sent_ms32 = ATOMIC_INIT(-100);
static bool connection_pose_paced(void);
static bool connection_rest_pacing(void);
static int connection_mag_interval_ms(bool resting);

void connection_update_sensor_mag(float *m)
{
	if (!v_finite(m, 3)) {
		return;
	}
	sensor_data_snapshot_publish_m(&sensor_data_snapshot, m);
}

void connection_notify_mag_if_due(void)
{
	if (connection_pose_paced() || !sensor_data_snapshot_m_pending(&sensor_data_snapshot)) {
		return;
	}
	int32_t age = (int32_t)(k_uptime_get_32() - (uint32_t)atomic_get(&last_mag_sent_ms32));
	if (age >= connection_mag_interval_ms(true)
	    || (age >= connection_mag_interval_ms(false) && !connection_rest_pacing())) {
		connection_signal_wake();
	}
}
#endif

void connection_update_sensor_temp(float temp)
{
	if (!v_finite(&temp, 1)) {
		return;
	}
	// sensor_temp == zero means no data
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (sensor_get_mag_available() && sensor_get_mag_enabled()) {
		// temp hack to display fusion mag disturbance detection status
		if (sensor_fusion_get_mag_dist_detected()) {
			if (temp < 38.5f) { // assume normal operating should be below 38.5C
				temp
					= -temp; // invert temp to indicate mag disturbance, negative means disturbed, positive means normal
			}
		}
	}
#endif
	if (temp < -38.5f) {
		sensor_temp = 1;
	} else if (temp > 88.5f) {
		sensor_temp = 255;
	} else {
		sensor_temp = (uint8_t)((temp - 25) * 2 + 128.5f); // -38.5 - +88.5 -> 1-255
	}
}

// format for packet send
void connection_update_battery(
	bool battery_available,
	bool plugged,
	bool charging,
	bool charged,
	uint32_t battery_pptt,
	int battery_mV
)
{
	static bool was_plugged, was_charging, was_charged;
	uint8_t level = 0, voltage = 0;
	if (battery_available) {
		level = charged ? 255 : (battery_pptt / 100) | 0x80;
		if (plugged) {
			battery_mV = MAX(battery_mV, 4310); // Server charging indicator
		}
		voltage = CLAMP(battery_mV / 10 - 245, 0, 255);
	}

	unsigned key = irq_lock();
	bool changed = battery_available != ((batt & 0x80) != 0) || plugged != was_plugged
		|| charging != was_charging || charged != was_charged || voltage != batt_v;
	was_plugged = plugged;
	was_charging = charging;
	was_charged = charged;
	batt = level;
	batt_v = voltage;
	if (changed) {
		battery_generation++;
	}
	irq_unlock(key);
	if (changed) {
		connection_signal_wake();
	}
}

void connection_update_status(int status)
{
	if (tracker_status != status) {
		tracker_status = status;
		tracker_svr_status = get_server_constant_tracker_status(status);
		status_generation++;
	}
}

//|b0      |b1      |b2      |b3      |b4      |b5      |b6      |b7      |b8      |b9
//|b10     |b11     |b12     |b13     |b14     |b15     | |type    |id      |packet data
//| |0       |id      |batt    |batt_v  |temp    |brd_id  |mcu_id  |resv    |imu_id
//|mag_id  |fw_date          |major   |minor   |patch   |rssi    | |1       |id      |q0
//|q1               |q2               |q3               |a0               |a1 |a2 | |2
//|id      |batt    |batt_v  |temp    |q_buf                              |a0 |a1 |a2
//|rssi    | |3      |id      |svr_stat|status  |resv |rssi    |
//| |4      |id      |q0               |q1               |q2               |q3               |m0 |m1 |m2 |
//| |5      |id      |runtime (uint64, us)                              |resv              |rssi |

#define INFO_INTERVAL_MS 1000
#define INFO_BURST_INTERVAL_MS 150
#define INFO_BURST_COUNT 5
static atomic_t info_burst_remaining = ATOMIC_INIT(INFO_BURST_COUNT);

void connection_request_info_burst(void)
{
	atomic_set(&info_burst_remaining, INFO_BURST_COUNT);
}

static bool connection_rest_pacing(void)
{
	if (!sensor_rest_confirmed() || !esb_ready()
	    || get_status(SYS_STATUS_CONNECTION_ERROR | SYS_STATUS_CALIBRATION_RUNNING)
	    || esb_ota_is_active() || connection_get_ota_suppressed()) {
		return false;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (sensor_manual_mag_collecting()) {
		return false;
	}
#endif
#if CONFIG_SENSOR_USE_TCAL
	if (sensor_tcal_get_auto_calibration()) {
		return false;
	}
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	if (sensor_tcal_heated_busy()) {
		return false;
	}
#endif
	return esb_link_state() == LINK_HEALTHY;
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static int connection_mag_interval_ms(bool resting)
{
	return resting ? 1000 : 100;
}
#endif

struct telemetry_pacing {
	int info_ms, status_ms, runtime_ms;
};

static struct telemetry_pacing connection_telemetry_pacing(bool resting)
{
	int period = resting ? 5000 : INFO_INTERVAL_MS;
	return (struct telemetry_pacing){
		.info_ms = atomic_get(&info_burst_remaining) > 0 ? INFO_BURST_INTERVAL_MS
			: resting && battery_generation != battery_accepted ? 0 : period,
		.status_ms = resting && status_generation != status_accepted ? 0 : period,
		.runtime_ms = period,
	};
}

#define COMPOSITE_LOOKAHEAD_MS 10

static bool telemetry_soon(int64_t remaining, bool resting_pose)
{
	return resting_pose ? remaining <= 500 : remaining < COMPOSITE_LOOKAHEAD_MS;
}

static int64_t last_info_time = 0;
static int64_t last_status_time = 0;
static int64_t last_runtime_time = 0;

static struct k_spinlock ota_suppress_lock;
static bool ota_suppressed; /* Reduce poll rate during parallel OTA */
static int64_t ota_suppress_start_time; /* Timestamp when suppress was enabled */
#define OTA_SUPPRESS_TIMEOUT_MS (10 * 60 * 1000)

void connection_feedback_maintenance_update(void)
{
	bool active = connection_get_data_collection() || connection_get_data_collection_batch()
		|| sensor_diagnostics_maintenance_active();
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	active = active || radio_capture_user_active();
#endif
	led_maintenance_publish(LED_OWNER_SENSOR, active);
}

void connection_set_ota_suppressed(bool suppressed)
{
	k_spinlock_key_t key = k_spin_lock(&ota_suppress_lock);
	ota_suppressed = suppressed;
	ota_suppress_start_time = suppressed ? k_uptime_get() : 0;
	k_spin_unlock(&ota_suppress_lock, key);
	LOG_INF("OTA suppression %s", suppressed ? "ENABLED (slow poll)" : "DISABLED (normal poll)");
}

bool connection_get_ota_suppressed(void)
{
	k_spinlock_key_t key = k_spin_lock(&ota_suppress_lock);
	bool suppressed = ota_suppressed;
	k_spin_unlock(&ota_suppress_lock, key);
	return suppressed;
}

static bool connection_ota_suppression_active(int64_t now)
{
	k_spinlock_key_t key = k_spin_lock(&ota_suppress_lock);
	bool expired = ota_suppressed && ota_suppress_start_time > 0
		&& now - ota_suppress_start_time > OTA_SUPPRESS_TIMEOUT_MS;
	if (expired) {
		ota_suppressed = false;
		ota_suppress_start_time = 0;
	}
	bool suppressed = ota_suppressed;
	k_spin_unlock(&ota_suppress_lock, key);
	if (expired) {
		LOG_WRN("OTA suppress timeout, auto-unsuppressing");
		LOG_INF("OTA suppression DISABLED (normal poll)");
	}
	return suppressed;
}

/* Native tests use local microseconds; private tests select from network
 * slot targets. A transport change starts a new schedule, with no old debt. */
static struct {
	uint64_t next_due_us;
	uint32_t next_due_tick;
	uint32_t remainder;
	uint16_t tps;
	uint8_t epoch;
	bool stream;
	bool active;
	bool pose_after_event;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	bool mag_turn;
#endif
} test_rate_schedule;
static uint64_t test_wake_delay_us;
static bool test_wake_delay_valid;

static void test_rate_select_transport(bool stream, bool active)
{
	if (stream != test_rate_schedule.stream || active != test_rate_schedule.active) {
		memset(&test_rate_schedule, 0, sizeof(test_rate_schedule));
		test_rate_schedule.stream = stream;
		test_rate_schedule.active = active;
	}
}

#if defined(CONFIG_CONNECTION_RELAY)
static void connection_update_native_test_request(bool active, int64_t now)
{
	static uint16_t previous_tps;
	uint16_t tps = active ? test_mode_get_target_tps() : 0;
	if (active && tps == 0) {
		tps = 1000U / TEST_MODE_MIN_SEND_INTERVAL_MS;
	}

	/* Keep the request set in native mode; clearing it there would keep
	 * restaging the private layout. Bootstrap geometry alone is not a grant. */
	bool requested = tps == previous_tps && relay_native_test_requested;
	if (!requested && tps && tdma_profile_get()
	    && tps < relay_geometry_current()->tps && esb_layout_granted()) {
		requested = true;
	}
	previous_tps = tps;
	if (relay_native_test_requested != requested) {
		relay_native_test_requested = requested;
		connection_request_info_burst();
		last_info_time = now - INFO_BURST_INTERVAL_MS;
	}
}
#endif

static bool connection_pose_paced(void)
{
	return test_mode_get() || connection_get_data_collection()
		|| connection_get_data_collection_batch();
}

/* Leave most of the batch airtime to raw data. */
#define DC_BATCH_FUSION_TPS 10U

static uint16_t connection_pose_rate_tps(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	if (connection_get_data_collection_batch()) {
		return test_mode_clamp_tps(DC_BATCH_FUSION_TPS);
	}
#endif
	uint16_t test_tps = test_mode_effective_tps();
#if CONFIG_CONNECTION_RAW_COLLECTION
	if (!test_tps && connection_get_data_collection()) {
		return test_mode_clamp_tps(0);
	}
#endif
	return test_tps;
}

int connection_pose_min_send_interval_ms(void)
{
	uint16_t tps = connection_pose_rate_tps();
	return tps ? (1000U + tps / 2U) / tps : 500U;
}

static void test_rate_schedule_sync(uint64_t now_us)
{
	uint16_t tps = connection_pose_rate_tps();
	if (tps == 0) {
		test_rate_schedule.tps = 0;
		return;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (test_rate_schedule.tps == 0) {
		test_rate_schedule.mag_turn = false;
	}
#endif
	if (test_rate_schedule.tps != tps || test_rate_schedule.next_due_us == 0
		|| test_rate_schedule.next_due_us + 1000000ULL < now_us) {
		test_rate_schedule.tps = tps;
		test_rate_schedule.next_due_us = now_us;
		test_rate_schedule.remainder = 0;
	}
}

static bool test_rate_due(uint64_t now_us)
{
	test_rate_schedule_sync(now_us);
	return test_rate_schedule.tps != 0 && now_us >= test_rate_schedule.next_due_us;
}

static uint32_t test_rate_step(uint32_t ticks_per_second)
{
	uint16_t tps = test_rate_schedule.tps;
	uint32_t step = ticks_per_second / tps;
	test_rate_schedule.remainder += ticks_per_second % tps;
	if (test_rate_schedule.remainder >= tps) {
		step++;
		test_rate_schedule.remainder -= tps;
	}
	return step;
}

static void test_rate_advance(uint64_t now_us)
{
	uint16_t tps = test_rate_schedule.tps;
	if (tps == 0) {
		return;
	}
	do {
		test_rate_schedule.next_due_us += test_rate_step(1000000U);
	} while (test_rate_schedule.next_due_us <= now_us);
}

static bool test_rate_stream_due(uint32_t target, uint8_t epoch)
{
	uint16_t tps = test_mode_effective_tps();
	if (tps >= relay_geometry_current()->tps) {
		/* A count-matched test takes every grant, even on a stretched frame. */
		test_rate_schedule.tps = 0;
		return true;
	}
	if (tps == 0) {
		return false;
	}

	int32_t late = (int32_t)(target - test_rate_schedule.next_due_tick);
	if (test_rate_schedule.tps != tps || test_rate_schedule.epoch != epoch
	    || late > 32768 || late < -32768) {
		test_rate_schedule.tps = tps;
		test_rate_schedule.epoch = epoch;
		test_rate_schedule.remainder = 0;
		test_rate_schedule.next_due_tick = target;
		return true;
	}
	return late >= 0;
}

static void test_rate_stream_advance(uint32_t target)
{
	if (test_rate_schedule.tps != 0) {
		do {
			test_rate_schedule.next_due_tick += test_rate_step(32768U);
		} while ((int32_t)(target - test_rate_schedule.next_due_tick) >= 0);
	}
}

static uint64_t test_rate_delay_us(uint64_t now_us)
{
	test_rate_schedule_sync(now_us);
	return test_rate_schedule.next_due_us > now_us
		? test_rate_schedule.next_due_us - now_us : 0;
}

/* Max sub-packet payload in a composite: ESB_MAX_PAYLOAD_LEN - 3 (header) - 1 (sequence) */
#if defined(CONFIG_CONNECTION_RELAY)
/* Every ordinary composite must fit as a record in a relay-only bundle.
 * A deferred event or metadata record remains pending for another packet. */
#define COMPOSITE_MAX_SUB_DATA (MIN(ESB_MAX_PAYLOAD_LEN, RELAY_RECORD_MAX_LEN) - 4)
#else
#define COMPOSITE_MAX_SUB_DATA (ESB_MAX_PAYLOAD_LEN - 4)
#endif

static void composite_builder_reset(struct composite_builder *builder)
{
	builder->sub_max = COMPOSITE_MAX_SUB_DATA;
	builder->n = 0;
	builder->used = 0;
	builder->has_event = false;
	builder->event_checked = false;
	builder->event.token = 0;
	memset(builder->last_times, 0, sizeof(builder->last_times));
}

/*
 * Try to append a sub-packet type to the pending composite list.
 * Returns true if it fits within COMPOSITE_MAX_SUB_DATA.
 */
static bool composite_try_add(struct composite_builder *builder, uint8_t type)
{
	int need = 1 + sub_data_len(type); /* 1 for type byte + data */
	if (!sub_packet_get(type) || builder->n >= ARRAY_SIZE(builder->types)
		|| builder->used + need > builder->sub_max) {
		return false;
	}
	builder->types[builder->n] = type;
	builder->n++;
	builder->used += need;
	return true;
}

static bool
composite_try_add_due(struct composite_builder *builder, uint8_t type, bool wanted, int64_t *last_time, int64_t now)
{
	if (!wanted) {
		return false;
	}
	if (!composite_try_add(builder, type)) {
		return false;
	}
	builder->last_times[builder->n - 1] = last_time;
	builder->stamp = now;
	return true;
}

static uint8_t composite_type_mask(const struct composite_builder *builder)
{
	uint8_t types = 0;
	for (uint8_t i = 0; i < builder->n; i++) {
		types |= (uint8_t)(1u << builder->types[i]);
	}
	return types;
}

/* Apply deferred low-frequency last-sent timestamps once the packet that
 * carries them was actually queued; a failed send must leave them unchanged
 * so the data is retried. */
static void composite_commit_timestamps(const struct composite_builder *builder, uint8_t accepted)
{
	for (uint8_t i = 0; i < builder->n; i++) {
		if ((accepted & (1u << builder->types[i])) && builder->last_times[i]) {
			*builder->last_times[i] = builder->stamp;
		}
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (accepted & (1u << SUB_PACKET_QUAT_MAG)) {
		atomic_set(&last_mag_sent_ms32, (atomic_val_t)(uint32_t)builder->stamp);
	}
#endif
	if (accepted & (1u << SUB_PACKET_INFO)) {
		atomic_val_t rem = atomic_get(&info_burst_remaining);
		while (rem > 0 && !atomic_cas(&info_burst_remaining, rem, rem - 1)) {
			rem = atomic_get(&info_burst_remaining);
		}
	}
}

/* Avoid the compact quaternion's transcendental encoding when relay has room
 * for the ordinary pose plus info. D10 still needs the compact representation. */
static uint8_t composite_pose_type(const struct composite_builder *builder,
                                  bool precise, bool info_wanted, bool stream)
{
	bool full_fits = builder->sub_max >= SUB_DATA_LEN_QUAT + SUB_DATA_LEN_INFO + 2U;
	return info_wanted && (stream ? !full_fits : !precise)
		? SUB_PACKET_COMPACT_QUAT : SUB_PACKET_QUAT_ACCEL;
}

/* Selection scans pending event queues. Do it before the fresh-pose wake;
 * reserve no payload bytes until the completed pose builder proves it fits. */
static void composite_prepare_event(struct composite_builder *builder)
{
	builder->event_checked = true;
	builder->event.token = 0;
	if (esb_ready() && !esb_ota_is_active() && !get_status(SYS_STATUS_CONNECTION_ERROR)) {
		if (!tracker_events_select(k_uptime_get_32(), tracker_id, &builder->event)) {
			builder->event.token = 0;
		}
	}
}

static uint8_t send_composite_or_single(struct composite_builder *builder, const sensor_data_capture_t *capture,
                                      uint32_t ledger_tick, struct esb_source_guard *source,
                                      bool radio_ready)
{
	if (builder->n <= 0 || builder->n > ARRAY_SIZE(builder->types)) {
		return 0;
	}
	int business_len = 0;
	for (int i = 0; i < builder->n; i++) {
		const struct sub_packet_desc *d = sub_packet_get(builder->types[i]);
		if (!d) {
			return 0;
		}
		business_len += 1 + d->data_len;
	}
	if (business_len + (builder->has_event ? 16 : 0) > builder->sub_max) {
		return 0;
	}

	bool radio_selected = radio_ready && esb_ready();
	if (source && !radio_selected) {
		esb_source_end(source);
		return 0;
	}
	if (!radio_selected && !connection_hid_output_ready()) {
		return 0;
	}
	if (radio_selected && !builder->has_event && business_len + 16 <= builder->sub_max
		&& !esb_ota_is_active() && !get_status(SYS_STATUS_CONNECTION_ERROR)) {
		if (!builder->event_checked) {
			composite_prepare_event(builder);
		}
		builder->has_event = builder->event.token != 0;
	}

#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_source_encode_cycles = relay_cycle_now();
#endif
	/* A publication during encoding or admission must survive this receipt. */
	uint32_t battery_sent = battery_generation, status_sent = status_generation;
	uint8_t buf[ESB_MAX_PAYLOAD_LEN];
	bool composite = builder->n > 1 || builder->has_event;
	int pos;
	if (composite) {
		pos = 0;
		buf[pos++] = ESB_COMPOSITE_TYPE;
		buf[pos++] = tracker_id;
		buf[pos++] = (uint8_t)(builder->n + builder->has_event);
		for (int i = 0; i < builder->n; i++) {
			const struct sub_packet_desc *d = sub_packet_get(builder->types[i]);
			buf[pos++] = builder->types[i];
			pos += d->fill(&buf[pos], capture);
		}
		if (builder->has_event) {
			buf[pos++] = TRACKER_EVENT_ESB_TYPE;
			memcpy(&buf[pos], &builder->event.packet[2], 15);
			pos += 15;
		}
	} else {
		fill_normal_packet(builder->types[0], buf, capture);
		pos = 16;
	}
	buf[pos++] = packet_sequence;

	uint8_t accepted = 0;
	if (radio_selected) {
#ifdef CONFIG_RELAY_PRODUCER_DIAGNOSTICS
		static uint32_t attempted, queued, repeated, age_max;
		static uint64_t last_generation;
#endif
        /* Attribute the result to the selected source opportunity. Another
         * clock projection here consumes the short submission window. */
        (void)ledger_tick;
#ifdef CONFIG_RELAY_LEDGER_TIMING
		ledger_source_target_tick = ledger_tick;
		ledger_source_tx_start = -32768;
		ledger_source_write_cycles = relay_cycle_now();
#endif
        int err = source ? esb_source_write(source, buf, pos) : esb_write(buf, no_ack, pos);
#ifdef CONFIG_RELAY_FRAME_LEDGER
        relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE, err);
        relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_WAIT_LATE, ledger_source_wait_lateness);
#ifdef CONFIG_RELAY_LEDGER_TIMING
        if (ledger_tick) {
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_TX_START, ledger_source_tx_start);
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_BUILD_CYCLES,
                MIN(ledger_source_encode_cycles - ledger_source_wake_cycles, 32767U));
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_ENCODE_CYCLES,
                MIN(ledger_source_write_cycles - ledger_source_encode_cycles, 32767U));
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_ADMIT_CYCLES,
                MIN(ledger_source_admit_cycles - ledger_source_write_cycles, 32767U));
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_SETUP_CYCLES,
                MIN(ledger_source_setup_cycles - ledger_source_write_cycles, 32767U));
            if (ledger_source_wait_cycles)
                relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_WAIT_CYCLES,
                    MIN(ledger_source_wait_cycles - ledger_source_admit_cycles, 32767U));
            if (ledger_source_final_cycles)
                relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_FINAL_CYCLES,
                    MIN(ledger_source_final_cycles - ledger_source_wait_cycles, 32767U));
            if (ledger_source_start_cycles)
                relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_START_CYCLES,
                    MIN(ledger_source_start_cycles - ledger_source_wake_cycles, 32767U));
        }
#endif
        if (err == -EAGAIN) {
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_REFUSAL, ledger_source_refusal);
            relay_ledger_tick(ledger_tick, tracker_id, LEDGER_SOURCE_WINDOW, ledger_window_detail);
        }
#endif
#ifdef CONFIG_RELAY_PRODUCER_DIAGNOSTICS
		/* Producer accounting does not belong in the slot submission budget. */
		uint32_t age = k_uptime_get_32() - capture->qa_published_ms;
		if (age > age_max) {
			age_max = age;
		}
		repeated += capture->qa_generation == last_generation;
		last_generation = capture->qa_generation;
		attempted++;
		queued += err == 0;
		if (attempted % 1000U == 0) {
			LOG_INF("PRODUCER generation=%llu attempted=%u queued=%u repeat=%u age_max_ms=%u",
				capture->qa_generation, attempted, queued, repeated, age_max);
		}
#endif
		if (builder->has_event) {
			tracker_events_complete(builder->event.token, err == 0, k_uptime_get_32());
		}
		if (err != 0) {
			return 0;
		}
		packet_sequence++;
		accepted = composite_type_mask(builder);
#if CONFIG_CONNECTION_OVER_HID
		if (connection_hid_output_ready()) {
			if (composite) {
				write_hid_composite_as_normal_packets(buf, builder->n);
			} else {
				connection_hid_write_normal(buf);
			}
		}
#endif
	} else {
#if CONFIG_CONNECTION_OVER_HID
		if (composite) {
			accepted = write_hid_composite_as_normal_packets(buf, builder->n);
		} else if (connection_hid_write_normal(buf)) {
			accepted = (uint8_t)(1u << builder->types[0]);
		}
#endif
	}

	uint8_t accepted_streams = 0;
	for (int i = 0; i < builder->n; i++) {
		if (accepted & (1u << builder->types[i])) {
			accepted_streams |= sub_packet_get(builder->types[i])->streams;
		}
	}
	if (accepted_streams) {
		sensor_data_snapshot_commit(&sensor_data_snapshot, capture, accepted_streams);
	}
	if (accepted & (1u << SUB_PACKET_INFO)) {
		battery_accepted = battery_sent;
	}
	if (accepted & (1u << SUB_PACKET_STATUS)) {
		status_accepted = status_sent;
	}
	composite_commit_timestamps(builder, accepted);
	return accepted;
}

void connection_relay_wake(void)
{
	connection_signal_wake();
}

void connection_signal_wake(void)
{
	k_sem_give(&connection_wake_sem);
}

void connection_tracker_event_wake(void)
{
	connection_signal_wake();
}

/* True means an admission was attempted, not that the receiver received it. */
static bool connection_send_tracker_event(void)
{
	struct tracker_event_tx event;
	if (!esb_ready() || connection_pose_paced() || esb_ota_is_active()
		|| get_status(SYS_STATUS_CONNECTION_ERROR)
		|| !tracker_events_select(k_uptime_get_32(), tracker_id, &event)) {
		return false;
	}
	int err = esb_write(event.packet, true, sizeof(event.packet));
	tracker_events_complete(event.token, err == 0, k_uptime_get_32());
	if (err != 0) {
		/* The core defers another event attempt by at least 10ms. */
		k_msleep(1);
	}
	return true;
}

/* A packet refused by ESB admission is rebuilt from the live snapshot and
 * retried. Retrying a millisecond later is only useful while TDMA can still
 * admit soon: with receiver time missing or stale every attempt is refused
 * before the ESB FIFO, and that tight retry turned a receiver outage into
 * ~800 hopeless writes per second for as long as it lasted. */
#define SEND_RETRY_MS 1
#define SEND_RETRY_STALLED_MS 10

static uint32_t connection_send_retry_ms(void)
{
	return tdma_admission_stalled() ? SEND_RETRY_STALLED_MS : SEND_RETRY_MS;
}

static int64_t connection_next_deadline_ms(int64_t now)
{
	int64_t deadline = now + 1000; /* bounded fallback */

	uint32_t ping_deadline = (uint32_t)atomic_get(&next_ping_deadline_ms);
	uint32_t ping_window_delay_ms;
	if (esb_ready() && tdma_ping_wake_delay_ms(&ping_window_delay_ms)) {
		int64_t guarded_deadline = now + ping_window_delay_ms;
		if (guarded_deadline < deadline) {
			deadline = guarded_deadline;
		}
	} else if (esb_ready()) {
		/* Lift the modular deadline to the nearest epoch around now. */
		int64_t p_dl = now + (int32_t)(ping_deadline - (uint32_t)now);
		if (p_dl < deadline) {
			deadline = p_dl;
		}
	}
	test_wake_delay_valid = false;
	bool paced = connection_pose_paced();
	if (paced) {
		uint64_t now_us = k_ticks_to_us_near64(k_uptime_ticks());
		test_wake_delay_us = test_rate_delay_us(now_us);
		test_wake_delay_valid = true;
		int64_t t_dl = now + (int64_t)((test_wake_delay_us + 999ULL) / 1000ULL);
		if (t_dl < deadline) {
			deadline = t_dl;
		}
	}
	if (!paced) {
		/* Test mode only piggybacks events on scheduled poses. An already-due
		 * event cannot shorten that wait or it would keep this thread spinning. */
		if (esb_ready() && !esb_ota_is_active() && !get_status(SYS_STATUS_CONNECTION_ERROR)) {
			uint32_t event_deadline = tracker_events_deadline((uint32_t)now);
			if (event_deadline != UINT32_MAX) {
				int64_t e_dl = now + (int32_t)(event_deadline - (uint32_t)now);
				if (e_dl < deadline) {
					deadline = e_dl;
				}
			}
		}
		bool resting = connection_rest_pacing();
		struct telemetry_pacing pacing = connection_telemetry_pacing(resting);
#if CONFIG_SENSOR_USE_MAGNETOMETER
		if (sensor_data_snapshot_m_pending(&sensor_data_snapshot)) {
			int64_t m_dl = last_mag_time + connection_mag_interval_ms(resting);
			if (m_dl < deadline) {
				deadline = m_dl;
			}
		}
#endif
		if (sensor_ids_set) {
			int64_t i_dl = last_info_time + pacing.info_ms;
			if (i_dl < deadline) {
				deadline = i_dl;
			}
		}
		int64_t s_dl = last_status_time + pacing.status_ms;
		if (s_dl < deadline) {
			deadline = s_dl;
		}
		int64_t r_dl = last_runtime_time + pacing.runtime_ms;
		if (r_dl < deadline) {
			deadline = r_dl;
		}
	}
	return deadline;
}

static void connection_idle_wait(int64_t now)
{
	int64_t wait_ms = connection_next_deadline_ms(now) - now;
	if (wait_ms <= 0) {
		(void)k_sem_take(&connection_wake_sem, K_NO_WAIT);
		return;
	}
	if (wait_ms > 1000) {
		wait_ms = 1000;
	}
	if (test_wake_delay_valid) {
		uint64_t wait_us = (uint64_t)wait_ms * 1000ULL;
		if (test_wake_delay_us < wait_us) {
			wait_us = test_wake_delay_us;
		}
		(void)k_sem_take(&connection_wake_sem, K_USEC((uint32_t)wait_us));
		return;
	}
	(void)k_sem_take(&connection_wake_sem, K_MSEC(wait_ms));
}

static void ping_build(uint8_t ping[ESB_PING_LEN])
{
	memset(ping, 0, ESB_PING_LEN);
	ping[0] = ESB_PING_TYPE;
	ping[1] = connection_get_id();
	ping[7] = esb_get_ping_ack_flag();
	esb_get_ping_request_data(&ping[8]);
}

/* Zero means this iteration serviced PING; otherwise return its next wake delay. */
static uint32_t connection_service_ping(int64_t now)
{
	/* Synchronized operation derives the next PING directly from server
	 * frame time. The deterministic interval is always <=1 second and the
	 * following physical slot is reserved by every tracker. Startup and
	 * receiver-reset recovery retain the immediate unslotted path. */
	uint32_t effective_ping_interval_ms = get_ping_interval_ms();
	uint32_t ping_deadline = (uint32_t)atomic_get(&next_ping_deadline_ms);
	bool force_resync = atomic_cas(&ping_resync_requested, 1, 0);
	uint32_t ping_window_delay_ms = 0;
	bool guarded_schedule = !force_resync && tdma_ping_wake_delay_ms(&ping_window_delay_ms);
	if (guarded_schedule) {
		ping_deadline = (uint32_t)now + ping_window_delay_ms;
		ping_aligned_interval_ms = effective_ping_interval_ms;
		atomic_set(&ping_server_phase_aligned, 1);
	} else if (!force_resync) {
		if (ping_aligned_interval_ms != effective_ping_interval_ms) {
			atomic_set(&ping_server_phase_aligned, 0);
		}
		if (!atomic_get(&ping_server_phase_aligned)) {
			uint32_t phase_delay_ms = ping_server_phase_delay_ms(effective_ping_interval_ms);
			if (phase_delay_ms > 0) {
				ping_deadline = (uint32_t)now + phase_delay_ms;
				atomic_set(&next_ping_deadline_ms, (atomic_val_t)ping_deadline);
				ping_aligned_interval_ms = effective_ping_interval_ms;
				atomic_set(&ping_server_phase_aligned, 1);
			}
		}
	}

	bool ping_due = force_resync
		|| (guarded_schedule ? ping_window_delay_ms == 0
			: (int32_t)((uint32_t)now - ping_deadline) >= 0);
	if (ping_due) {
		uint8_t ping[ESB_PING_LEN];
		ping_build(ping);
		int err = esb_write_ping(ping, force_resync);
		if (err == -EAGAIN) {
			uint32_t retry_delay_ms = 0;
			if (tdma_ping_wake_delay_ms(&retry_delay_ms)) {
				atomic_set(&next_ping_deadline_ms, (atomic_val_t)((uint32_t)now + retry_delay_ms));
			}
			return 0;
		}
		atomic_inc(&ping_sched_stats.due);
		atomic_inc(&ping_sched_stats.attempts);
		ping_stats_attempt((uint32_t)now);
		if (!guarded_schedule) {
			ping_deadline = ping_next_periodic_deadline(
				ping_deadline, (uint32_t)now, effective_ping_interval_ms
			);
			atomic_set(&next_ping_deadline_ms, (atomic_val_t)ping_deadline);
		}
		if (err == 0) {
			atomic_inc(&ping_sched_stats.queue_ok);
		} else {
			atomic_inc(&ping_sched_stats.queue_fail);
			atomic_inc(&ping_sched_stats.retry_deferred);
			atomic_set(&ping_server_phase_aligned, 0);
			uint32_t retry_delay_ms = PING_QUEUE_RETRY_MS;
			if (guarded_schedule) {
				(void)tdma_ping_wake_delay_ms(&retry_delay_ms);
			}
			atomic_set(&next_ping_deadline_ms, (atomic_val_t)((uint32_t)now + retry_delay_ms));
		}
		return 0;
	}
	return ping_deadline - (uint32_t)now;
}

static void connection_thread(void)
{
	bool stream_clock_held = false;
	int64_t last_led_publish_ms = -100;
	bool prev_led_radio = false, prev_led_hid = false, prev_led_output = false;
	bool prev_radio_ready = false, prev_conn_error = false, prev_profile = false;
	/* Register connection thread with watchdog */
	if (watchdog_register_thread(WDT_CHANNEL_CONNECTION, 0) < 0) {
		LOG_ERR("Connection watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}
	atomic_set(
		&next_ping_deadline_ms,
		(atomic_val_t)(k_uptime_get_32() + ping_phase_ms(PING_INTERVAL_MS))
	);

	while (1) {
		/* Profile 1 uses the radio twice per 8.3 ms frame and HFXO start-up
		 * outlasts the lead before the control frame, so the clock stays up for the profile. */
		if (stream_clock_held && (!esb_ready() || !tdma_profile_get())) {
			esb_relay_clock(false);
			stream_clock_held = false;
		}
		/* Recovery must progress even without transport or while PING/search
		 * paths keep bypassing the OTA polling branch. It may sleep, so sample
		 * scheduler time only after servicing it. */
		esb_ota_service();
		int64_t now = k_uptime_get();

		watchdog_feed(WDT_CHANNEL_CONNECTION);
		bool radio_ready = esb_ready();
		bool hid_ready = connection_hid_output_ready();
		bool output_ready = sensor_output_ready();
		if (now - last_led_publish_ms >= 100 || radio_ready != prev_led_radio
		    || hid_ready != prev_led_hid || output_ready != prev_led_output) {
			struct led_connection_facts led_facts = {0};
			esb_led_connection_facts(&led_facts);
			led_facts.output_ready = output_ready;
			if (hid_ready && !radio_ready) led_facts.radio_required = false;
			led_connection_publish(&led_facts);
			last_led_publish_ms = now;
			prev_led_radio = radio_ready;
			prev_led_hid = hid_ready;
			prev_led_output = output_ready;
		}
		connection_feedback_maintenance_update();

		/* Adaptive PING interval based on connection health */
		bool conn_error = get_status(SYS_STATUS_CONNECTION_ERROR);
		if (conn_error) {
			ping_interval_ms = 1450;
		} else {
			ping_interval_ms = PING_INTERVAL_MS;
		}
		if ((radio_ready && !prev_radio_ready) || (prev_conn_error && !conn_error)) {
			connection_request_info_burst();
		}
		prev_radio_ready = radio_ready;
		prev_conn_error = conn_error;

#if CONFIG_CONNECTION_RAW_COLLECTION
		/* Collection lifetime is independent of transport admission: channel
		 * search and PING retries can bypass the sending path. */
		connection_raw_check_timeout(now, get_status(SYS_STATUS_CONNECTION_ERROR));
#endif

		if (!radio_ready && !hid_ready) {
			k_msleep(100);
			continue;
		}

		esb_process_ota_rx_queue();
		bool channel_searching = esb_channel_search_poll(connection_get_ota_suppressed());
		if (channel_searching) {
			if (!hid_ready) {
				k_msleep(5);
				continue;
			}
			radio_ready = false;
		}
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		radio_capture_process();
#endif

#if defined(CONFIG_CONNECTION_RELAY)
		connection_update_native_test_request(test_mode_get(), now);
#endif
		if (radio_ready && esb_relay_profile_lost()) {
			tdma_profile_drop();
		}
		bool stream = radio_ready && tdma_profile_get();
		if (prev_profile && !stream) {
			connection_request_info_burst();
		}
		prev_profile = stream;
		bool pose_paced = connection_pose_paced();
		test_rate_select_transport(stream, pose_paced);
		uint32_t stream_target = 0;
		if (stream && !stream_clock_held) {
			if (esb_relay_clock(true) != 0) {
				continue;
			}
			stream_clock_held = true;
		}
		if (stream) {
			uint32_t target;
			bool control_frame;
			if (!tdma_stream_next(&target, &control_frame)) {
				k_msleep(1);
				continue;
			}

			if (control_frame) {
				bool control_ok = esb_relay_control_window(target);
				if (control_ok) {
					/* The control frame completion is the grant event. Service it before any
					 * producer work or selection of the next direct target. */
					uint32_t at;
					if (relay_next_maintenance(&at)) {
						uint8_t ping[ESB_PING_LEN];
						ping_build(ping);
						atomic_inc(&ping_sched_stats.due);
						atomic_inc(&ping_sched_stats.attempts);
						ping_stats_attempt((uint32_t)now);
						atomic_inc(esb_write_maintenance(ping) == 0
							? &ping_sched_stats.queue_ok : &ping_sched_stats.queue_fail);
					}
					uint8_t slot;
					while (relay_next_repair(&at, &slot)) {
						if (esb_write_relay() != 0) {
							uint8_t next_slot;
							/* An empty grant is consumed during preparation;
							 * keep servicing later grants. Stop on no progress. */
							if (!relay_next_repair(&at, &next_slot) || next_slot == slot) {
								break;
							}
						}
					}
				}
				relay_control_serviced();
				/* Without a control frame grant tdma_stream_next() returns "now" on
				 * every retry. A full-frame busy RX, or an immediate radio
				 * refusal, otherwise keeps this priority-4 thread runnable
				 * indefinitely and starves boot/POWER/ESB owners. Release
				 * the radio and helper handoff before giving them CPU time.
				 * Granted streaming retains its existing slot timing. */
				if (!esb_layout_granted()) {
					k_msleep(esb_relay_acquisition_sleep_ms(control_ok));
				}
				continue;
			}
			stream_target = target;
#ifdef CONFIG_RELAY_FRAME_LEDGER
			relay_ledger_tick(target, tracker_id, LEDGER_TARGET, 0);
#endif
		}
		bool skip_suppressed_slot = false;
		if (radio_ready) {
			uint32_t ping_wait_ms = stream ? UINT32_MAX : connection_service_ping(now);
			if (ping_wait_ms == 0) {
				continue;
			}

			/*
			 * ESB OTA mode: when active, stop sending sensor data and instead
			 * send frequent OTA status/poll packets. The receiver responds
			 * with OTA data in the ACK payload.
			 */
			if (esb_ota_is_active()) {
				esb_ota_periodic_status();
				static uint32_t ota_poll_rng;
				ota_poll_rng += 0x9E3779B9U ^ (uint32_t)k_uptime_ticks() ^
						((uint32_t)tracker_id * 0x45D9F3BU);
				ota_poll_rng ^= ota_poll_rng << 13;
				ota_poll_rng ^= ota_poll_rng >> 17;
				ota_poll_rng ^= ota_poll_rng << 5;
				/* Jitter around 1.5 ms (1250–1761 us) so parallel OTA targets
				 * do not stay phase-locked in repeated collisions. */
				k_usleep(1250 + (ota_poll_rng & 0x1FFU));
				continue;
			}

			/* Suppression paces ordinary data, never PING or relay control. */
			if (connection_ota_suppression_active(now)) {
				static int64_t next_suppressed_data_ms;
				if (now < next_suppressed_data_ms) {
					if (!stream) {
						uint32_t data_wait_ms = (uint32_t)(next_suppressed_data_ms - now);
						k_msleep(MIN(data_wait_ms, ping_wait_ms));
						continue;
					}
					skip_suppressed_slot = true;
				} else {
					next_suppressed_data_ms = now + 100;
				}
			}

			/* Disconnected radios must not send collection or sensor data. */
			if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
				if (!hid_ready) {
					k_msleep(MIN(100U, ping_wait_ms));
					continue;
				}
				radio_ready = false;
			}


#if CONFIG_CONNECTION_RAW_COLLECTION
			if (radio_ready && connection_process_raw_data()) {
				continue;
			}
#endif
		} // end of radio_ready block

#if CONFIG_CONNECTION_RAW_COLLECTION
		/* During data collection, throttle fusion data
		 * to leave radio bandwidth for raw data. */
		if (radio_ready && connection_raw_collection_active()) {
			static int64_t last_fusion_dc_time;
			if (now - last_fusion_dc_time < 9) {
				k_usleep(300);
				continue;
			}
			last_fusion_dc_time = now;
		}
#endif

		/* TDMA owns frame timing. Native tests select work by local deadline;
		 * private tests select from already scheduled direct opportunities. */
		struct tdma_layout layout;
		if (stream) {
			if (!tdma_layout_get(&layout)) {
				continue;
			}
			if (skip_suppressed_slot || (pose_paced && !test_rate_stream_due(stream_target, layout.epoch))) {
				/* Five ticks after the target clears source admission in
				 * either supported slot width without skipping the control wake. */
				if (!tdma_wait_network_tick(stream_target + 5U)) {
					k_msleep(1);
				}
				continue;
			}
		}
		bool paced_send_due = !stream && pose_paced
			&& test_rate_due(k_ticks_to_us_near64(k_uptime_ticks()));
		bool quat_ready = stream || (pose_paced ? paced_send_due
			: sensor_data_snapshot_qa_pending(&sensor_data_snapshot));
		bool resting = !pose_paced && radio_ready && connection_rest_pacing();
		struct telemetry_pacing pacing = connection_telemetry_pacing(resting);
		int64_t info_deadline = last_info_time + pacing.info_ms;
		int64_t status_deadline = last_status_time + pacing.status_ms;
		int64_t runtime_deadline = last_runtime_time + pacing.runtime_ms;
#if CONFIG_SENSOR_USE_MAGNETOMETER
		int64_t mag_deadline = last_mag_time + connection_mag_interval_ms(resting);
		bool mag_due = !pose_paced && now >= mag_deadline && sensor_data_snapshot_m_pending(&sensor_data_snapshot);
#endif
		bool info_due = !pose_paced && sensor_ids_set && now >= info_deadline;
		bool status_due = !pose_paced && now >= status_deadline;
		bool runtime_due = !pose_paced && now >= runtime_deadline;
		if (quat_ready || info_due || status_due || runtime_due
#if CONFIG_SENSOR_USE_MAGNETOMETER
		    || mag_due
#endif
		) {
			struct composite_builder builder;
			composite_builder_reset(&builder);
			if (stream) {
				builder.sub_max = relay_direct_payload_max(layout.profile, layout.slot_index) - 4U;
			}

			if (stream) {
				composite_prepare_event(&builder);
			}

			/* A narrow slot cannot piggyback the event. In a private test it
			 * can use a scheduled grant, but the next grant must carry pose. */
			bool event_only = stream && builder.event.token && !test_rate_schedule.pose_after_event
				&& builder.sub_max < 16U + 1U + SUB_DATA_LEN_COMPACT;
#if CONFIG_SENSOR_USE_MAGNETOMETER
			event_only = event_only && !mag_due;
#endif

			/* Do transport and due-field bookkeeping before the fresh-pose
			 * wake. Only snapshot capture and packet construction follow it. */
			struct esb_source_guard source = {0};
			if (stream && !esb_source_begin(&source, stream_target)) {
				continue;
			}
#ifdef CONFIG_RELAY_FRAME_LEDGER
            ledger_source_wait_lateness = ledger_wait_lateness;
#ifdef CONFIG_RELAY_LEDGER_TIMING
            ledger_source_wake_cycles = relay_cycle_now();
#endif
#endif
			if (event_only) {
				int err = esb_source_write(&source, builder.event.packet, sizeof(builder.event.packet));
				tracker_events_complete(builder.event.token, err == 0, k_uptime_get_32());
				esb_source_end(&source);
				if (err == 0 && pose_paced) {
					test_rate_schedule.pose_after_event = true;
					test_rate_stream_advance(stream_target);
				}
				if (err) k_msleep(connection_send_retry_ms());
				continue;
			}
			sensor_data_capture_t capture;
			sensor_data_snapshot_capture(&sensor_data_snapshot, &capture);
			quat_ready = stream || (pose_paced ? paced_send_due : (capture.pending & SENSOR_STREAM_QA) != 0);
			bool resting_pose = resting && quat_ready;
			bool status_wanted = telemetry_soon(status_deadline - now, resting_pose);
			bool runtime_wanted = telemetry_soon(runtime_deadline - now, resting_pose);
			bool info_wanted = sensor_ids_set && telemetry_soon(info_deadline - now,
				resting_pose && pacing.info_ms != INFO_BURST_INTERVAL_MS);
#if CONFIG_SENSOR_USE_MAGNETOMETER
			mag_due = !pose_paced && (capture.pending & SENSOR_STREAM_M) && now >= mag_deadline;
			bool mag_wanted = (capture.pending & SENSOR_STREAM_M) && telemetry_soon(mag_deadline - now, resting_pose);
			bool pose_conflict = pose_paced && (capture.pending & SENSOR_STREAM_QA) && mag_wanted;
#endif

			if (quat_ready) {
				bool split_info = stream && builder.sub_max < 2U + SUB_DATA_LEN_QUAT + SUB_DATA_LEN_INFO;
				/* The narrow slot can carry compact pose + INFO, or pose +
				 * status/runtime. The oldest periodic deadline gets space first. */
				bool info_first = split_info && info_wanted
					&& (!status_wanted || info_deadline <= status_deadline)
					&& (!runtime_wanted || info_deadline <= runtime_deadline);
#if CONFIG_SENSOR_USE_MAGNETOMETER
				bool mag_primary = (stream && mag_due
					&& builder.sub_max < 2U + SUB_DATA_LEN_COMPACT + SUB_DATA_LEN_MAG)
					|| (pose_paced && mag_wanted
					&& (!(capture.pending & SENSOR_STREAM_QA) || test_rate_schedule.mag_turn));
				if (mag_primary && (resting ? mag_deadline < info_deadline : last_mag_time < last_info_time)) {
					info_first = false;
				}
				if (mag_primary && !info_first) {
					composite_try_add_due(&builder, SUB_PACKET_QUAT_MAG, true, &last_mag_time, now);
				} else
#endif
				{
					composite_try_add(&builder, composite_pose_type(&builder, capture.precise,
						info_first || (!split_info && info_wanted), stream));
				}
				if (info_first) {
					composite_try_add_due(&builder, SUB_PACKET_INFO, true, &last_info_time, now);
				}
#if CONFIG_SENSOR_USE_MAGNETOMETER
				if (!pose_paced) {
					composite_try_add_due(&builder, SUB_PACKET_QUAT_MAG, mag_wanted, &last_mag_time, now);
				}
#endif
				composite_try_add_due(&builder, SUB_PACKET_STATUS, status_wanted, &last_status_time, now);
				composite_try_add_due(&builder, SUB_PACKET_RUNTIME, runtime_wanted, &last_runtime_time, now);
				composite_try_add_due(&builder, SUB_PACKET_INFO, !info_first && info_wanted, &last_info_time, now);
			} else {
#if CONFIG_SENSOR_USE_MAGNETOMETER
				if (mag_due) {
					composite_try_add_due(&builder, SUB_PACKET_QUAT_MAG, true, &last_mag_time, now);
				}
#endif
				if (info_due) {
					composite_try_add_due(&builder, SUB_PACKET_INFO, true, &last_info_time, now);
				}
				composite_try_add_due(&builder, SUB_PACKET_STATUS, status_wanted, &last_status_time, now);
				composite_try_add_due(&builder, SUB_PACKET_RUNTIME, runtime_wanted, &last_runtime_time, now);
			}

			uint8_t primary = builder.types[0];
			uint8_t accepted = send_composite_or_single(&builder, &capture, stream_target,
				stream ? &source : NULL, radio_ready);
			/* Also releases preparation if packet construction rejected the pose. */
			if (stream) esb_source_end(&source);
			if (pose_paced && (accepted & (1u << primary))) {
#if CONFIG_SENSOR_USE_MAGNETOMETER
				test_rate_schedule.mag_turn = pose_conflict && primary != SUB_PACKET_QUAT_MAG;
#endif
				if (stream) {
					test_rate_schedule.pose_after_event = false;
					test_rate_stream_advance(stream_target);
				} else {
					test_rate_advance(k_ticks_to_us_near64(k_uptime_ticks()));
				}
			}
			if (accepted != composite_type_mask(&builder)) {
				k_msleep(connection_send_retry_ms());
				continue;
			}
			if (stream || pose_paced) {
				continue;
			}
			now = k_uptime_get();
			if (sensor_data_snapshot_qa_pending(&sensor_data_snapshot)) {
				continue;
			}
			if (channel_searching) {
				k_msleep(5);
			} else {
				connection_idle_wait(now);
			}
			continue;
		}
		if (radio_ready && connection_send_tracker_event()) {
			continue;
		}
		if (radio_ready) {
			uint8_t diag[RELAY_DIAG_LEN];
			size_t diag_length = relay_diag_build(diag, sizeof(diag), tracker_id);
			if (diag_length) {
				(void)esb_write(diag, true, diag_length);
				continue;
			}
		}

		if (channel_searching) {
			k_msleep(5);
			continue;
		}
		connection_idle_wait(now);
	}
}
