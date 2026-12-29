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
#include "sensor/calibration/calibration.h"
#include "sensor/calibration/tcal_heated.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/esb_ota.h"
#include "connection.h"
#include "tracker_events.h"
#include "esb.h"
#include "esb_internal.h"
#include "tdma.h"
#include "channel_control.h"
#include "relay.h"

#include <errno.h>
#include <zephyr/kernel.h>

LOG_MODULE_DECLARE(esb_event, LOG_LEVEL_INF);

static uint32_t shutdown_feedback_generation, shutdown_feedback_request;
static uint32_t shutdown_accepted_event, shutdown_terminal_event;

typedef void (*esb_remote_cmd_fn)(const struct esb_remote_args *args);

struct esb_remote_cmd {
	uint8_t flag;
	uint8_t log_mode; /* 0 = handler logs, 1 = LOG_INF, 2 = LOG_WRN */
	const char *name;
	esb_remote_cmd_fn fn;
};

static void remote_print_meow(void);

static int esb_remote_cmd_shutdown(const struct esb_remote_args *args)
{
	LOG_WRN("Executing remote command: SHUTDOWN");
	if (!shutdown_feedback_request || shutdown_feedback_generation != args->shutdown_generation) {
		shutdown_feedback_generation = args->shutdown_generation;
		shutdown_feedback_request = led_request_id();
		shutdown_accepted_event = led_event_id();
		shutdown_terminal_event = led_event_id();
	}
	int err = sys_command_shutdown_request(shutdown_feedback_request, shutdown_accepted_event, shutdown_terminal_event);
	if (!err) {
		relay_wake();
	}
	return err;
}

static void esb_remote_cmd_calibrate(const struct esb_remote_args *args)
{
	(void)args;
	sensor_request_calibration();
}

static void esb_remote_cmd_calibrate_acc(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	LOG_INF("Executing remote command: accelerometer calibration (18 orientations)");
	sensor_request_calibration_accel();
#else
	LOG_WRN("Remote accelerometer calibration not supported (disabled in config)");
	cal_event_reject(CAL_KIND_ACCEL_POSES, CAL_REASON_UNSUPPORTED);
	tracker_events_notify();
	led_request_event(LED_OWNER_ACC, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_meow(const struct esb_remote_args *args)
{
	(void)args;
	remote_print_meow();
}

static void esb_remote_cmd_scan(const struct esb_remote_args *args)
{
	(void)args;
	int err = sensor_request_scan(true, true);
	if (err) {
		LOG_ERR("Remote sensor scan failed: %d", err);
	}
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void esb_remote_cmd_mag_clear(const struct esb_remote_args *args)
{
	(void)args;
	sensor_calibration_clear_mag(NULL, true, true);
}

static void esb_remote_cmd_mag_cal(const struct esb_remote_args *args)
{
	(void)args;
	sensor_request_calibration_mag();
}

static void esb_remote_cmd_mag_on(const struct esb_remote_args *args)
{
	(void)args;
	sensor_set_mag_enabled(true);
}

static void esb_remote_cmd_mag_off(const struct esb_remote_args *args)
{
	(void)args;
	sensor_set_mag_enabled(false);
}

static void esb_remote_cmd_mag_auto_on(const struct esb_remote_args *args)
{
	(void)args;
	sensor_calibration_set_online_mag_enabled(true);
}

static void esb_remote_cmd_mag_auto_off(const struct esb_remote_args *args)
{
	(void)args;
	sensor_calibration_set_online_mag_enabled(false);
}
#endif

static void esb_remote_cmd_tcal_on(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_enabled(true);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_off(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_enabled(false);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_heated_start(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_TCAL_HEATED
	/* Consume this request even on refusal; never retry a rejected start later.
	 * The radio echo acknowledges delivery, not heater acceptance. */
	int err = sensor_tcal_heated_start(CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
	if (err) {
		LOG_WRN("Remote command: TCAL_HEATED_START rejected: %d", err);
	} else {
		LOG_INF("Executing remote command: TCAL_HEATED_START");
	}
#else
	LOG_WRN("Remote command: TCAL_HEATED_START unsupported (heated T-Cal disabled)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static int esb_remote_cmd_tdma_on(void)
{
	LOG_INF("Executing remote command: TDMA_ON");
	return tdma_user_set_enabled(true);
}

static int esb_remote_cmd_tdma_off(void)
{
	LOG_INF("Executing remote command: TDMA_OFF");
	return tdma_user_set_enabled(false);
}

static void esb_remote_cmd_test_mode_on(const struct esb_remote_args *args)
{
	/* Optional target TPS rides in PING data[8-9]; 0 = built-in default.
	 * Read the pre-execution snapshot (see esb_thread) so a PONG landing
	 * mid-execution cannot split apply/ack across different values. */
	uint16_t tps = args->test_rate_tps;
	test_mode_set_target_tps(tps);
	test_mode_user_set(true);
	if (tps == 0) {
		LOG_INF("Executing remote command: TEST_MODE_ON (default rate)");
		return;
	}
	/* Field-diagnosis view: raw target vs capacity-clamped effective rate. */
	uint16_t effective_tps = test_mode_effective_tps();
	uint16_t frame_ticks = tdma_frame_ticks_get();
	LOG_INF(
		"Executing remote command: TEST_MODE_ON target=%u TPS effective=%u TPS (frame=%u ticks)",
		tps,
		effective_tps,
		frame_ticks
	);
}

static void esb_remote_cmd_test_mode_off(const struct esb_remote_args *args)
{
	(void)args;
	test_mode_user_set(false);
}

static void esb_remote_cmd_reboot(const struct esb_remote_args *args)
{
	(void)args;
	int err = sys_user_reboot();
	if (err) {
		LOG_WRN("Reboot request rejected: %d", err);
	}
}

static void esb_remote_cmd_clear(const struct esb_remote_args *args)
{
	(void)args;
	esb_clear_pair();
}

static void esb_remote_cmd_dfu(const struct esb_remote_args *args)
{
	(void)args;
	sys_enter_dfu(false);
}

static void esb_remote_cmd_dfu_ota(const struct esb_remote_args *args)
{
	(void)args;
	sys_enter_dfu(true);
}

static void esb_remote_cmd_set_channel(const struct esb_remote_args *args)
{
	LOG_INF("Executing remote command: SET_CHANNEL to %u", args->channel_value);
	int err = channel_control_set(args->channel_value);
	if (err) {
		LOG_ERR("Channel update failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel saved and ESB reinitialized with channel %u", args->channel_value);
	}
}

static void esb_remote_cmd_clear_channel(const struct esb_remote_args *args)
{
	(void)args;
	LOG_INF("Executing remote command: CLEAR_CHANNEL (restore default)");
	int err = channel_control_reset();
	if (err) {
		LOG_ERR("Channel reset failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel cleared and ESB reinitialized with default channel %u", CONFIG_RADIO_RF_CHANNEL);
	}
}

static void esb_remote_cmd_sens_set(const struct esb_remote_args *args)
{
	float sens_data[3] = {
		(float)args->sens_cdeg[0] / 100.0f,
		(float)args->sens_cdeg[1] / 100.0f,
		(float)args->sens_cdeg[2] / 100.0f,
	};
	LOG_INF("Executing remote command: SENS_SET (%.2f, %.2f, %.2f)",
		(double)sens_data[0], (double)sens_data[1], (double)sens_data[2]);
	int err = sensor_calibration_set_sensitivity(sens_data);
	if (err) {
		LOG_ERR("Sensitivity update failed: %d", err);
	}
}

static void esb_remote_cmd_sens_reset(const struct esb_remote_args *args)
{
	(void)args;
	int err = sensor_calibration_reset_sensitivity();
	if (err) {
		LOG_ERR("Sensitivity reset failed: %d", err);
	}
}

static void esb_remote_cmd_sens_auto(const struct esb_remote_args *args)
{
	LOG_INF(
		"Executing remote command: SENS_AUTO axis=%u revolutions=%u",
		args->sens_auto_axis,
		args->sens_auto_revolutions
	);
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	int err = sensor_request_calibration_sens(args->sens_auto_axis, args->sens_auto_revolutions);
	if (err) {
		LOG_ERR("Sensitivity calibration request rejected: %d", err);
	}
#else
	LOG_WRN("Sensitivity calibration not enabled");
	led_request_event(LED_OWNER_SENS, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_reset_zro(const struct esb_remote_args *args)
{
	(void)args;
	int err = sensor_calibration_reset_imu();
	if (err) {
		LOG_WRN("IMU calibration reset rejected: %d", err);
	}
}

static void esb_remote_cmd_reset_acc(const struct esb_remote_args *args)
{
	(void)args;
	int err = sensor_calibration_reset_accel();
	if (err) {
		LOG_WRN("Accelerometer calibration reset rejected: %d", err);
	}
}

static int esb_remote_cmd_reset_bat(void)
{
	LOG_INF("Executing remote command: RESET_BAT");
	int err = sys_reset_battery_tracker();
	if (err) {
		LOG_ERR("Remote battery calibration reset failed: %d", err);
	}
	return err;
}

static void esb_remote_cmd_reset_tcal(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_clear();
#else
	LOG_WRN("Temperature calibration not enabled");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_on(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_auto_calibration(true);
#else
	LOG_WRN("Remote command: TCAL_AUTO_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_off(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_auto_calibration(false);
#else
	LOG_WRN("Remote command: TCAL_AUTO_OFF not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_ping(const struct esb_remote_args *args)
{
	(void)args;
	led_identify();
}

static void esb_remote_cmd_fusion_reset(const struct esb_remote_args *args)
{
	(void)args;
	sensor_request_fusion_reset(true);
}

static void esb_remote_cmd_tcal_boot_on(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_boot_cal_set_enabled(true);
#else
	LOG_WRN("Remote command: TCAL_BOOT_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_boot_off(const struct esb_remote_args *args)
{
	(void)args;
#if CONFIG_SENSOR_USE_TCAL
	sensor_boot_cal_set_enabled(false);
#else
	LOG_WRN("Remote command: TCAL_BOOT_OFF not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

#if CONFIG_CONNECTION_RAW_COLLECTION
/* The relay profile sends everything NoACK and single-target collection
 * holds the radio, so collection needs the receiver to leave relay first.
 * The refusal (-EBUSY) is final for the request, like a batch rate refusal. */
static int esb_remote_cmd_data_collect_refuse_private(const char *name)
{
	/* A staged private layout counts too: collection must not straddle its activation.
	 * Read staged first: promotion swaps both under irq_lock, so staged reading
	 * clear means any promotion already switched the profile. */
	if (!tdma_profile_staged() && !tdma_profile_get()) {
		return 0;
	}
	LOG_WRN("Remote command: %s refused in relay profile; turn relay off first", name);
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_REJECTED);
	return -EBUSY;
}

static int esb_remote_cmd_data_collect_on(void)
{
	int err = esb_remote_cmd_data_collect_refuse_private("DATA_COLLECT_ON");
	if (err) {
		return err;
	}
	LOG_INF("Executing remote command: DATA_COLLECT_ON");
	err = connection_set_data_collection(true);
	if (err) {
		led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_REJECTED);
		return err;
	}
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
	return 0;
}

static void esb_remote_cmd_data_collect_off(const struct esb_remote_args *args)
{
	(void)args;
	connection_stop_raw_collection();
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}

static int esb_remote_cmd_data_collect_batch_on(const struct esb_remote_args *args)
{
	int err = esb_remote_cmd_data_collect_refuse_private("DATA_COLLECT_BATCH_ON");
	if (err) {
		return err;
	}
	LOG_INF("Executing remote command: DATA_COLLECT_BATCH_ON at %u Hz", args->batch_rate_hz);
	err = connection_set_data_collection_batch(true, args->batch_rate_hz);
	if (err) {
		led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_REJECTED);
		return err;
	}
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
	return 0;
}

static void esb_remote_cmd_data_collect_batch_off(const struct esb_remote_args *args)
{
	(void)args;
	connection_stop_raw_collection();
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}
#endif

static void esb_remote_cmd_ota_query_info(const struct esb_remote_args *args)
{
	(void)args;
	esb_ota_handle_query_info();
}

static void esb_remote_cmd_ota_abort(const struct esb_remote_args *args)
{
	(void)args;
	esb_ota_request_abort();
}

static void esb_remote_cmd_ota_suppress(const struct esb_remote_args *args)
{
	(void)args;
	connection_set_ota_suppressed(true);
#if CONFIG_CONNECTION_RAW_COLLECTION
	connection_stop_raw_collection();
#endif
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_SUCCESS);
}

static void esb_remote_cmd_ota_unsuppress(const struct esb_remote_args *args)
{
	(void)args;
	connection_set_ota_suppressed(false);
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_SUCCESS);
}

static const struct esb_remote_cmd esb_remote_cmds[] = {
	{ESB_PONG_FLAG_SHUTDOWN, 0, "SHUTDOWN", NULL},
	{ESB_PONG_FLAG_CALIBRATE, 1, "CALIBRATE", esb_remote_cmd_calibrate},
	{ESB_PONG_FLAG_CALIBRATE_ACC, 0, "CALIBRATE_ACC", esb_remote_cmd_calibrate_acc},
	{ESB_PONG_FLAG_MEOW, 1, "MEOW", esb_remote_cmd_meow},
	{ESB_PONG_FLAG_SCAN, 1, "SCAN", esb_remote_cmd_scan},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	{ESB_PONG_FLAG_MAG_CLEAR, 1, "MAG_CLEAR", esb_remote_cmd_mag_clear},
	{ESB_PONG_FLAG_MAG_CAL, 1, "MAG_CAL", esb_remote_cmd_mag_cal},
	{ESB_PONG_FLAG_MAG_ON, 1, "MAG_ON", esb_remote_cmd_mag_on},
	{ESB_PONG_FLAG_MAG_OFF, 1, "MAG_OFF", esb_remote_cmd_mag_off},
	{ESB_PONG_FLAG_MAG_AUTO_ON, 1, "MAG_AUTO_ON", esb_remote_cmd_mag_auto_on},
	{ESB_PONG_FLAG_MAG_AUTO_OFF, 1, "MAG_AUTO_OFF", esb_remote_cmd_mag_auto_off},
#endif
	{ESB_PONG_FLAG_REBOOT, 2, "REBOOT", esb_remote_cmd_reboot},
	{ESB_PONG_FLAG_CLEAR, 2, "CLEAR", esb_remote_cmd_clear},
	{ESB_PONG_FLAG_DFU, 2, "DFU", esb_remote_cmd_dfu},
	{ESB_PONG_FLAG_DFU_OTA, 2, "DFU_OTA", esb_remote_cmd_dfu_ota},
	{ESB_PONG_FLAG_SET_CHANNEL, 0, "SET_CHANNEL", esb_remote_cmd_set_channel},
	{ESB_PONG_FLAG_CLEAR_CHANNEL, 0, "CLEAR_CHANNEL", esb_remote_cmd_clear_channel},
	{ESB_PONG_FLAG_SENS_SET, 0, "SENS_SET", esb_remote_cmd_sens_set},
	{ESB_PONG_FLAG_SENS_RESET, 1, "SENS_RESET", esb_remote_cmd_sens_reset},
	{ESB_PONG_FLAG_SENS_AUTO, 0, "SENS_AUTO", esb_remote_cmd_sens_auto},
	{ESB_PONG_FLAG_RESET_ZRO, 1, "RESET_ZRO", esb_remote_cmd_reset_zro},
	{ESB_PONG_FLAG_RESET_ACC, 1, "RESET_ACC", esb_remote_cmd_reset_acc},
	{ESB_PONG_FLAG_RESET_BAT, 0, "RESET_BAT", NULL},
	{ESB_PONG_FLAG_RESET_TCAL, 1, "RESET_TCAL", esb_remote_cmd_reset_tcal},
	{ESB_PONG_FLAG_TCAL_AUTO_ON, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_AUTO_ON", esb_remote_cmd_tcal_auto_on},
	{ESB_PONG_FLAG_TCAL_AUTO_OFF, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_AUTO_OFF", esb_remote_cmd_tcal_auto_off},
	{ESB_PONG_FLAG_TCAL_HEATED_START, 0, "TCAL_HEATED_START", esb_remote_cmd_tcal_heated_start},
	{ESB_PONG_FLAG_PING, 1, "PING", esb_remote_cmd_ping},
	{ESB_PONG_FLAG_FUSION_RESET, 1, "FUSION_RESET", esb_remote_cmd_fusion_reset},
	{ESB_PONG_FLAG_TCAL_BOOT_ON, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_BOOT_ON", esb_remote_cmd_tcal_boot_on},
	{ESB_PONG_FLAG_TCAL_BOOT_OFF, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_BOOT_OFF", esb_remote_cmd_tcal_boot_off},
	{ESB_PONG_FLAG_TCAL_ON, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_ON", esb_remote_cmd_tcal_on},
	{ESB_PONG_FLAG_TCAL_OFF, IS_ENABLED(CONFIG_SENSOR_USE_TCAL) ? 1 : 0, "TCAL_OFF", esb_remote_cmd_tcal_off},
	{ESB_PONG_FLAG_TDMA_ON, 0, "TDMA_ON", NULL},
	{ESB_PONG_FLAG_TDMA_OFF, 0, "TDMA_OFF", NULL},
	{ESB_PONG_FLAG_TEST_MODE_ON, 0, "TEST_MODE_ON", esb_remote_cmd_test_mode_on},
	{ESB_PONG_FLAG_TEST_MODE_OFF, 1, "TEST_MODE_OFF", esb_remote_cmd_test_mode_off},
#if CONFIG_CONNECTION_RAW_COLLECTION
	{ESB_PONG_FLAG_DATA_COLLECT_ON, 0, "DATA_COLLECT_ON", NULL},
	{ESB_PONG_FLAG_DATA_COLLECT_OFF, 1, "DATA_COLLECT_OFF", esb_remote_cmd_data_collect_off},
	{ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON, 0, "DATA_COLLECT_BATCH_ON", NULL},
	{ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF, 1, "DATA_COLLECT_BATCH_OFF", esb_remote_cmd_data_collect_batch_off},
	{ESB_PONG_FLAG_DATA_COLLECT_METADATA, 0, "DATA_COLLECT_METADATA", NULL},
#endif
	{ESB_PONG_FLAG_OTA_QUERY_INFO, 1, "OTA_QUERY_INFO", esb_remote_cmd_ota_query_info},
	{ESB_PONG_FLAG_OTA_ABORT, 2, "OTA_ABORT", esb_remote_cmd_ota_abort},
	{ESB_PONG_FLAG_OTA_SUPPRESS, 1, "OTA_SUPPRESS", esb_remote_cmd_ota_suppress},
	{ESB_PONG_FLAG_OTA_UNSUPPRESS, 1, "OTA_UNSUPPRESS", esb_remote_cmd_ota_unsuppress},
};

const char *esb_remote_cmd_name(uint8_t flag)
{
	for (size_t i = 0; i < ARRAY_SIZE(esb_remote_cmds); i++) {
		if (esb_remote_cmds[i].flag == flag) {
			return esb_remote_cmds[i].name;
		}
	}
	return "UNKNOWN";
}

// Meow arrays for remote meow command
static const char *meows[] = {
	"Mew", "Meww", "Meow", "Meow meow", "Mrrrp", "Mrrf", "Mreow", "Mrrrow", "Mrrr", "Purr",
	"mew", "meww", "meow", "meow meow", "mrrrp", "mrrf", "mreow", "mrrrow", "mrrr", "purr",
};
static const char *meow_punctuations[] = {".", "?", "!", "-", "~", ""};
static const char *meow_suffixes[]
	= {" :3", " :3c", " ;3", " ;3c", " x3", " x3c", " X3", " X3c", " >:3", " >:3c", " >;3", " >;3c", ""};

static void remote_print_meow(void)
{
	int64_t ticks = k_uptime_ticks();
	ticks %= ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes);
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	ticks %= (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	uint8_t punctuation = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t suffix = ticks % ARRAY_SIZE(meow_suffixes);
	LOG_INF("%s%s%s", meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

bool esb_remote_command_supported(uint8_t cmd)
{
	switch (cmd) {
#if !DFU_EXISTS
	case ESB_PONG_FLAG_DFU:
	case ESB_PONG_FLAG_DFU_OTA:
#endif
#if !CONFIG_CONNECTION_RAW_COLLECTION
	case ESB_PONG_FLAG_DATA_COLLECT_ON:
	case ESB_PONG_FLAG_DATA_COLLECT_OFF:
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON:
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF:
	case ESB_PONG_FLAG_DATA_COLLECT_METADATA:
#endif
#if !CONFIG_CONNECTION_TDMA
	case ESB_PONG_FLAG_TDMA_ON:
	case ESB_PONG_FLAG_TDMA_OFF:
#endif
#if !CONFIG_SENSOR_USE_MAGNETOMETER
	case ESB_PONG_FLAG_MAG_ON:
	case ESB_PONG_FLAG_MAG_OFF:
	case ESB_PONG_FLAG_MAG_CLEAR:
	case ESB_PONG_FLAG_MAG_CAL:
	case ESB_PONG_FLAG_MAG_AUTO_ON:
	case ESB_PONG_FLAG_MAG_AUTO_OFF:
#endif
#if !DFU_EXISTS || !CONFIG_CONNECTION_RAW_COLLECTION || !CONFIG_SENSOR_USE_MAGNETOMETER || !CONFIG_CONNECTION_TDMA
		return false;
#endif
	default:
		return true;
	}
}

int esb_remote_command_execute(uint8_t cmd, const struct esb_remote_args *args)
{
	if (!esb_remote_command_supported(cmd)) {
		LOG_WRN("Remote command 0x%02X unavailable in this firmware", cmd);
		enum led_owner owner = LED_OWNER_SENSOR;
		if (cmd == ESB_PONG_FLAG_DFU || cmd == ESB_PONG_FLAG_DFU_OTA) {
			owner = LED_OWNER_SYSTEM;
		} else if (cmd == ESB_PONG_FLAG_MAG_ON || cmd == ESB_PONG_FLAG_MAG_OFF
		    || cmd == ESB_PONG_FLAG_MAG_CLEAR || cmd == ESB_PONG_FLAG_MAG_CAL
		    || cmd == ESB_PONG_FLAG_MAG_AUTO_ON || cmd == ESB_PONG_FLAG_MAG_AUTO_OFF) {
			owner = LED_OWNER_MAG;
			if (cmd == ESB_PONG_FLAG_MAG_CAL) {
				cal_event_reject(CAL_KIND_MAG_MANUAL, CAL_REASON_UNSUPPORTED);
				tracker_events_notify();
			} else if (cmd == ESB_PONG_FLAG_MAG_AUTO_ON || cmd == ESB_PONG_FLAG_MAG_AUTO_OFF) {
				cal_event_reject(CAL_KIND_MAG_ONLINE, CAL_REASON_UNSUPPORTED);
				tracker_events_notify();
			}
		}
		led_request_event(owner, led_request_id(), led_event_id(), LED_REJECTED);
		return -ENOTSUP;
	}
	/* These requests may be refused. Do not acknowledge them until accepted. */
	if (cmd == ESB_PONG_FLAG_SHUTDOWN) {
		return esb_remote_cmd_shutdown(args);
	}
	if (cmd == ESB_PONG_FLAG_RESET_BAT) {
		return esb_remote_cmd_reset_bat();
	}
	if (cmd == ESB_PONG_FLAG_TDMA_ON) {
		return esb_remote_cmd_tdma_on();
	}
	if (cmd == ESB_PONG_FLAG_TDMA_OFF) {
		return esb_remote_cmd_tdma_off();
	}
#if CONFIG_CONNECTION_RAW_COLLECTION
	if (cmd == ESB_PONG_FLAG_DATA_COLLECT_ON) {
		return esb_remote_cmd_data_collect_on();
	}
	if (cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
		return esb_remote_cmd_data_collect_batch_on(args);
	}
#endif
	for (size_t i = 0; i < ARRAY_SIZE(esb_remote_cmds); i++) {
		if (esb_remote_cmds[i].flag == cmd) {
			if (esb_remote_cmds[i].log_mode == 2) {
				LOG_WRN("Executing remote command: %s", esb_remote_cmds[i].name);
			} else if (esb_remote_cmds[i].log_mode == 1) {
				LOG_INF("Executing remote command: %s", esb_remote_cmds[i].name);
			}
			if (esb_remote_cmds[i].fn) {
				esb_remote_cmds[i].fn(args);
			}
			return 0;
		}
	}
	LOG_WRN("Unknown remote command: 0x%02X", cmd);
	return -EINVAL;
}
