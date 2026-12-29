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
#include "frame_ledger.h"
#ifdef CONFIG_RELAY_FRAME_LEDGER
uint8_t ledger_source_refusal, ledger_repair_refusal;
#ifdef CONFIG_RELAY_LEDGER_TIMING
uint32_t ledger_repair_build_cycles, ledger_repair_final_cycles;
uint32_t ledger_source_setup_cycles, ledger_source_wait_cycles, ledger_source_final_cycles, ledger_source_start_cycles;
uint32_t ledger_source_target_tick;
int16_t ledger_source_tx_start;
static uint32_t ledger_source_tx_tick;
static bool ledger_source_tx_pending;
uint32_t ledger_source_wake_cycles, ledger_source_encode_cycles, ledger_source_write_cycles, ledger_source_admit_cycles;
#endif
int16_t ledger_window_detail, ledger_wait_lateness, ledger_repair_wait_lateness, ledger_source_wait_lateness;
#endif
#include "sensor/calibration/calibration.h"
#include "sensor/calibration/tcal_heated.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/watchdog.h"
#include "system/wom_timeout.h"
#include "system/esb_ota.h"
#include "connection.h"
#include "tracker_events.h"
#include "zephyr/sys/byteorder.h"
#include "zephyr/sys/time_units.h"

#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <hal/nrf_clock.h>
#include <nrfx_power.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/sys/reboot.h>

#include <stdlib.h>
#include "esb.h"
#include "network_ticks.h"
#include "tdma.h"
#include "relay_timing.h"
#include "radio_capture.h"
#include "channel_control.h"
#include "system/clock_control.h"
#include "link_supervision.h"
#include "relay.h"
#include "relay_radio.h"

int64_t connection_error_start_time = 0;
static bool shutdown_requested = false;
static bool pair_ack_pending = false; // True once step 1 is sent and we expect a receiver response

static struct esb_payload rx_payload;
static struct esb_payload tx_payload_pair = ESB_CREATE_PAYLOAD(0, 0, 0, 0, 0, 0, 0, 0, 0);

static uint8_t paired_addr[8] = {0};

/* ---------------------------------------------------------------------------
 * ESB connection state machine.
 *
 * Explicit state replaces the implicit esb_paired/ping_failures matrix so
 * pairing, connection, and error recovery transitions are visible in one
 * place. Recovery still needs the normal TX path for channel probes.
 *
 *   PAIRING    - apply a stored address or wait for discovery to start
 *   PAIRED     - paired address active, normal operation
 *   RECOVERING - ping loss detected; ping counter keeps accumulating
 *                failures for the shutdown watchdog, while the flag
 *                gates repeated recovery bursts from esb_thread
 *   SUSPENDED  - unplugging restarts discovery or reapplies the paired address
 * ------------------------------------------------------------------------- */
typedef enum {
	ESB_ST_PAIRING,
	ESB_ST_PAIRED,
	ESB_ST_RECOVERING,
	ESB_ST_SUSPENDED,
} esb_conn_state_t;

static esb_conn_state_t esb_conn_state = ESB_ST_PAIRING;

static bool esb_initialized = false;

/* Preferred ESB channels: even channels outside WiFi/BT-heavy spectrum
 * (upstream SlimeVR selection). */
static const uint8_t __maybe_unused ESB_ALLOWED_CHANNELS[] = {
	0, 2, 52, 72, 74, 76, 78, 82, 84, 86, 88, 50, 24, 48,
	70, 68, 46, 44, 20, 54, 56, 28, 30,
	6, 8, 10, 12, 14, 16, 18, 32, 34,
	36, 38, 40, 42, 58, 60, 62, 64, 66,
};
#define ESB_ALLOWED_CHANNELS_COUNT ARRAY_SIZE(ESB_ALLOWED_CHANNELS)

/* Shared producer/lifecycle admission; recursive for owner-driven probes. */
static K_MUTEX_DEFINE(esb_radio_lock);
static uint8_t radio_channel;
static uint32_t own_pong_time;
static bool own_pong_seen;
/* Receiver presence: any PONG heard, own or overheard (link_supervision.h). */
static uint32_t receiver_heard_time;
static bool receiver_heard_seen;
/* Relayed-mask confirmation that this tracker's data reaches the receiver. */
static uint32_t relayed_confirm_time;
static bool relayed_confirm_seen;
/* An overheard PONG proved our layout outdated and gave no slot for us:
 * ordinary data stays off the air until a layout names our slot again. */
static bool layout_stale;
/* Raw RX arbitration (relay_radio.c), all under irq_lock: raw RX needs an
 * idle ESB and no writer between admission and TX start; lifecycle paths
 * block it and wait for an active window to finish. */
static volatile bool raw_rx_active;
static volatile bool writer_air;
static atomic_t raw_rx_blocked;
static struct {
	uint32_t pongs;
	uint32_t sync_accepted;
	uint32_t sync_rejected;
	uint32_t layout_followed;
	uint32_t layout_stale;
	uint32_t relayed_confirms;
	uint32_t air_timeouts;
} presence_stats;
/* Own PONG trailer handed from the RX event to esb_receive_pong(). */
static struct relay_pong_trailer own_trailer;
static bool own_trailer_valid;
/* Bytes of the own PONG (13 legacy, 23 extended), for overheard-PONG T4
 * alignment: the PONG END stamp moves 4 us per byte at 2 Mbps. */
static uint8_t own_pong_length = ESB_PONG_LEN;
/* Layout grant (relay_protocol.h "Staged layout activation"): last PONG, own
 * or overheard, confirming the current layout epoch with us as a member. */
static uint32_t layout_confirm_time;
static bool layout_confirm_seen;
static bool control_seen;
static uint32_t control_session, control_frame, control_tick;
static uint8_t control_member_history, control_epoch;
static uint32_t control_received, control_missed;
static uint32_t control_acquisition_backoff_ms;
static uint32_t control_first_received, control_repeat_received, control_repeat_seen;
static uint32_t control_repeat_reject[6];
static uint32_t control_open_hist[16][2];
/* The control frame rejects by reason: decode, layout/profile, epoch, slot, session/order, sync. */
static uint32_t control_reject[6];
/* The control frame window failures: clock, wait/radio busy, capture init, take, stale END, no END. */
static uint32_t control_window_fail[6];
static uint32_t direct_fail[3];
static uint32_t control_open_late, control_open_lag_max;
static uint32_t control_no_address, control_address_timeout, control_crc_fail;
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
static uint32_t control_cycles_max, control_end_cycles, maintenance_prepare_cycles_max;
static uint32_t direct_start_cycles_max, control_poll_cycles_max;
#endif
static int32_t control_err_min = INT32_MAX, control_err_max = INT32_MIN, control_err_last;
static uint32_t search_step;
static bool pairing_search_active;
static bool radio_user_disabled;
static uint32_t pairing_request;
static uint32_t radio_session_generation;
static uint8_t search_home;
static uint8_t search_index;
static bool channel_search;
static bool channel_wait_normal;
static atomic_t channel_found;
static atomic_t channel_heard;
static int64_t search_deadline;
static int64_t search_probe_at;
static atomic_t channel_redirect_pending;
static uint8_t channel_redirect;
#if defined(CONFIG_CONNECTION_RELAY)
static atomic_t capture_rx_acquired;
#endif
static bool channel_confirm_capable;
static bool channel_legacy_peer;
static bool channel_confirmed;
static bool ping_channel_confirm_sent;
static bool pair_provisional;
static struct led_token pair_feedback;
static int64_t pair_confirm_deadline;

/* Blind search visits all 51 even channels; an explicit odd home stays first. */
static uint8_t channel_candidate_count(uint8_t home)
{
	return 51 + (home & 1);
}

static uint8_t channel_candidate(uint8_t home, unsigned index)
{
	if (index == 0) {
		return home;
	}
	for (unsigned i = 0; i < ESB_ALLOWED_CHANNELS_COUNT; ++i) {
		uint8_t ch = ESB_ALLOWED_CHANNELS[i];
		if (ch != home && --index == 0) {
			return ch;
		}
	}
	for (unsigned ch = 0; ch <= 100; ch += 2) {
		bool preferred = ch == home;
		for (unsigned i = 0; i < ESB_ALLOWED_CHANNELS_COUNT; ++i) {
			preferred |= ESB_ALLOWED_CHANNELS[i] == ch;
		}
		if (!preferred && --index == 0) {
			return ch;
		}
	}
	return home;
}
#define TX_ERROR_THRESHOLD 300
#define RADIO_RETRANSMIT_DELAY CONFIG_RADIO_RETRANSMIT_DELAY
#define RADIO_RF_CHANNEL CONFIG_RADIO_RF_CHANNEL

#if defined(CONFIG_CONNECTION_ENABLE_ACK)
#define CONNECTION_ENABLE_ACK true
#else
#define CONNECTION_ENABLE_ACK false
#endif

// Require N consecutive successful ACK probes before clearing connection error
#ifndef PING_RECOVERY_THRESHOLD
#define PING_RECOVERY_THRESHOLD 1
#endif

/* Keep recovery probes comfortably inside the receiver membership timeout.
 * Long exponential backoff created a feedback loop after receiver reboot:
 * ~10 s PING cadence versus a 5 s active timeout repeatedly removed slots. */
#define PING_BACKOFF_LVL1_THRESHOLD 2
#define PING_BACKOFF_LVL1_MS        500

LOG_MODULE_REGISTER(esb_event, LOG_LEVEL_INF);

static K_SEM_DEFINE(esb_wake_sem, 0, 1);

static void esb_signal_wake(void)
{
	k_sem_give(&esb_wake_sem);
}

static void esb_thread(void);
K_THREAD_DEFINE(esb_thread_id, 1024, esb_thread, NULL, NULL, NULL, ESB_THREAD_PRIORITY, 0, 0);
#if defined(CONFIG_SOC_SERIES_NRF54L)
static int64_t last_tx_time = 0;
#endif

/*
 * nRF54L only: how long to keep HFCLK (and constant latency) up after the last
 * ESB TX before stopping it. Frequent HFXO/PLL restarts are unreliable on
 * nRF54L (anomaly 20/39), so clocks are stopped only after a longer idle
 * period instead of after every drained TX.
 */
#define ESB_CLOCK_IDLE_STOP_MS 3000

static uint32_t ping_success_streak = 0; // consecutive success counter
static bool ping_pending = false;
static uint32_t maintenance_sent, maintenance_pong;

static uint32_t ping_failures = 0;
static uint32_t ping_ctr_sent = 0;
static uint8_t ping_counter = 0;
static int64_t ping_send_time = 0;

// Track send cycles for recent PINGs (circular buffer)
#define PING_HISTORY_SIZE 10
struct ping_history_entry {
	// ticks at ping send time, NETWORK tick domain (sync/offset math)
	uint32_t ping_ticks;
	// ticks at ping send time, KERNEL tick domain (RTT vs t4 stamp)
	uint32_t ping_ticks_kernel;
	uint8_t counter;
	bool valid;
};
static struct ping_history_entry ping_history[PING_HISTORY_SIZE] = {0};
static uint8_t ping_history_idx = 0;

static uint8_t received_remote_command = ESB_PONG_FLAG_NORMAL;
static uint8_t acked_remote_command = ESB_PONG_FLAG_NORMAL;
static bool remote_command_rejected;
static uint32_t remote_command_generation;
static uint32_t executing_shutdown_generation;
static uint32_t shutdown_feedback_generation, shutdown_feedback_request;
static uint32_t shutdown_accepted_event, shutdown_terminal_event;
static uint16_t acked_test_rate_tps = 0; // TEST_MODE_ON payload at ack time
static uint16_t executing_test_rate_tps = 0; // Snapshot for the in-flight TEST_MODE_ON execution
static int64_t remote_command_receive_time = 0;
static uint32_t received_channel_value = 0; // Store channel value from PONG data[8-11]
static uint32_t executing_channel_value;
static uint32_t received_test_rate_tps = 0; // Optional target TPS riding on TEST_MODE_ON (data[8-9])
#if CONFIG_CONNECTION_RAW_COLLECTION
static uint8_t received_batch_rate_hz;
static uint8_t acked_batch_rate_hz;
static uint8_t executing_batch_rate_hz;
static uint8_t received_metadata_mask;
static uint8_t received_metadata_chunk;
static uint16_t received_metadata_token;
static bool metadata_echo_pending;
#endif
static uint8_t received_sens_auto_axis;
static uint16_t received_sens_auto_revolutions;
static uint8_t executing_sens_auto_axis;
static uint16_t executing_sens_auto_revolutions;
static int16_t received_sens_cdeg[3] = {0};
static int16_t executing_sens_cdeg[3] = {0};

/* Cache a completed transaction until its admitted response is consumed.
 * NORMAL and detected receiver restarts retire the receiver's token epoch. */
static struct {
	uint16_t minutes, token;
	uint16_t cached_minutes, cached_token, result;
	uint16_t sent_token;
	uint8_t result_flag, sent_flag;
	bool requested, cached, response_pending;
	uint32_t generation;
} wom_command;

static void esb_wom_reset(void)
{
	unsigned key = irq_lock();
	uint32_t generation = wom_command.generation + 1;
	memset(&wom_command, 0, sizeof(wom_command));
	wom_command.generation = generation;
	irq_unlock(key);
}

static void esb_wom_receive(uint16_t minutes, uint16_t token)
{
	/* Local changes invalidate successful readbacks, but CLEAR and ENTER
	 * acknowledge completed actions and must never rerun on a duplicate.
	 * The getter is atomic; persistence and power admission stay deferred. */
	if (wom_command.cached && minutes == wom_command.cached_minutes
	    && token == wom_command.cached_token
	    && (wom_command.result_flag == ESB_PING_FLAG_WOM_ERROR
	        || minutes == ESB_WOM_TIMEOUT_CLEAR || minutes == ESB_WOM_ENTER
	        || wom_timeout_get_minutes() == wom_command.result)) {
		wom_command.response_pending = true;
		return;
	}
	if (wom_command.requested && minutes == wom_command.minutes
	    && token == wom_command.token) {
		return;
	}
	wom_command.minutes = minutes;
	wom_command.token = token;
	wom_command.requested = true;
	wom_command.response_pending = false;
	wom_command.sent_token = 0;
	wom_command.sent_flag = ESB_PONG_FLAG_NORMAL;
	++wom_command.generation;
}

static void esb_wom_process(void)
{
	unsigned key = irq_lock();
	if (!wom_command.requested || (!channel_confirmed && !channel_legacy_peer)
	    || atomic_get(&channel_redirect_pending)) {
		irq_unlock(key);
		return;
	}
	uint16_t minutes = wom_command.minutes;
	uint16_t token = wom_command.token;
	uint32_t generation = wom_command.generation;
	irq_unlock(key);

	/* Persistence and power admission run only in the radio owner, IRQs on. */
	bool clear = minutes == ESB_WOM_TIMEOUT_CLEAR;
	bool enter = minutes == ESB_WOM_ENTER;
	int err = token == 0 || (!clear && !enter && minutes > 35791) ? -EINVAL
		: enter ? sys_request_WOM_now()
		: clear ? wom_timeout_set_minutes(0)
		: minutes == 0 ? 0 : wom_timeout_set_minutes(minutes);
	if (enter && !err) {
		relay_wake();
	}
	uint16_t result = err ? (uint16_t)-err
		: enter ? ESB_WOM_ENTER : clear ? 0 : minutes ? minutes : wom_timeout_get_minutes();
	if (!err && !clear && !enter && result == 0) {
		err = -ENOTSUP;
		result = ENOTSUP;
	}

	key = irq_lock();
	if (generation == wom_command.generation) {
		wom_command.requested = false;
		wom_command.cached = true;
		wom_command.cached_minutes = minutes;
		wom_command.cached_token = token;
		wom_command.result = result;
		wom_command.result_flag = err ? ESB_PING_FLAG_WOM_ERROR
			: ESB_PING_FLAG_WOM_RESULT;
		wom_command.response_pending = true;
	}
	irq_unlock(key);
}

static void esb_wom_prepare_ping(uint8_t *data)
{
	/* Flag/data getters run separately. Re-snapshot a WOM result as one unit
	 * immediately before CRC so an intervening RX cannot splice transactions. */
	unsigned key = irq_lock();
	if (data[7] == ESB_PING_FLAG_WOM_RESULT
	    || data[7] == ESB_PING_FLAG_WOM_ERROR) {
		data[7] = wom_command.response_pending ? wom_command.result_flag : ESB_PONG_FLAG_NORMAL;
		uint16_t result = wom_command.response_pending ? wom_command.result : 0;
		uint16_t token = wom_command.response_pending ? wom_command.cached_token : 0;
		data[8] = result >> 8;
		data[9] = result;
		data[10] = token >> 8;
		data[11] = token;
	}
	irq_unlock(key);
}

typedef void (*esb_remote_cmd_fn)(void);

struct esb_remote_cmd {
	uint8_t flag;
	uint8_t log_mode; /* 0 = handler logs, 1 = LOG_INF, 2 = LOG_WRN */
	const char *name;
	esb_remote_cmd_fn fn;
};

static void remote_print_meow(void);

static int esb_remote_cmd_shutdown(void)
{
	LOG_WRN("Executing remote command: SHUTDOWN");
	if (!shutdown_feedback_request || shutdown_feedback_generation != executing_shutdown_generation) {
		shutdown_feedback_generation = executing_shutdown_generation;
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

static void esb_remote_cmd_calibrate(void)
{
	sensor_request_calibration();
}

static void esb_remote_cmd_calibrate_acc(void)
{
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

static void esb_remote_cmd_meow(void)
{
	remote_print_meow();
}

static void esb_remote_cmd_scan(void)
{
	int err = sensor_request_scan(true, true);
	if (err) {
		LOG_ERR("Remote sensor scan failed: %d", err);
	}
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void esb_remote_cmd_mag_clear(void)
{
	sensor_calibration_clear_mag(NULL, true, true);
}

static void esb_remote_cmd_mag_cal(void)
{
	sensor_request_calibration_mag();
}

static void esb_remote_cmd_mag_on(void)
{
	sensor_set_mag_enabled(true);
}

static void esb_remote_cmd_mag_off(void)
{
	sensor_set_mag_enabled(false);
}

static void esb_remote_cmd_mag_auto_on(void)
{
	sensor_calibration_set_online_mag_enabled(true);
}

static void esb_remote_cmd_mag_auto_off(void)
{
	sensor_calibration_set_online_mag_enabled(false);
}
#endif

static void esb_remote_cmd_tcal_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_enabled(true);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_off(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_enabled(false);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_heated_start(void)
{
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

static void esb_remote_cmd_test_mode_on(void)
{
	/* Optional target TPS rides in PING data[8-9]; 0 = built-in default.
	 * Read the pre-execution snapshot (see esb_thread) so a PONG landing
	 * mid-execution cannot split apply/ack across different values. */
	uint16_t tps = executing_test_rate_tps;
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

static void esb_remote_cmd_test_mode_off(void)
{
	test_mode_user_set(false);
}

static void esb_remote_cmd_reboot(void)
{
	int err = sys_user_reboot();
	if (err) {
		LOG_WRN("Reboot request rejected: %d", err);
	}
}

static void esb_remote_cmd_clear(void)
{
	esb_clear_pair();
}

static void esb_remote_cmd_dfu(void)
{
	sys_enter_dfu(false);
}

static void esb_remote_cmd_dfu_ota(void)
{
	sys_enter_dfu(true);
}

static void esb_remote_cmd_set_channel(void)
{
	LOG_INF("Executing remote command: SET_CHANNEL to %u", executing_channel_value);
	int err = channel_control_set(executing_channel_value);
	if (err) {
		LOG_ERR("Channel update failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel saved and ESB reinitialized with channel %u", executing_channel_value);
	}
}

static void esb_remote_cmd_clear_channel(void)
{
	LOG_INF("Executing remote command: CLEAR_CHANNEL (restore default)");
	int err = channel_control_reset();
	if (err) {
		LOG_ERR("Channel reset failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel cleared and ESB reinitialized with default channel %u", RADIO_RF_CHANNEL);
	}
}

static void esb_remote_cmd_sens_set(void)
{
	float sens_data[3] = {
		(float)executing_sens_cdeg[0] / 100.0f,
		(float)executing_sens_cdeg[1] / 100.0f,
		(float)executing_sens_cdeg[2] / 100.0f,
	};
	LOG_INF("Executing remote command: SENS_SET (%.2f, %.2f, %.2f)",
		(double)sens_data[0], (double)sens_data[1], (double)sens_data[2]);
	int err = sensor_calibration_set_sensitivity(sens_data);
	if (err) {
		LOG_ERR("Sensitivity update failed: %d", err);
	}
}

static void esb_remote_cmd_sens_reset(void)
{
	int err = sensor_calibration_reset_sensitivity();
	if (err) {
		LOG_ERR("Sensitivity reset failed: %d", err);
	}
}

static void esb_remote_cmd_sens_auto(void)
{
	LOG_INF(
		"Executing remote command: SENS_AUTO axis=%u revolutions=%u",
		executing_sens_auto_axis,
		executing_sens_auto_revolutions
	);
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	int err = sensor_request_calibration_sens(executing_sens_auto_axis, executing_sens_auto_revolutions);
	if (err) {
		LOG_ERR("Sensitivity calibration request rejected: %d", err);
	}
#else
	LOG_WRN("Sensitivity calibration not enabled");
	led_request_event(LED_OWNER_SENS, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_reset_zro(void)
{
	int err = sensor_calibration_reset_imu();
	if (err) {
		LOG_WRN("IMU calibration reset rejected: %d", err);
	}
}

static void esb_remote_cmd_reset_acc(void)
{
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

static void esb_remote_cmd_reset_tcal(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_clear();
#else
	LOG_WRN("Temperature calibration not enabled");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_auto_calibration(true);
#else
	LOG_WRN("Remote command: TCAL_AUTO_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_off(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_set_auto_calibration(false);
#else
	LOG_WRN("Remote command: TCAL_AUTO_OFF not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_ping(void)
{
	led_identify();
}

static void esb_remote_cmd_fusion_reset(void)
{
	sensor_request_fusion_reset(true);
}

static void esb_remote_cmd_tcal_boot_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	sensor_boot_cal_set_enabled(true);
#else
	LOG_WRN("Remote command: TCAL_BOOT_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_boot_off(void)
{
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

static void esb_remote_cmd_data_collect_off(void)
{
	connection_stop_raw_collection();
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}

static int esb_remote_cmd_data_collect_batch_on(void)
{
	int err = esb_remote_cmd_data_collect_refuse_private("DATA_COLLECT_BATCH_ON");
	if (err) {
		return err;
	}
	LOG_INF("Executing remote command: DATA_COLLECT_BATCH_ON at %u Hz", executing_batch_rate_hz);
	err = connection_set_data_collection_batch(true, executing_batch_rate_hz);
	if (err) {
		led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_REJECTED);
		return err;
	}
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
	return 0;
}

static void esb_remote_cmd_data_collect_batch_off(void)
{
	connection_stop_raw_collection();
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}
#endif

static void esb_remote_cmd_ota_query_info(void)
{
	esb_ota_handle_query_info();
}

static void esb_remote_cmd_ota_abort(void)
{
	esb_ota_request_abort();
}

static void esb_remote_cmd_ota_suppress(void)
{
	connection_set_ota_suppressed(true);
#if CONFIG_CONNECTION_RAW_COLLECTION
	connection_stop_raw_collection();
#endif
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_SUCCESS);
}

static void esb_remote_cmd_ota_unsuppress(void)
{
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

static bool esb_pong_is_legacy(uint8_t flag)
{
	/* The two allocated legacy command ranges exclude reserved flags. */
	return flag <= ESB_PONG_FLAG_WOM_CONTROL
		|| (flag >= ESB_PONG_FLAG_OTA_QUERY_INFO
		    && flag <= ESB_PONG_FLAG_DATA_COLLECT_METADATA);
}

static const char *esb_remote_cmd_name(uint8_t flag)
{
	for (size_t i = 0; i < ARRAY_SIZE(esb_remote_cmds); i++) {
		if (esb_remote_cmds[i].flag == flag) {
			return esb_remote_cmds[i].name;
		}
	}
	return "UNKNOWN";
}

/* ── OTA packet queue (ISR → thread) ─────────────────────────────
 * OTA packets received in ESB ISR are queued here and processed
 * in the connection thread where flash/logging is safe. */
#define OTA_RX_QUEUE_SIZE 16
static struct {
	uint8_t data[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
	uint8_t length;
} ota_rx_queue[OTA_RX_QUEUE_SIZE];
static atomic_t ota_rx_head;
static atomic_t ota_rx_tail;

// Server time synchronization for TDMA scheduling (using ticks)
static bool server_time_synced = false;

static int64_t net_tick_difference(uint32_t a, uint32_t b)
{
	uint32_t difference = a - b;
	return difference < 0x80000000U ? (int64_t)difference
		: (int64_t)difference - 0x100000000LL;
}

/* Reassemble a wrapping 32-bit kernel-tick stamp onto the 64-bit monotonic
 * timeline: the nearest 64-bit value whose low 32 bits equal short_ticks.
 * Valid for stamps within +/-2^31 kernel ticks of the current time. */
static inline uint64_t kernel_ticks_extend32(uint32_t short_ticks)
{
	uint64_t now = k_uptime_ticks();
	uint64_t candidate = (now & ~(uint64_t)0xFFFFFFFFULL) | short_ticks;
	int64_t diff = (int64_t)(candidate - now);
	if (diff < -(int64_t)0x80000000LL) {
		candidate += 0x100000000ULL;
	} else if (diff > (int64_t)0x7FFFFFFFLL) {
		candidate -= 0x100000000ULL;
	}
	return candidate;
}

struct esb_sync_filter {
	uint32_t offset;
	uint32_t last_local_ticks;
	uint32_t reference_offset;
	uint32_t reference_local_ticks;
	int32_t skew_ppb;
	uint32_t update_count;
	bool initialized;
	/* Ticks the offset's reference lagged receiver time (PING TX END to PING
	 * RX) at the last own PONG; profile 0 keeps the ACK RX reference. */
	int8_t receiver_lag;
	/* Smoothed ACK delay (PING TX END to ACK RX) in 1/16 tick, 0 until
	 * measured: how far the ACK RX reference lags receiver time. */
	int16_t ack_delay16;
};
static struct esb_sync_filter sync_filter;

static uint32_t g_last_rx_raw_ticks = 0;
static int64_t g_last_sync_timestamp = 0;
#define TIME_SYNC_TIMEOUT_MS 15000

// Clock skew compensation (tracker vs receiver crystal frequency difference)
#define SKEW_REF_REFRESH_TICKS (60 * 32768)  // Refresh skew reference every ~60s

// Minimum RTT tracking for PONG acceptance threshold and diagnostics.
// Init to ~305µs (10 ticks): conservative estimate for clean 2Mbps ESB RTT.
static uint32_t g_min_rtt_ticks = 10;
static uint32_t g_min_rtt_age = 0; // PONGs since last min_rtt update
#define MIN_RTT_AGE_LIMIT 120      // Age out after ~120 PONGs (~2 min at 1/s)
#define MIN_RTT_CEILING   20       // Never age beyond this (conservative upper bound)

#define RECEIVER_RESTART_BACKWARD_TICKS (32768U * 2U)
static uint32_t receiver_restart_detections;
// Warm-up counter: first few PONGs use faster EMA for quick convergence
#define SYNC_WARM_UP_COUNT 5

#if defined(CONFIG_LOG) && defined(CONFIG_LOG_MAX_LEVEL) && (CONFIG_LOG_MAX_LEVEL >= LOG_LEVEL_DBG) && defined(LOG_LEVEL) && (LOG_LEVEL >= LOG_LEVEL_DBG)
#define ESB_TRACK_LAST_TX 1
#else
#define ESB_TRACK_LAST_TX 0
#endif

#if ESB_TRACK_LAST_TX
// Track last sent packet for TX_FAILED diagnostics
struct last_tx_info {
	uint8_t type;        // First byte of payload (packet type)
	bool noack;          // noack flag
	uint8_t length;      // Packet length
	int64_t timestamp;   // When it was sent
};
static struct last_tx_info last_tx = {0};
#endif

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

static bool esb_remote_command_supported(uint8_t cmd)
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

static int esb_remote_command_execute(uint8_t cmd)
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
		return esb_remote_cmd_shutdown();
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
		return esb_remote_cmd_data_collect_batch_on();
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
				esb_remote_cmds[i].fn();
			}
			return 0;
		}
	}
	LOG_WRN("Unknown remote command: 0x%02X", cmd);
	return -EINVAL;
}

static uint8_t tracker_id = 0;
static void set_tracker_id(uint8_t id)
{
	tracker_id = id;
}

// --- esb_write() rate logging ---
static uint32_t esb_write_calls = 0;
static uint32_t esb_write_queued = 0;
static uint32_t esb_write_dup_queued = 0;
static uint32_t esb_write_dropped = 0;
static int64_t esb_rate_last_ts = 0;

void esb_write_rate_tick(void)
{
	int64_t now = k_uptime_get();
	if (esb_rate_last_ts == 0) {
		esb_rate_last_ts = now;
	}
	esb_write_calls++;
	if (now - esb_rate_last_ts >= 5000) {
		LOG_INF(
			"esb_write rate: calls=%u/s queued=%u/s dup=%u/s drop=%u/s",
			esb_write_calls / 5,
			esb_write_queued / 5,
			esb_write_dup_queued / 5,
			esb_write_dropped / 5
		);
		esb_write_calls = 0;
		esb_write_queued = 0;
		esb_write_dup_queued = 0;
		esb_write_dropped = 0;
		esb_rate_last_ts = now;
	}
}

// ESB recovery mechanism for persistent ENOMEM errors
static uint32_t consecutive_enomem_errors = 0;
static int64_t last_enomem_time = 0;
static atomic_t tx_failed_pop_pending;
#define ENOMEM_ERROR_THRESHOLD 3    // Force recovery after N consecutive errors
#define ENOMEM_ERROR_WINDOW_MS 1000 // Reset counter if no error for this duration

static void drop_failed_tx_payload(void)
{
	int err = esb_pop_tx();

	if (err == 0) {
		LOG_DBG("Dropped failed TX payload from ESB FIFO");
	} else if (err == -EBUSY) {
		atomic_set(&tx_failed_pop_pending, 1);
		LOG_DBG("Deferring failed TX payload drop: ESB busy");
	} else if (err != -ENODATA) {
		LOG_WRN("Failed to drop failed TX payload: %d", err);
	}
}

static void drop_failed_tx_payload_if_pending(void)
{
	if (atomic_cas(&tx_failed_pop_pending, 1, 0)) {
		drop_failed_tx_payload();
	}
}

static void esb_start_queued_tx(void)
{
	int tx_ret = esb_start_tx();
#ifdef CONFIG_RELAY_LEDGER_TIMING
	if (ledger_source_tx_pending) ledger_source_tx_start = tx_ret;
#endif

	if (tx_ret != 0 && tx_ret != -EBUSY && tx_ret != -ENODATA) {
		LOG_WRN("esb_start_tx failed: %d", tx_ret);
	}
}

struct esb_sync_sample {
	uint32_t local_ticks;
	uint32_t offset;
};

static int64_t esb_sync_filter_update(
	struct esb_sync_filter *state, const struct esb_sync_sample *sample
)
{
	int64_t innovation = 0;
	uint32_t prev_sync_local_ticks = state->last_local_ticks;
	state->last_local_ticks = sample->local_ticks;

	if (!state->initialized) {
		state->offset = sample->offset;
		state->reference_offset = sample->offset;
		state->reference_local_ticks = sample->local_ticks;
		state->skew_ppb = 0;
		state->update_count = 0;
		state->initialized = true;
	} else {
		uint32_t delta_from_ref = sample->local_ticks - state->reference_local_ticks;
		int64_t predicted_drift = (int64_t)state->skew_ppb
			* delta_from_ref / 1000000000LL;
		uint32_t predicted_offset = state->reference_offset + (uint32_t)predicted_drift;
		innovation = net_tick_difference(sample->offset, predicted_offset);
		if (innovation > 32000 || innovation < -32000) {
			state->offset = sample->offset;
			state->reference_offset = sample->offset;
			state->reference_local_ticks = sample->local_ticks;
			state->skew_ppb = 0;
			state->update_count = 0;
		} else {
			if (delta_from_ref >= 32768) {
				int64_t total_drift = net_tick_difference(sample->offset, state->reference_offset);
				int64_t raw_skew_ppb = total_drift * 1000000000LL / delta_from_ref;
				int64_t filtered_skew = (int64_t)state->skew_ppb
					+ (raw_skew_ppb - state->skew_ppb) / 4;
				state->skew_ppb = (int32_t)CLAMP(filtered_skew, INT32_MIN, INT32_MAX);
			}
			state->update_count++;
			uint32_t delta_since_sync = sample->local_ticks - prev_sync_local_ticks;
			uint32_t predicted_current = state->offset
				+ (uint32_t)((int64_t)state->skew_ppb * delta_since_sync / 1000000000LL);
			int64_t offset_innovation = net_tick_difference(sample->offset, predicted_current);
			if (state->update_count <= SYNC_WARM_UP_COUNT) {
				state->offset = predicted_current + (uint32_t)((offset_innovation * 3 + 2) / 4);
			} else {
				state->offset = predicted_current + (uint32_t)((offset_innovation + 2) / 4);
			}
			if (delta_from_ref > SKEW_REF_REFRESH_TICKS) {
				state->reference_offset = sample->offset;
				state->reference_local_ticks = sample->local_ticks;
			}
		}
	}
	return innovation;
}

static void esb_clear_time_sync_state(void)
{
	/* A new clock acquisition cannot inherit delivery evidence or grants. */
	control_seen = false;
	control_member_history = 0;
	relayed_confirm_seen = false;
	server_time_synced = false;
	sync_filter.initialized = false;
	g_last_sync_timestamp = 0;
	g_last_rx_raw_ticks = 0;
	sync_filter.last_local_ticks = 0;
	sync_filter.offset = 0;
	sync_filter.skew_ppb = 0;
	sync_filter.reference_offset = 0;
	sync_filter.reference_local_ticks = 0;
	g_min_rtt_ticks = 10;
	sync_filter.update_count = 0;
	sync_filter.receiver_lag = 0;
	sync_filter.ack_delay16 = 0;
}

static void esb_presence_reset(void);

/* The receiver restarted (or confirmed a different control session). The
 * old clock and announcements cannot survive into the new channel proof. */
static void esb_reset_receiver(void)
{
	channel_wait_normal = true;
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	atomic_set(&channel_redirect_pending, false);
	channel_confirmed = false;
	channel_legacy_peer = false;
	ping_channel_confirm_sent = false;
	ping_pending = false;
	esb_presence_reset();
	esb_clear_time_sync_state();
	esb_wom_reset();
	connection_request_ping_resync();
}

/* LFCLK stopped or changed source. Retire pre-switch timestamps, active/staged
 * schedules, and in-flight PINGs, then reacquire time and layout on the current
 * channel without discarding same-channel proof or pairing state. */
void esb_on_lfclk_switched(void)
{
	unsigned key = irq_lock();
	if (!esb_initialized || radio_user_disabled || esb_conn_state == ESB_ST_PAIRING) {
		irq_unlock(key);
		return;
	}
	channel_wait_normal = true;
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	ping_pending = false;
	esb_presence_reset();
	esb_clear_time_sync_state();
	memset(ping_history, 0, sizeof(ping_history));
	irq_unlock(key);
	connection_request_ping_resync();
}

/* A staged profile 1 activates: control frame and the profile-1 schedule run on receiver
 * time, so the filter leaves the profile-0 reference. Returns the shift. */
int32_t esb_adopt_receiver_time(void)
{
	unsigned key = irq_lock();
	int32_t lag = sync_filter.receiver_lag;
	sync_filter.receiver_lag = 0;
	sync_filter.offset += (uint32_t)lag;
	sync_filter.reference_offset += (uint32_t)lag;
	layout_confirm_time = k_uptime_get_32();
	irq_unlock(key);
	return lag;
}

/* Profile 1 ends: every member returns to the ACK RX reference at the same
 * activation tick, rather than one by one at its next own PONG (a still
 * warming filter moved most of the way and its neighbours not at all).
 * Returns the shift. */
int32_t esb_restore_ack_reference(void)
{
	unsigned key = irq_lock();
	int32_t lag = (sync_filter.ack_delay16 + 8) >> 4;
	sync_filter.receiver_lag = (int8_t)lag;
	sync_filter.offset -= (uint32_t)lag;
	sync_filter.reference_offset -= (uint32_t)lag;
	irq_unlock(key);
	return -lag;
}

uint32_t esb_get_ping_backoff_ms(void)
{
	return ping_failures >= PING_BACKOFF_LVL1_THRESHOLD ? PING_BACKOFF_LVL1_MS : 0;
}

bool clock_status = false;
/* Each preparation owns a reference through admission and queueing, so an
 * earlier TX completion cannot stop the clock beneath a waiting successor. */
static atomic_t tx_clock_users;

static void esb_release_tx_clock(bool keep_clock_warm)
{
	atomic_dec(&tx_clock_users);
	if (keep_clock_warm) {
		return;
	}
#if !defined(CONFIG_SOC_SERIES_NRF54L)
	if (esb_is_idle() && esb_conn_state != ESB_ST_PAIRING && !connection_get_data_collection()) {
		clocks_stop();
	}
#endif
}

#if defined(CONFIG_CLOCK_CONTROL_NRF)
static struct onoff_manager *clk_mgr;

/* Starters may sleep, but stop is also called by the ESB interrupt. */
static K_MUTEX_DEFINE(clocks_start_lock);
static K_SEM_DEFINE(clocks_start_sem, 0, 1);
static struct onoff_client clocks_start_client;
static int clocks_start_result;
static uint32_t clocks_stop_generation;
/* A failed release must not be mistaken for a released reference. */
static bool clocks_hf_owned;

static void clocks_start_complete(struct onoff_manager *mgr, struct onoff_client *cli,
				  uint32_t state, int res)
{
	ARG_UNUSED(mgr);
	ARG_UNUSED(cli);
	ARG_UNUSED(state);
	clocks_start_result = res;
	k_sem_give(&clocks_start_sem);
}

static uint32_t clocks_capture_generation(void)
{
	unsigned key = irq_lock();
	uint32_t generation = clocks_stop_generation;
	irq_unlock(key);
	return generation;
}

static int clocks_init(void)
{
	clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!clk_mgr) {
		LOG_ERR("Unable to get the Clock manager");
		return -ENOTSUP;
	}

	return 0;
}

SYS_INIT(clocks_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static int clocks_start_generation(uint32_t generation)
{
	int err = 0;
	k_mutex_lock(&clocks_start_lock, K_FOREVER);

	unsigned key = irq_lock();
	if (generation != clocks_stop_generation) {
		irq_unlock(key);
		err = -ECANCELED;
		goto out;
	}
	if (clock_status) {
		irq_unlock(key);
		goto out;
	}
	if (clocks_hf_owned) {
		/* A previous release failed; do not acquire an unrepresented ref. */
		irq_unlock(key);
		err = -EIO;
		goto out;
	}
	irq_unlock(key);

	/* The callback may run before onoff_request returns. The client and
	 * semaphore persist until notification, including across ISR completion. */
	sys_notify_init_callback(&clocks_start_client.notify, clocks_start_complete);
	err = onoff_request(clk_mgr, &clocks_start_client);
	if (err < 0) {
		LOG_ERR("Clock request failed: %d", err);
		goto out;
	}
	k_sem_take(&clocks_start_sem, K_FOREVER);
	err = clocks_start_result;
	if (err < 0) {
		LOG_ERR("Clock could not be started: %d", err);
		goto out;
	}

	key = irq_lock();
	clocks_hf_owned = true;
	if (generation != clocks_stop_generation) {
		/* Stop won while this request was in flight. Release only the
		 * successfully acquired reference, without publishing radio clocks. */
		int release_err = onoff_release(clk_mgr);
		if (release_err >= 0) {
			clocks_hf_owned = false;
		}
		irq_unlock(key);
		if (release_err < 0) {
			LOG_ERR("Canceled clock release failed: %d", release_err);
		}
		err = -ECANCELED;
		goto out;
	}

#if NRF_CLOCK_HAS_PLL
	/* MLTPAN-20: CLOCK PLL must be running for radio (nRF54L and later). */
	nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART);
#endif

#if defined(CONFIG_SOC_SERIES_NRF54L)
	/* -EALREADY still acquires a constlat reference, so every published
	 * HFXO epoch owns one matching constlat request. */
	(void)nrfx_power_constlat_mode_request();
	/* Arm idle release even if the first TX is refused. Later TXs only defer it. */
	last_tx_time = k_uptime_get();
#endif
	clock_status = true;
	irq_unlock(key);
#if defined(CONFIG_SOC_SERIES_NRF54L)
	esb_signal_wake();
#endif
	err = 0;
out:
	k_mutex_unlock(&clocks_start_lock);
	return err;
}

int clocks_start(void)
{
	/* Capture before waiting for another starter; a later stop wins. */
	return clocks_start_generation(clocks_capture_generation());
}

void clocks_stop(void)
{
	unsigned key = irq_lock();
	if (atomic_get(&tx_clock_users) != 0) {
		irq_unlock(key);
		return;
	}

	/* LF synthesizer uses HFXO as its source, including during startup. */
	if (IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH)) {
		irq_unlock(key);
		LOG_DBG("HF clock kept running for LF_SYNTH");
		return;
	}

	/* Invalidate queued and in-flight starts even before they are ready. */
	++clocks_stop_generation;
	if (!clocks_hf_owned) {
		irq_unlock(key);
		return;
	}

	int err = onoff_release(clk_mgr);
	if (err >= 0) {
		clocks_hf_owned = false;
#if defined(CONFIG_SOC_SERIES_NRF54L)
		if (clock_status) {
			(void)nrfx_power_constlat_mode_free();
		}
#endif
		clock_status = false;
	}
	irq_unlock(key);

	if (err < 0) {
		LOG_ERR("Clock release failed: %d", err);
	} else {
		LOG_DBG("HF clock stop request");
	}
}

#else
BUILD_ASSERT(false, "No Clock Control driver");
#endif

/* ---------------------------------------------------------------------------
 * Receiver-presence link supervision (link_supervision.h) and raw RX
 * arbitration for relay windows (relay.c / relay_radio.c).
 * ------------------------------------------------------------------------- */
static uint32_t esb_age_ms(uint32_t now, uint32_t then, bool seen)
{
	return seen ? now - then : LINK_AGE_NEVER;
}

/* Caller holds irq_lock. Own PONG age counts from session start until the
 * first PONG, matching the legacy rule. */
static struct link_inputs esb_link_inputs_locked(uint32_t now)
{
	struct link_inputs in = {
		.own_pong_age_ms = now - own_pong_time,
		.heard_age_ms = esb_age_ms(now, receiver_heard_time, receiver_heard_seen),
		.relayed_age_ms = esb_age_ms(now, relayed_confirm_time,
			relayed_confirm_seen && control_seen && sync_filter.initialized && !layout_stale && tdma_is_enabled()
				&& control_epoch == tdma_get_config_epoch()
				&& relay_timeline_active.valid && relay_direct_anchor.valid
				&& relay_direct_anchor.frame == control_frame),
	};
	uint32_t own_heard = now - own_pong_time;
	if (own_pong_seen && own_heard < in.heard_age_ms) {
		in.heard_age_ms = own_heard;
	}
	return in;
}

enum link_state esb_link_state(void)
{
	unsigned key = irq_lock();
	struct link_inputs in = esb_link_inputs_locked(k_uptime_get_32());
	bool searching = channel_search || channel_wait_normal || atomic_get(&channel_redirect_pending);
	irq_unlock(key);
	return searching ? LINK_LOST : link_classify(&in);
}

static bool esb_presence_eligible_locked(void)
{
	return esb_initialized && esb_conn_state != ESB_ST_PAIRING && !channel_search
		&& !channel_wait_normal && !atomic_get(&channel_redirect_pending);
}

bool esb_link_wants_presence(void)
{
	unsigned key = irq_lock();
	struct link_inputs in = esb_link_inputs_locked(k_uptime_get_32());
	bool eligible = esb_presence_eligible_locked();
	irq_unlock(key);
	return eligible && link_wants_presence(&in);
}

bool esb_raw_rx_begin(void)
{
	unsigned key = irq_lock();
	bool ok = esb_initialized && !radio_user_disabled && esb_conn_state != ESB_ST_PAIRING
		&& !channel_search && !channel_wait_normal && !atomic_get(&channel_redirect_pending)
		&& !atomic_get(&raw_rx_blocked) && !writer_air && !raw_rx_active
		&& clock_status && esb_is_idle() && !esb_ota_is_active()
		&& !connection_get_data_collection();
	if (ok) {
		raw_rx_active = true;
	}
	irq_unlock(key);
	return ok;
}

void esb_raw_rx_end(void)
{
#if defined(CONFIG_CONNECTION_RELAY)
	if (!relay_radio_faulted())
#endif
		raw_rx_active = false;
}

/* Lifecycle paths (init, deinit, retune, channel control, OTA handoff) block
 * new raw windows and wait out an active one. Windows are bounded by a slot
 * or a PING window (< 10 ms) and run at a higher priority than any caller. */
int esb_raw_rx_quiesce(void)
{
	atomic_inc(&raw_rx_blocked);
	for (int i = 0; raw_rx_active && i < 2000; i++) {
		k_busy_wait(10);
	}
	unsigned key = irq_lock();
	bool active = raw_rx_active;
	irq_unlock(key);
	if (active) {
		/* Refusal owns no block token. The active owner must end itself. */
		atomic_dec(&raw_rx_blocked);
		return -ETIMEDOUT;
	}
	return 0;
}

void esb_raw_rx_resume(void)
{
	atomic_dec(&raw_rx_blocked);
}

/* Writer side: after TDMA admission, own the air until TX starts. A conflict
 * invalidates this attempt; waiting here would consume the reserved budget. */
static int esb_air_claim(void)
{
	unsigned key = irq_lock();
	if (raw_rx_active) {
		irq_unlock(key);
		presence_stats.air_timeouts++;
		return -EBUSY;
	}
	writer_air = true;
	irq_unlock(key);
	return 0;
}

static void esb_air_release(void)
{
	writer_air = false;
}

int esb_relay_clock(bool hold)
{
	if (!hold) {
		esb_release_tx_clock(false);
		return 0;
	}
	atomic_inc(&tx_clock_users);
	/* The reference prevents clocks_stop while the existing HFXO is used. */
	int err = clock_status ? 0 : clocks_start();
	if (err) {
		atomic_dec(&tx_clock_users);
	}
	return err;
}

bool esb_receiver_relay_aware(void)
{
	return own_pong_seen && relay_pong_is_extended(own_pong_length);
}

/* Caller has already selected relay and sampled the network clock. */
static inline bool esb_lease_at(uint32_t receiver_ticks)
{
	return control_seen && relay_timeline_active.valid
		&& relay_runtime_direct_granted(&relay_direct_anchor, receiver_ticks)
		&& (uint32_t)(k_uptime_get_32() - layout_confirm_time) < RELAY_LAYOUT_GRANT_MS;
}

/* relay admission already has a network-clock sample. Validate its lease without
 * projecting the same clock again inside the slot's final check. */
#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated
 * attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
bool esb_relay_granted_at(uint32_t receiver_ticks)
{
	return !tdma_layout_withdrawn() && tdma_profile_get() && esb_lease_at(receiver_ticks);
}

/* Data may use the current layout: not withdrawn, and with a relay-aware
 * receiver, confirmed within RELAY_LAYOUT_GRANT_MS. A tracker that missed a
 * layout announcement therefore falls silent before that layout activates. */
#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
bool esb_layout_granted(void)
{
	if (tdma_layout_withdrawn() || layout_stale) {
		return false;
	}
	if (tdma_profile_get()) {
		struct esb_network_clock clock;
		return control_seen && esb_get_network_clock(&clock) && esb_lease_at(clock.receiver_ticks);
	}
	if (!esb_receiver_relay_aware()) {
		return true;
	}
	unsigned key = irq_lock();
	bool granted = layout_confirm_seen
		&& (uint32_t)(k_uptime_get_32() - layout_confirm_time) < RELAY_LAYOUT_GRANT_MS;
	irq_unlock(key);
	return granted;
}

/* Stage a pending layout announced in a trailer whose PONG carried receiver
 * timestamp t2. Without one, nothing is pending at the receiver any more. */
static void esb_stage_from_trailer(const struct relay_pong_trailer *trailer, uint32_t t2)
{
	if (!trailer->pending) {
		tdma_stage_clear();
		return;
	}
	int slot = relay_member_slot(trailer->pending_member_mask, tracker_id);
	/* Place a profile-1 activation on our profile-0 clock: the quiet zone
	 * and promotion then fall on the receiver's activation tick. */
	uint32_t lag = (trailer->pending_total & 0x80U) ? (uint32_t)(int32_t)sync_filter.receiver_lag : 0U;
	(void)tdma_stage_config(slot >= 0 ? (uint8_t)slot : TDMA_SLOT_UNASSIGNED,
		trailer->pending_total, trailer->pending_slot_ticks, trailer->pending_epoch,
		t2 + (uint32_t)trailer->activation_units * RELAY_ACTIVATION_UNIT_TICKS - lag);
}

uint8_t esb_get_radio_channel(void)
{
	return radio_channel;
}

#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
/* Length zero includes construction failures. Target identifies the same source
 * opportunity as the maximum; maxima from different phases are never added. */
static struct { uint32_t count, maximum, target; } source_irq_probe[256];
#endif

void esb_print_link_status(void)
{
#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
    for (unsigned i = 0; i < ARRAY_SIZE(source_irq_probe); i++) {
        unsigned key = irq_lock();
        uint32_t count = source_irq_probe[i].count;
        uint32_t maximum = source_irq_probe[i].maximum;
        uint32_t target = source_irq_probe[i].target;
        irq_unlock(key);
        if (count) printk("irq_probe source length=%u count=%u max=%u target=%u cycles\n",
                          i, count, maximum, target);
    }
#endif
	printk("link: direct_fail admit=%u air=%u final=%u\n",
		direct_fail[0], direct_fail[1], direct_fail[2]);
	unsigned key = irq_lock();
	uint32_t now = k_uptime_get_32();
	struct link_inputs in = esb_link_inputs_locked(now);
	bool stale = layout_stale;
	uint32_t failures = ping_failures;
	irq_unlock(key);
#if defined(CONFIG_CONNECTION_RELAY)
	printk("link: maint granted=%u sent=%u pong=%u late=%u lag_max=%u\n",
		relay_maintenance_granted, maintenance_sent, maintenance_pong, relay_maintenance_late, relay_maintenance_lag_max);
#endif
	printk("link: profile=%u control_received=%u control_missed=%u session=%u frame=%u\n",
		tdma_profile_get(), control_received, control_missed, control_session, control_frame);
	printk(
		"link: control_copies first=%u second=%u repeat_seen=%u\n",
		control_first_received,
		control_repeat_received,
		control_repeat_seen
	);
	printk(
		"link: control_repeat_reject decode=%u layout=%u epoch=%u slot=%u order=%u sync=%u\n",
		control_repeat_reject[0],
		control_repeat_reject[1],
		control_repeat_reject[2],
		control_repeat_reject[3],
		control_repeat_reject[4],
		control_repeat_reject[5]
	);
	printk("link: control_reject decode=%u layout=%u epoch=%u slot=%u order=%u sync=%u\n",
		control_reject[0], control_reject[1], control_reject[2], control_reject[3],
		control_reject[4], control_reject[5]);
	printk("link: control_thread late=%u lag_max=%u\n", control_open_late, control_open_lag_max);
	for (unsigned i = 0; i < ARRAY_SIZE(control_open_hist); i++) {
		printk("link: control_open_lag=%u received=%u missed=%u\n", i,
			control_open_hist[i][0], control_open_hist[i][1]);
	}
	printk("link: control_rx no_address=%u address_timeout=%u crc_fail=%u\n",
		control_no_address, control_address_timeout, control_crc_fail);
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
	printk("link: cycles control_process_max=%u control_prepare_max=%u wait_tx_max=%u control_poll_max=%u\n",
		control_cycles_max, maintenance_prepare_cycles_max, direct_start_cycles_max, control_poll_cycles_max);
#endif
	printk("link: control_window clock=%u busy=%u capture=%u take=%u stale_end=%u no_end=%u\n",
		control_window_fail[0], control_window_fail[1], control_window_fail[2],
		control_window_fail[3], control_window_fail[4], control_window_fail[5]);
	printk("link: control_err ticks last=%d min=%d max=%d\n", control_err_last, control_err_min, control_err_max);
	tdma_print_stream_refusals();
	static const char *const states[] = {"healthy", "degraded", "lost"};
	printk("link: state=%s own_age=%u heard_age=%d relayed_age=%d ping_failures=%u layout_stale=%u\n",
		states[esb_link_state()], in.own_pong_age_ms,
		in.heard_age_ms == LINK_AGE_NEVER ? -1 : (int)in.heard_age_ms,
		in.relayed_age_ms == LINK_AGE_NEVER ? -1 : (int)in.relayed_age_ms,
		failures, stale);
	printk("link: overheard_pongs=%u sync_ok=%u sync_rejected=%u layout_followed=%u layout_stale_events=%u relayed_confirms=%u air_timeouts=%u\n",
		presence_stats.pongs, presence_stats.sync_accepted, presence_stats.sync_rejected,
		presence_stats.layout_followed, presence_stats.layout_stale,
		presence_stats.relayed_confirms, presence_stats.air_timeouts);
}

static struct k_thread clocks_thread_id;
static K_THREAD_STACK_DEFINE(clocks_thread_id_stack, 512);

// Wrapper function with correct signature for k_thread_entry_t
static void clocks_start_wrapper(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg3);
	int err = clocks_start_generation((uint32_t)(uintptr_t)arg1);
	if (err == 0 && (bool)(uintptr_t)arg2) {
		k_thread_priority_set(k_current_get(), CLOCK_INIT_THREAD_PRIORITY);
		clock_init_external();
	}
}

static void clocks_request_start_internal(uint32_t delay_us, bool init_lf)
{
	/* Snapshot at submission, rather than when the delayed worker runs. */
	uint32_t generation = clocks_capture_generation();
	k_thread_create(
		&clocks_thread_id,
		clocks_thread_id_stack,
		K_THREAD_STACK_SIZEOF(clocks_thread_id_stack),
		clocks_start_wrapper,
		(void *)(uintptr_t)generation,
		(void *)(uintptr_t)init_lf,
		NULL,
		CLOCKS_START_THREAD_PRIORITY,
		0,
		K_USEC(delay_us)
	);
}

void clocks_request_start(uint32_t delay_us)
{
	clocks_request_start_internal(delay_us, false);
}

static void esb_ping_timeout(int64_t now)
{
	bool threshold_reached = false;
	unsigned key = irq_lock();
	if (ping_pending && now >= ping_send_time
	    && now - ping_send_time > (get_ping_interval_ms() - 100)) {
		ping_pending = false;
		ping_success_streak = 0;
		/* While peers relay our data and the receiver is audible, a lost own
		 * PING is not a lost connection: never escalate toward shutdown. */
		struct link_inputs in = esb_link_inputs_locked((uint32_t)now);
		if (!(in.heard_age_ms < LINK_PRESENCE_TIMEOUT_MS
		      && in.relayed_age_ms < LINK_RELAYED_TIMEOUT_MS)) {
			ping_failures++;
			if (ping_failures == TX_ERROR_THRESHOLD) {
				connection_error_start_time = now;
				esb_conn_state = ESB_ST_RECOVERING;
				threshold_reached = true;
			}
		}
	}
	irq_unlock(key);
	if (threshold_reached) {
		esb_signal_wake();
		LOG_WRN("Ping failure threshold reached (%d failures), starting timeout timer",
			TX_ERROR_THRESHOLD);
	}
}

/* Caller holds irq_lock (or runs in the RX ISR). */
static void esb_note_delivery_locked(uint32_t now)
{
	relayed_confirm_time = now;
	relayed_confirm_seen = true;
	presence_stats.relayed_confirms++;
	ping_failures = 0;
	ping_success_streak = 0;
	connection_error_start_time = 0;
	shutdown_requested = false;
	esb_conn_state = ESB_ST_PAIRED;
	set_status(SYS_STATUS_CONNECTION_ERROR, false);
}

static void esb_receive_pong(const struct esb_payload *payload)
{
	if (payload->data[0] == ESB_PONG_TYPE) {
		// check CRC first
		uint8_t crc_calc = crc8_ccitt(0x07, payload->data, ESB_PONG_LEN - 1);
		if (payload->data[ESB_PONG_LEN - 1] != crc_calc) {
			LOG_WRN("PONG CRC mismatch");
			return;
		}
		uint8_t rx_id = payload->data[1];
		if (rx_id != tracker_id) {
			return;
		}
		uint8_t pong_flags = payload->data[7];
		/* OTA status ACK cancellation is not a PING/time-sync reply. */
		if (pong_flags == ESB_PONG_FLAG_OTA_ABORT && esb_ota_is_active()) {
			esb_ota_request_abort();
			return;
		}
		if (!ping_pending || payload->data[2] != ping_ctr_sent) {
			return;
		}
		if (pong_flags == ESB_PONG_FLAG_CHANNEL_CONFIRM) {
			uint8_t advertised = payload->data[8];
			if (!ping_channel_confirm_sent || advertised > 100
			    || payload->data[9] != ESB_CHANNEL_CONFIRM_VERSION
			    || payload->data[10] != 0 || payload->data[11] != 0) {
				return;
			}
			channel_confirm_capable = true;
			channel_legacy_peer = false;
			if (advertised != radio_channel) {
				/* IRQ publishes intent; only the idle TX owner retunes. */
				channel_confirmed = false;
				channel_redirect = advertised;
				atomic_set(&channel_redirect_pending, true);
				channel_wait_normal = true;
				atomic_set(&channel_found, false);
				ping_pending = false;
				esb_signal_wake();
				connection_signal_wake();
				return;
			}
			channel_confirmed = true;
		} else {
			if (!esb_pong_is_legacy(pong_flags)) {
				return;
			}
			if (ping_channel_confirm_sent && !channel_confirm_capable) {
				channel_legacy_peer = true;
			}
			if (!channel_confirmed && !channel_legacy_peer) {
				return;
			}
		}
		if (atomic_get(&channel_redirect_pending)) {
			return;
		}
		bool was_extended = own_pong_seen && relay_pong_is_extended(own_pong_length);
		own_pong_time = k_uptime_get();
		own_pong_seen = true;
		/* The RX ISR publishes the complete command before the owner can run. */
		esb_signal_wake();
		receiver_heard_time = own_pong_time;
		receiver_heard_seen = true;
		own_pong_length = (uint8_t)payload->length;
		if (was_extended && !relay_pong_is_extended(own_pong_length)) {
			connection_request_info_burst();
		}
		atomic_set(&channel_heard, true);
		uint8_t rx_ctr = payload->data[2];
		// set ping valid first
		if (tdma_profile_get()) {
			maintenance_pong++;
		}
		ping_pending = false;
		ping_failures = 0;
		esb_conn_state = ESB_ST_PAIRED;
		if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
			ping_success_streak++;
			if (ping_success_streak >= PING_RECOVERY_THRESHOLD) {
				set_status(SYS_STATUS_CONNECTION_ERROR, false);
				connection_error_start_time = 0;
				shutdown_requested = false;
				ping_success_streak = 0;
			}
		} else {
			ping_success_streak = 0;
		}

		uint32_t ping_rx_ticks = sys_get_be32(&payload->data[3]);

		// Find send ticks for this PONG's counter in history
		uint32_t ping_ticks_for_this_ctr = 0;
		uint32_t ping_ticks_kernel_for_this_ctr = 0;
		bool ping_history_valid = false;
		for (int i = 0; i < PING_HISTORY_SIZE; i++) {
			if (ping_history[i].valid && ping_history[i].counter == rx_ctr) {
				ping_ticks_for_this_ctr = ping_history[i].ping_ticks;
				ping_ticks_kernel_for_this_ctr = ping_history[i].ping_ticks_kernel;
				ping_history_valid = true;
				break;
			}
		}

		uint32_t rtt_us = 0;
		int16_t pong_sens_cdeg[3] = {0, 0, 0};
		uint8_t pong_sens_auto_axis = 0;
		uint16_t pong_sens_auto_revolutions = 0;
		bool receiver_clock_restarted = false;
		if (pong_flags == ESB_PONG_FLAG_SENS_SET) {
			// Special case: SENS_SET command repurposes time sync bytes for data
			// Skip time sync update; keep ISR integer-only to avoid FPU stacking
			pong_sens_cdeg[0] = (int16_t)((payload->data[3] << 8) | payload->data[4]);
			pong_sens_cdeg[1] = (int16_t)((payload->data[5] << 8) | payload->data[6]);
			pong_sens_cdeg[2] = (int16_t)((payload->data[8] << 8) | payload->data[9]);
		} else if (pong_flags == ESB_PONG_FLAG_SENS_AUTO) {
			pong_sens_auto_axis = payload->data[3];
			pong_sens_auto_revolutions
				= ((uint16_t)payload->data[4] << 8) | (uint16_t)payload->data[5];
			if (pong_sens_auto_revolutions == 0) {
				LOG_INF("Received SENS_AUTO data: axis=%u, revolutions=default", pong_sens_auto_axis);
			} else {
				LOG_INF(
					"Received SENS_AUTO data: axis=%u, revolutions=%u",
					pong_sens_auto_axis,
					pong_sens_auto_revolutions
				);
			}
		} else if (ping_history_valid) {
			uint32_t rx_difference = ping_rx_ticks - g_last_rx_raw_ticks;
			receiver_clock_restarted = sync_filter.initialized
				&& rx_difference > 0x80000000U
				&& 0U - rx_difference > RECEIVER_RESTART_BACKWARD_TICKS;
			if (receiver_clock_restarted) {
				receiver_restart_detections++;
				LOG_WRN(
					"Receiver clock restart detected old=%u new=%u count=%u",
					g_last_rx_raw_ticks,
					ping_rx_ticks,
					receiver_restart_detections
				);
				/* A restarted receiver may reuse the previous 8-bit
				 * layout epoch. Stop ordinary data until fresh channel
				 * proof, time sync and a usable NORMAL re-enable TDMA. */
				esb_reset_receiver();
				ping_failures = 0;
				/* Do not accept this pre-proof PONG as the new
				 * schedule or execute its control payload. */
				return;
			}
			// ====================================================================
			// RTT and Server Time Offset Calculation (Reference-Point Model)
			// ====================================================================
			// In ESB, the return path (ACK) has FIXED delay regardless of
			// retransmissions. All retransmission time is on the forward path.
			//
			// No retransmit:    T1 --[air]--> T2,  T4 <--[ACK]-- T3≈T2
			// With retransmit:  T1 --[fail]--[fail]--[air]--> T2
			//                   T4 <--[ACK]-- T3≈T2
			//
			// offset = T2 - T4 (constant one-way bias cancels for TDMA)
			// ====================================================================
			/* T4 = ACK RX stamp exported by the ESB lib (radio
			 * moment). Read the wrapping uint32 once; RTT keeps
			 * the kernel-domain pair, and only the network-domain
			 * view extends it to the nearest 64-bit epoch. */
			uint32_t t4_ticks = esb_last_ack_rx_ticks;
			uint32_t t4_net_ticks =
				(uint32_t)net_ticks_from_kernel64(kernel_ticks_extend32(t4_ticks));

			// Calculate full RTT: from PING send (T1) to PONG receive (T4)
			uint32_t rtt_ticks = t4_ticks - ping_ticks_kernel_for_this_ctr;
			rtt_us = k_ticks_to_us_floor32(rtt_ticks);

			// Track minimum RTT (no-retransmission baseline)
			// with aging: if min hasn't been refreshed in
			// MIN_RTT_AGE_LIMIT PONGs, nudge it upward by 1 tick
			// to recover from anomalously low measurements.
			if (rtt_ticks > 0 && rtt_ticks <= g_min_rtt_ticks) {
				g_min_rtt_ticks = rtt_ticks;
				g_min_rtt_age = 0;
			} else {
				g_min_rtt_age++;
				if (g_min_rtt_age >= MIN_RTT_AGE_LIMIT &&
				    g_min_rtt_ticks < MIN_RTT_CEILING) {
					g_min_rtt_ticks++;
					g_min_rtt_age = 0;
					LOG_DBG("min_rtt aged up to %u ticks", g_min_rtt_ticks);
				}
			}

			// log ping and rtt
			if (rtt_us > 1000) {
				LOG_DBG(
					"PONG ok, ack rtt=%u.%03u ms (ctr=%u)",
					(unsigned)(rtt_us / 1000),
					(unsigned)(rtt_us % 1000),
					rx_ctr
				);
			} else if (rtt_us < 1000) {
				LOG_DBG("PONG ok, ack rtt=%u us (ctr=%u)", (unsigned)rtt_us, rx_ctr);
			}

			/*
			 * Adaptive RTT acceptance threshold.
			 * Accept PONGs with RTT up to 4× min_rtt (handles minor
			 * retransmissions) or 1000µs absolute floor (during min_rtt
			 * warm-up when min is unreliable).
			 */
			uint32_t rtt_threshold_us = k_ticks_to_us_floor32(g_min_rtt_ticks * 4);
			if (rtt_threshold_us < 1000) {
				rtt_threshold_us = 1000;
			}
			/* The control frame owns profile-1 offset and skew; retain only PONG RTT statistics. */
			if (!tdma_profile_get() && rtt_us < rtt_threshold_us) {
				// Reference-point offset: T2 - T4
				// The constant one-way delay bias is the same for
				// all trackers and cancels out in TDMA slot alignment.
				// Decoupling from min_rtt avoids noise injection when
				// min_rtt ages/updates.
				uint32_t server_offset_ticks = ping_rx_ticks - t4_net_ticks;
				/* A relay join needs receiver time, not the ACK-delay-biased
				 * legacy reference. Match PING TX END to receiver PING RX;
				 * the SDK retains the successful attempt across retries.
				 * A tracker still scheduling a profile-0 layout keeps its
				 * peers' reference (it may keep that layout through a staged
				 * 0->1 switch) and adopts receiver time at activation. */
#if CONFIG_CONNECTION_RELAY
				/* TX END of the attempt this ACK answered, delivered with
				 * the ACK's own FIFO entry rather than a shared global. */
				uint32_t tx_end = (uint32_t)net_ticks_from_kernel64(
					kernel_ticks_extend32(payload->tx_end_ticks));
				struct relay_geometry bootstrap;
				if ((!tdma_is_enabled() || channel_wait_normal)
					&& own_trailer_valid && own_trailer.pending
					&& relay_geometry_from_bootstrap(
						own_trailer.pending_total,
						own_trailer.pending_slot_ticks,
						&bootstrap
					)) {
					server_offset_ticks = ping_rx_ticks - tx_end;
					/* Do not mix the legacy ACK reference into this sample. */
					sync_filter.initialized = false;
				}
#endif

				g_last_rx_raw_ticks = ping_rx_ticks;
				g_last_sync_timestamp = k_uptime_get();
				struct esb_sync_sample sample = {
					.local_ticks = ping_ticks_for_this_ctr,
					.offset = server_offset_ticks,
				};
				bool initialized = sync_filter.initialized;
				uint32_t old_offset = sync_filter.offset;
				int64_t innovation = esb_sync_filter_update(&sync_filter, &sample);
#if CONFIG_CONNECTION_RELAY
				int64_t lag = net_tick_difference(ping_rx_ticks - tx_end, sync_filter.offset);
				sync_filter.receiver_lag = lag == (int8_t)lag ? (int8_t)lag : 0;
				int32_t ack16 = (int32_t)(t4_net_ticks - tx_end) * 16;
#ifdef CONFIG_RELAY_ACQUISITION_TRACE
				LOG_INF("acq own t2=%u epoch=%u innovation=%d skew=%d delay=%d lag=%d",
					ping_rx_ticks, payload->data[11], (int32_t)innovation,
					sync_filter.skew_ppb, ack16 / 16, (int)sync_filter.receiver_lag);
#endif
				if (ack16 > 0 && ack16 < 32 * 16) {
					int32_t old16 = sync_filter.ack_delay16;
					sync_filter.ack_delay16 = (int16_t)(old16 ? old16 + (ack16 - old16) / 4 : ack16);
				}
#endif
				if (!initialized) {
					LOG_DBG("Server offset initialized: %u ticks", sample.offset);
				} else if (innovation > 32000 || innovation < -32000) {
					LOG_WRN(
						"Large offset jump detected (%lld ticks), resetting (old=%u new=%u)",
						(long long)innovation, old_offset, sample.offset
					);
				} else {
					LOG_DBG(
						"Offset update: innovation=%lld offset=%u skew=%d ppb (rtt=%u min=%u)",
						(long long)innovation, sync_filter.offset, sync_filter.skew_ppb,
						rtt_ticks, g_min_rtt_ticks
					);
				}

				server_time_synced = true;

			}
		} else {
			// No history found - likely too old or buffer wrapped
		}

		/* Dedicated replies never touch TDMA or command/echo state. */
		if (pong_flags == ESB_PONG_FLAG_CHANNEL_CONFIRM) {
			return;
		}
		/* NORMAL stages layouts; profile 1 keeps its own schedule. */
		if (pong_flags == ESB_PONG_FLAG_NORMAL) {
			uint8_t tdma_slot   = payload->data[8];
			uint8_t tdma_total  = payload->data[9];
			uint8_t tdma_sticks = payload->data[10];
			uint8_t tdma_epoch  = payload->data[11];

			/* A pending layout (possibly giving a joining tracker its first
			 * slot) is staged before the current tuple is judged. */
			if (own_trailer_valid) {
				esb_stage_from_trailer(&own_trailer, sys_get_be32(&payload->data[3]));
			}

			/* An authoritative unassigned/invalid tuple withdraws our old
			 * transmission rights. Ignoring it leaves an evicted tracker
			 * transmitting in a slot that can already belong to a peer. */
			struct relay_geometry bootstrap;
			const struct relay_geometry *private_geometry = own_trailer_valid && own_trailer.pending
																 && relay_geometry_from_bootstrap(
																	 own_trailer.pending_total,
																	 own_trailer.pending_slot_ticks,
																	 &bootstrap
																 )
															  ? &bootstrap
															  : NULL;
			/* A running member told of a staged 0->1 switch: the tuple still
			 * confirms the profile-0 layout it runs (a running profile repeats
			 * its own epoch instead). Keep that layout until the activation
			 * quiet zone; promotion drops the relay anchor, so profile 1 waits
			 * for the control frame as before. */
			bool was_assigned = tdma_is_enabled() || !layout_stale;
			bool keep_current = private_geometry && !tdma_profile_get() && !layout_stale
				&& !channel_wait_normal && tdma_is_enabled()
				&& tdma_epoch == tdma_get_config_epoch() && tdma_epoch != own_trailer.pending_epoch;
			if (private_geometry) {
				/* Acquisition gets a fresh lease even after a slow boot. This
				 * timestamp does not grant poses; only control frame validates the anchor. */
				layout_confirm_time = k_uptime_get_32();
				if (!tdma_profile_get() && !keep_current) {
					layout_stale = true;
				}
			}
			/* A running private receiver advertises its legacy member tuple too.
			 * That tuple cannot enable acquisition at a private width. The
			 * validated announcement staged above is the joiner's schedule. */
			bool private_member = private_geometry
				&& relay_member_slot(own_trailer.pending_member_mask, tracker_id) >= 0;
			if (private_member && server_time_synced && channel_wait_normal) {
				atomic_set(&channel_found, true);
				connection_signal_wake();
			}
			bool private_width = (tdma_profile_get() && tdma_sticks == RELAY_SLOT_TICKS)
							  || (private_geometry && tdma_sticks == private_geometry->slot_ticks
								  && tdma_epoch == own_trailer.pending_epoch);
			bool promoted_private = private_member && tdma_profile_get()
				&& tdma_get_config_epoch() == own_trailer.pending_epoch;
			if (tdma_total == 0 || tdma_total > TDMA_MAX_TRACKERS || tdma_slot >= tdma_total
				|| (tdma_sticks < 16 && !private_width)) {
				if (promoted_private) {
					return;
				}
				if (!private_member) {
					atomic_set(&channel_found, false);
				}
				layout_stale = true;
				control_seen = false;
				control_member_history = 0;
				relayed_confirm_seen = false;
				tdma_set_enabled(false);
				relay_reset();
				if (was_assigned && !private_member) {
					connection_request_ping_resync();
				}
				return;
			}
			if (!private_geometry && !tdma_profile_get()
				&& (channel_wait_normal || layout_stale || !tdma_is_enabled()
					|| tdma_epoch != tdma_get_config_epoch())) {
				bool valid_schedule = tdma_update_config(
					tdma_slot, tdma_total, tdma_sticks, tdma_epoch
				);
				if (valid_schedule && server_time_synced && channel_wait_normal) {
					atomic_set(&channel_found, true);
					connection_signal_wake();
				}
			}
			if ((!private_geometry || keep_current) && tdma_epoch == tdma_get_config_epoch()) {
				layout_stale = false;
				/* Only a trailer-bearing PONG confirms: it would also have
				 * carried any pending layout, so a grant never outlives an
				 * announcement this tracker missed. */
				if (own_trailer_valid) {
					layout_confirm_time = k_uptime_get_32();
					layout_confirm_seen = true;
				}
			}
		}

		if (pong_flags == ESB_PONG_FLAG_WOM_CONTROL) {
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			esb_wom_receive(sys_get_be16(&payload->data[8]),
				sys_get_be16(&payload->data[10]));
#if CONFIG_CONNECTION_RAW_COLLECTION
		} else if (pong_flags == ESB_PONG_FLAG_DATA_COLLECT_METADATA) {
			received_metadata_mask = payload->data[8];
			received_metadata_chunk = payload->data[9];
			received_metadata_token = sys_get_be16(&payload->data[10]);
			connection_request_raw_metadata(
				received_metadata_mask, received_metadata_chunk, received_metadata_token);
			metadata_echo_pending = true;
#endif
		} else if (pong_flags != ESB_PONG_FLAG_NORMAL) {
			/* Real controls may supersede a pending metadata echo. */
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			esb_wom_reset();
			uint16_t pong_test_rate_tps = pong_flags == ESB_PONG_FLAG_TEST_MODE_ON
				&& payload->length >= 10 ? sys_get_be16(&payload->data[8]) : 0;
#if CONFIG_CONNECTION_RAW_COLLECTION
			uint8_t pong_batch_rate_hz = pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
				&& payload->length >= 9 ? payload->data[8] : 0;
#endif
			bool test_rate_changed = pong_flags == ESB_PONG_FLAG_TEST_MODE_ON
				&& pong_test_rate_tps != received_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
			bool batch_rate_changed = pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
				&& pong_batch_rate_hz != received_batch_rate_hz;
#endif
			bool channel_changed = pong_flags == ESB_PONG_FLAG_SET_CHANNEL
				&& sys_get_be32(&payload->data[8]) != received_channel_value;
			if (received_remote_command == ESB_PONG_FLAG_NORMAL
			    || test_rate_changed || channel_changed
#if CONFIG_CONNECTION_RAW_COLLECTION
			    || batch_rate_changed
#endif
			    || ((received_remote_command == acked_remote_command || remote_command_rejected)
			        && pong_flags != received_remote_command)) {
				if (channel_changed && acked_remote_command == ESB_PONG_FLAG_SET_CHANNEL) {
					acked_remote_command = ESB_PONG_FLAG_NORMAL;
				}
				received_remote_command = pong_flags;
				remote_command_rejected = false;
				remote_command_generation++;
				remote_command_receive_time = k_uptime_get();
				if (pong_flags == ESB_PONG_FLAG_SET_CHANNEL) {
					received_channel_value = ((uint32_t)payload->data[8] << 24)
						| ((uint32_t)payload->data[9] << 16)
						| ((uint32_t)payload->data[10] << 8) | payload->data[11];
				} else if (pong_flags == ESB_PONG_FLAG_SENS_SET) {
					memcpy(received_sens_cdeg, pong_sens_cdeg, sizeof(received_sens_cdeg));
				} else if (pong_flags == ESB_PONG_FLAG_SENS_AUTO) {
					received_sens_auto_axis = pong_sens_auto_axis;
					received_sens_auto_revolutions = pong_sens_auto_revolutions;
				} else if (pong_flags == ESB_PONG_FLAG_TEST_MODE_ON) {
					received_test_rate_tps = pong_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
				} else if (pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
					received_batch_rate_hz = pong_batch_rate_hz;
#endif
				}
				LOG_INF("Remote command %s (0x%02X) received",
					esb_remote_cmd_name(pong_flags), pong_flags);
			}
		} else if (!channel_wait_normal && !channel_search) {
			/* A requested proof NORMAL did not consume the low-bit
			 * command/metadata echo. Keep it for the post-proof PING. */
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			if (wom_command.response_pending
			    && wom_command.sent_token == wom_command.cached_token
			    && wom_command.sent_flag == wom_command.result_flag) {
				wom_command.response_pending = false;
				wom_command.cached = false;
			}
			if (acked_remote_command != ESB_PONG_FLAG_NORMAL
			    || (received_remote_command == ESB_PONG_FLAG_RESET_BAT && remote_command_rejected)
			    || !esb_remote_command_supported(received_remote_command)) {
				received_remote_command = ESB_PONG_FLAG_NORMAL;
				acked_remote_command = ESB_PONG_FLAG_NORMAL;
				remote_command_receive_time = 0;
				remote_command_rejected = false;
				remote_command_generation++;
			}
		}
	}
}

/*
 * A PONG addressed to another tracker, overheard in a relay presence window.
 * Proves the receiver is on this channel (presence), refreshes time sync when
 * it agrees with the current estimate (T2 from the PONG, T4 at its END, the
 * same reference points as the own exchange), confirms relayed delivery, and
 * lets a tracker whose own PINGs fail follow a layout change.
 * Returns true for any CRC-valid PONG (the window may close).
 */
#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
bool esb_relay_control_receive(const struct relay_rx_frame *frame)
{
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
	uint32_t cycles = relay_cycle_now();
#endif
	struct relay_control control;
	struct tdma_layout layout;
	bool repeat = frame->length && frame->data[0] == 0xecU;
	control_repeat_seen += repeat;
	if (frame->pipe != 1 || !relay_control_decode(frame->data, frame->length, &control)) {
		control_reject[0]++;
		control_repeat_reject[0] += repeat;
		return false;
	}
	if (!tdma_layout_get(&layout) || layout.profile != RELAY_PROFILE_120HZ) {
		control_reject[1]++;
		control_repeat_reject[1] += repeat;
		return false;
	}
	if (control.epoch != layout.epoch || control.direct_count != RELAY_DIRECT_SLOTS
		|| control.slot_ticks != layout.slot_ticks) {
		control_reject[2]++;
		control_repeat_reject[2] += repeat;
		return false;
	}
	if (relay_member_slot(control.members, tracker_id) != layout.slot_index) {
		control_reject[3]++;
		control_repeat_reject[3] += repeat;
		return false;
	}
	unsigned key = irq_lock();
	/* A new session retires the old lease only after its frame passes the
	 * timing check below; an unvalidated frame cannot revoke the grant. */
	bool has_anchor = control_seen && relay_direct_anchor.valid;
	bool new_session = has_anchor && control.session != control_session;
	if (has_anchor && !new_session && (int32_t)(control.frame - control_frame) <= 0) {
		control_reject[4]++;
		control_repeat_reject[4] += repeat;
		irq_unlock(key);
		return false;
	}
	/* Hardware END is one control frame airtime after the preamble the receiver stamps. */
	uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks_extend32(frame->end_kernel_ticks));
	uint32_t preamble_local = local - RELAY_CONTROL_AIR_TICKS;
	if (frame->data[0] == 0xecU) {
		preamble_local
			-= relay_control_repeat_offset(control.direct_count, control.repair_count, control.slot_ticks, control.control_repeat_mode);
	}
	uint32_t offset = control.preamble_ticks - preamble_local;
	uint32_t elapsed = preamble_local - sync_filter.last_local_ticks;
	int64_t product = (int64_t)sync_filter.skew_ppb * elapsed;
	uint32_t predicted = sync_filter.offset + (uint32_t)(
		product > -1000000000LL && product < 1000000000LL ? 0 : product / 1000000000LL);
	control_err_last = (int32_t)net_tick_difference(offset, predicted);
	control_err_min = MIN(control_err_min, control_err_last);
	control_err_max = MAX(control_err_max, control_err_last);
	if (!sync_filter.initialized || !link_passive_sample_acceptable(net_tick_difference(offset, predicted))) {
		control_reject[5]++;
		control_repeat_reject[5] += repeat;
		irq_unlock(key);
		return false;
	}
	if (new_session) {
		esb_reset_receiver();
		control_reject[4]++;
		control_repeat_reject[4] += repeat;
		irq_unlock(key);
		return false;
	}
	/* The control frame arrives every 8.3 ms, so take its offset as is. Feeding it to the
	 * PONG filter (1 s skew estimate against a PONG-timed reference) let the
	 * prediction run off by 8-15 ticks within a second on an RC LFCLK. */
	sync_filter.offset = offset;
	sync_filter.last_local_ticks = preamble_local;
	sync_filter.receiver_lag = 0;
	g_last_sync_timestamp = k_uptime_get();
	g_last_rx_raw_ticks = control.preamble_ticks;
	/* Qualify elapsed frames against the previous announcement before its
	 * anchor is replaced. It covers the observed frame and its next two;
	 * unseen later frames must not turn cleared missing bits into receipts. */
	uint32_t advance = control.frame - control_frame;
	bool same_history = control_seen && !layout_stale && control.session == control_session
		&& control.epoch == control_epoch && relay_timeline_active.valid
		&& relay_direct_anchor.valid && relay_direct_anchor.frame == control_frame;
	uint32_t history = 0;
	if (same_history) {
		if (advance < RELAY_CACHE_MAX_FRAMES) {
			history = (uint32_t)control_member_history << advance;
		}
		if (advance > 1U && advance - 1U < RELAY_CACHE_MAX_FRAMES) {
			history |= BIT(advance - 1U);
		}
		if (advance > 2U && advance - 2U < RELAY_CACHE_MAX_FRAMES) {
			history |= BIT(advance - 2U);
		}
	} else {
		relayed_confirm_seen = false;
	}
	control_member_history = (history | 1U) & ((1U << RELAY_CACHE_MAX_FRAMES) - 1U);
	bool delivered = false;
	if (control.expected & BIT(tracker_id)) {
		for (unsigned age = 0; age < relay_control_cache_frames(&control); age++) {
			if ((control_member_history & BIT(age))
			    && !(relay_control_missing(&control, age) & BIT(tracker_id))) {
				delivered = true;
				break;
			}
		}
	}
	control_session = control.session;
	control_epoch = control.epoch;
	control_frame = control.frame;
	control_tick = control.preamble_ticks;
	tdma_stream_control(&control);
	relay_on_control(&control, tracker_id);
	control_seen = true;
	control_acquisition_backoff_ms = 0;
	control_received++;
	control_repeat_received += repeat;
	control_first_received += !repeat;
	layout_confirm_time = k_uptime_get_32();
	layout_confirm_seen = true;
	receiver_heard_time = layout_confirm_time;
	receiver_heard_seen = true;
	if (delivered) {
		/* A fresh delivery confirmation keeps esb_ping_timeout() from counting
		 * lost maintenance PINGs. Run the full recovery only when there are
		 * failures or a connection error to clear: on every control frame it
		 * starved maintenance PINGs. esb_thread() may raise the error after a
		 * recovery cleared the failures, so check it too. */
		relayed_confirm_time = layout_confirm_time;
		relayed_confirm_seen = true;
		if (ping_failures || get_status(SYS_STATUS_CONNECTION_ERROR)) {
			esb_note_delivery_locked(layout_confirm_time);
		}
	}
	layout_stale = false;
	irq_unlock(key);
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
	relay_cycle_max(&control_cycles_max, cycles);
#endif
	return true;
}

/* A three-control frame loss fences TX and broadens control frame acquisition below. Only a whole
 * layout lease without a usable private schedule returns to PING acquisition. */
bool esb_relay_profile_lost(void)
{
	if (!tdma_profile_get() || (uint32_t)(k_uptime_get_32() - layout_confirm_time) < RELAY_LAYOUT_GRANT_MS) {
		return false;
	}
	unsigned key = irq_lock();
	control_seen = false;
	control_acquisition_backoff_ms = 0;
	control_member_history = 0;
	relayed_confirm_seen = false;
	layout_confirm_seen = false;
	layout_stale = true;
	channel_wait_normal = true;
	atomic_set(&channel_found, false);
	relay_reset();
	irq_unlock(key);
	connection_request_ping_resync();
	return true;
}

#if defined(CONFIG_CONNECTION_RELAY)
/* Bounded short backoff during grantless control acquisition: keeps search
 * cadence well inside the +-4-tick passive clock gate and remaining lease. */
#define RELAY_ACQ_BACKOFF_INIT_MS 5U
#define RELAY_ACQ_BACKOFF_MAX_MS  10U
#define RELAY_ACQ_LEASE_MARGIN_MS 15U

uint32_t esb_relay_acquisition_sleep_ms(bool control_received)
{
	if (control_received) {
		control_acquisition_backoff_ms = 0;
		return 1U;
	}
	control_acquisition_backoff_ms = control_acquisition_backoff_ms
		? RELAY_ACQ_BACKOFF_MAX_MS : RELAY_ACQ_BACKOFF_INIT_MS;
	uint32_t elapsed = k_uptime_get_32() - layout_confirm_time;
	if (elapsed >= RELAY_LAYOUT_GRANT_MS
	    || RELAY_LAYOUT_GRANT_MS - elapsed <= RELAY_ACQ_LEASE_MARGIN_MS) {
		return 1U;
	}
	uint32_t budget = RELAY_LAYOUT_GRANT_MS - elapsed - RELAY_ACQ_LEASE_MARGIN_MS;
	return MIN(control_acquisition_backoff_ms, budget);
}

/* Configuration allowance only; RXEN retains RELAY_RX_LEAD_TICKS. */
#define RELAY_CONTROL_RX_SETUP_TICKS 2U

#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated
 * attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
bool esb_relay_control_window(uint32_t start)
{
	if (esb_relay_clock(true) != 0) {
		control_window_fail[0]++;
		return false;
	}
	/* Setup is not RX lead: RADIO stays disabled until the unchanged start.
	 * D10 helpers have already acquired by here, and keep ownership through
	 * their existing capture end. A completing own D10 TX may also defer us. */
	if (!tdma_wait_network_tick(start - RELAY_CONTROL_RX_SETUP_TICKS)) {
		control_window_fail[1]++;
		esb_relay_clock(false);
		return false;
	}
	/* D10 may still be completing when control frame's early RX lead begins.
	 * Keep a successful claim through RXEN atomic, but let D10 complete
	 * between failed attempts. */
	uint32_t now;
	unsigned key;
	for (;;) {
		key = irq_lock();
		if (esb_raw_rx_begin()) {
			break;
		}
		irq_unlock(key);
		if (!tdma_network_now(&now) ||
		    (int32_t)(now - (start + RELAY_RX_LEAD_TICKS - RELAY_TX_OFFSET)) >= 0) {
			control_window_fail[1]++;
			esb_relay_clock(false);
			return false;
		}
		k_busy_wait(1);
	}
	if (radio_capture_rx_acquire() != 0) {
		control_window_fail[2]++;
		esb_raw_rx_end();
		irq_unlock(key);
		esb_relay_clock(false);
		return false;
	}
	atomic_set(&capture_rx_acquired, 1);
	if (!relay_radio_prepare(radio_channel, BIT(1), true)) {
		radio_capture_rx_window_stop();
		esb_raw_rx_end();
		irq_unlock(key);
		esb_relay_clock(false);
		return false;
	}
	irq_unlock(key);
	if (!tdma_wait_network_tick(start)) {
		control_window_fail[1]++;
		(void)relay_radio_stop();
		radio_capture_rx_window_stop();
		esb_raw_rx_end();
		esb_relay_clock(false);
		return false;
	}
	/* The wait validates the clock. Keep the successful claim's baseline
	 * admission semantics: the deadline above applies to failed claims.
	 * An additional post-setup cutoff would discard late but usable control frames. */
	key = irq_lock();
	if (!relay_radio_receive()) {
		irq_unlock(key);
		control_window_fail[1]++;
		(void)relay_radio_stop();
		radio_capture_rx_window_stop();
		esb_raw_rx_end();
		esb_relay_clock(false);
		return false;
	}
	irq_unlock(key);
	unsigned open_lag = 0;
	/* A failed sample leaves now unset; widen as if the direct grant were unknown. */
	bool now_valid = tdma_network_now(&now);
	if (now_valid && (int32_t)(now - start) > 0) {
		control_open_late++;
		control_open_lag_max = MAX(control_open_lag_max, now - start);
		open_lag = MIN(now - start, 15U);
	}
	bool accepted = false;
	bool ended = false;
	uint32_t end = start + RELAY_RX_LEAD_TICKS + RELAY_SLOT_TICKS;
	if (relay_geometry_current()->control_repeat_mode) {
		end += relay_control_repeat_offset(
			RELAY_DIRECT_SLOTS,
			4U,
			RELAY_SLOT_TICKS,
			relay_geometry_current()->control_repeat_mode
		);
		/* A tail copy may use fewer R slots than the last received control frame. Cover
		 * the announced frame, but never listen across the next known D0. */
		for (unsigned i = 1; i <= 3; i++) {
			uint32_t next;
			if (relay_runtime_start(&relay_direct_anchor, relay_direct_anchor.frame + i, &next)
				&& (int32_t)(next - start) > 0) {
				if ((int32_t)(end - next) > 0) {
					end = next;
				}
				break;
			}
		}
	}
	/* After three missed control frames the next R is unknown. Listen continuously for
	 * one maximum-length frame, with poses still fenced by the anchor.
	 * This also acquires the cap when joining a private runtime layout. */
	if (!now_valid || !relay_direct_anchor.valid || !relay_runtime_direct_granted(&relay_direct_anchor, now)) {
		uint32_t longest = (RELAY_DIRECT_SLOTS + 1U + RELAY_REPAIR_MAX
			+ relay_control_repeat_slots(relay_geometry_current()->control_repeat_mode)) * RELAY_SLOT_TICKS
			+ RELAY_CONTROL_ARM_GUARD_TICKS * (1U + (relay_geometry_current()->control_repeat_mode != 0U));
		longest = MAX(longest, (32768U + relay_geometry_current()->tps - 1U) / relay_geometry_current()->tps);
		end = start + longest + RELAY_SLOT_TICKS;
	}
	struct esb_network_clock clock;
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
	uint32_t poll_cycles = relay_cycle_now();
#endif
	/* A hardware-completed control frame retains its captured END time if this thread
	 * was preempted past the window deadline. Drain that latched packet;
	 * an expired window with no END still stops listening immediately. */
	while (esb_get_network_clock(&clock) && ((int32_t)(end - clock.receiver_ticks) > 0 || relay_radio_ended())) {
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
		relay_cycle_max(&control_poll_cycles_max, poll_cycles);
		poll_cycles = relay_cycle_now();
#endif
		struct relay_rx_frame frame;
		if (relay_radio_ended()) {
			ended = true;
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
			control_end_cycles = relay_cycle_now();
#endif
			if (!relay_radio_take(&frame)) {
				uint8_t length, rssi;
				bool crc_ok;
				relay_radio_peek(&length, &crc_ok, &rssi);
				control_crc_fail += !crc_ok;
				control_window_fail[3]++;
			} else if (!radio_capture_rx_end(&frame.end_kernel_ticks)) {
				control_window_fail[4]++;
			} else {
				if (!relay_radio_stop()) {
					radio_capture_rx_window_stop();
					esb_relay_clock(false);
					return false;
				}
				radio_capture_rx_window_stop();
				/* Do not publish a captured grant after another thread
				 * has ended the radio session. */
				accepted = esb_relay_control_receive(&frame);
				esb_raw_rx_end();
				/* Only a rejected last control frame copy ends the window. Ordinary pipe 1
				 * traffic (a direct slot ending near control frame) or the first of two control frame
				 * copies keeps listening until the original deadline. */
				if (!accepted && frame.data[0] != RELAY_CONTROL_REPEAT
				    && (relay_geometry_current()->control_repeat_mode || frame.data[0] != RELAY_CONTROL)) {
					key = irq_lock();
					bool claimed_again = esb_raw_rx_begin();
					if (claimed_again) {
						radio_capture_rx_window_start();
					}
					bool resumed
						= claimed_again && relay_radio_prepare(radio_channel, BIT(1), true) && relay_radio_receive();
					irq_unlock(key);
					if (resumed) {
						continue;
					}
					(void)relay_radio_stop();
					if (claimed_again) {
						radio_capture_rx_window_stop();
						esb_raw_rx_end();
					}
				}
				control_missed += !accepted;
				control_open_hist[open_lag][!accepted]++;
				esb_relay_clock(false);
				return accepted;
			}
			/* A corrupt or unusable frame: keep listening for the control frame. */
			if (!relay_radio_stop()) {
				radio_capture_rx_window_stop();
				esb_relay_clock(false);
				return false;
			}
			radio_capture_rx_window_stop();
			esb_raw_rx_end();
			key = irq_lock();
			bool claimed_again = esb_raw_rx_begin();
			if (claimed_again) {
				radio_capture_rx_window_start();
			}
			bool resumed
				= claimed_again && relay_radio_prepare(radio_channel, BIT(1), true) && relay_radio_receive();
			irq_unlock(key);
			if (resumed) {
				continue;
			}
			(void)relay_radio_stop();
			if (claimed_again) {
				radio_capture_rx_window_stop();
				esb_raw_rx_end();
			}
			control_missed++;
			esb_relay_clock(false);
			return false;
		}
		k_busy_wait(1);
	}
	control_window_fail[5] += !ended;
	if (!ended) {
		bool addressed = relay_radio_addressed();
		control_no_address += !addressed;
		control_address_timeout += addressed;
	}
	relay_radio_stop();
	radio_capture_rx_window_stop();
	esb_raw_rx_end();
	esb_relay_clock(false);
	control_missed += !accepted;
	control_open_hist[open_lag][!accepted]++;
	return accepted;
}

#endif

bool esb_presence_frame(const struct relay_rx_frame *frame, const uint32_t *ping_end)
{
	const uint8_t *data = frame->data;
	if (data[0] != ESB_PONG_TYPE
	    || (frame->length != ESB_PONG_LEN && !relay_pong_is_extended(frame->length))
	    || data[ESB_PONG_LEN - 1] != crc8_ccitt(0x07, data, ESB_PONG_LEN - 1)
	    || data[1] >= TDMA_MAX_TRACKERS || frame->pipe != 1U + data[1] % 7U) {
		return false;
	}
	struct relay_pong_trailer trailer;
	bool has_trailer = relay_pong_is_extended(frame->length)
		&& relay_trailer_decode_len(&data[ESB_PONG_LEN], (uint8_t)(frame->length - ESB_PONG_LEN), &trailer);
	uint8_t flag = data[7];
	uint32_t t2 = sys_get_be32(&data[3]);
	uint32_t now = k_uptime_get_32();
	bool follow = false;
	bool passive_sync_valid = false;
	uint8_t follow_slot = 0;
	uint8_t tuple_total = data[9], tuple_sticks = data[10], tuple_epoch = data[11];

	unsigned key = irq_lock();
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING || channel_search || channel_wait_normal
	    || atomic_get(&channel_redirect_pending) || data[1] == tracker_id) {
		irq_unlock(key);
		return true;
	}
	presence_stats.pongs++;
	receiver_heard_time = now;
	receiver_heard_seen = true;
	/* Only NORMAL PONGs carry T2 and the layout tuple; others repurpose them. */
	if (flag == ESB_PONG_FLAG_NORMAL && server_time_synced && sync_filter.initialized) {
		uint32_t rx_difference = t2 - g_last_rx_raw_ticks;
		bool backward = rx_difference > 0x80000000U && 0U - rx_difference > RECEIVER_RESTART_BACKWARD_TICKS;
		if (backward) {
			/* The own PING can be obstructed for the entire reboot. Fence
			 * ordinary traffic before any new tuple reaches the old clock. */
			receiver_restart_detections++;
			esb_reset_receiver();
			irq_unlock(key);
			return true;
		}
		if (ping_end) {
			/* T2 stamps the received PING. Compare the same air event on
			 * both clocks, independent of this peer's ACK length and delay.
			 * Profile 0 still uses the reference measured by our own PONG. */
			uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks_extend32(*ping_end));
			uint32_t offset = t2 - local - (uint32_t)(int32_t)sync_filter.receiver_lag;
			uint32_t elapsed = local - sync_filter.last_local_ticks;
			uint32_t predicted = sync_filter.offset
				+ (uint32_t)((int64_t)sync_filter.skew_ppb * elapsed / 1000000000LL);
			int64_t innovation = net_tick_difference(offset, predicted);
#ifdef CONFIG_RELAY_ACQUISITION_TRACE
			LOG_INF("acq peer=%u t2=%u local=%u error=%d skew=%d lag=%d epoch=%u pending=%u",
				data[1], t2, local, (int32_t)innovation, sync_filter.skew_ppb,
				(int)sync_filter.receiver_lag, tuple_epoch, has_trailer && trailer.pending);
#endif
			if (link_passive_sample_acceptable(innovation)) {
				/* A 300 ms interval can carry less than one tick of drift.
				 * Re-anchor at this bounded observation rather than repeatedly
				 * rounding those fractional intervals out of the filter. */
				sync_filter.offset = offset;
				sync_filter.last_local_ticks = local;
				g_last_rx_raw_ticks = t2;
				g_last_sync_timestamp = k_uptime_get();
				presence_stats.sync_accepted++;
				passive_sync_valid = true;
			} else {
				presence_stats.sync_rejected++;
			}
		}
	}
	/* An overheard NORMAL PONG with clock agreement confirms our layout if it
	 * still lists us under the current epoch (the layout grant). */
	bool confirm_layout = flag == ESB_PONG_FLAG_NORMAL && passive_sync_valid && has_trailer
		&& trailer.epoch == tuple_epoch && relay_member_slot(trailer.member_mask, tracker_id) >= 0;
	bool stage = flag == ESB_PONG_FLAG_NORMAL && passive_sync_valid && has_trailer;
	if (confirm_layout && tuple_epoch == tdma_get_config_epoch()) {
		layout_confirm_time = now;
		layout_confirm_seen = true;
	}
	if (flag == ESB_PONG_FLAG_NORMAL && tuple_epoch != tdma_get_config_epoch() && tdma_is_enabled()) {
		int slot = passive_sync_valid && has_trailer && trailer.epoch == tuple_epoch
			? relay_member_slot(trailer.member_mask, tracker_id) : -1;
		if (slot >= 0 && slot < tuple_total) {
			follow = true;
			follow_slot = (uint8_t)slot;
		} else if (!layout_stale) {
			layout_stale = true;
			control_seen = false;
			control_member_history = 0;
			relayed_confirm_seen = false;
			presence_stats.layout_stale++;
		}
	}
	irq_unlock(key);
	if (stage) {
		esb_stage_from_trailer(&trailer, t2);
	}
	if (follow) {
		bool updated = tdma_update_config(follow_slot, tuple_total, tuple_sticks, tuple_epoch);
		key = irq_lock();
		layout_stale = !updated;
		if (!updated) {
			control_seen = false;
			control_member_history = 0;
			relayed_confirm_seen = false;
		}
		if (updated) {
			presence_stats.layout_followed++;
			if (confirm_layout) {
				layout_confirm_time = now;
				layout_confirm_seen = true;
			}
		}
		irq_unlock(key);
	}
	return true;
}

static void event_handler(struct esb_evt const *event)
{
	static uint32_t tx_success_count = 0;
	static uint32_t tx_failed_count = 0;
	static uint32_t last_log_time = 0;

#ifdef CONFIG_RELAY_LEDGER_TIMING
	/* NoACK success is reported by ESB after radio completion, unlike a
	 * successful queue call. Attribute only the guarded source submission. */
	if (ledger_source_tx_pending &&
	    (event->evt_id == ESB_EVENT_TX_SUCCESS || event->evt_id == ESB_EVENT_TX_FAILED)) {
		ledger_source_tx_pending = false;
		relay_ledger_tick(ledger_source_tx_tick, tracker_id, LEDGER_SOURCE_TX_COMPLETE,
			event->evt_id == ESB_EVENT_TX_SUCCESS ? 0 : -1);
		uint32_t end_tick;
		relay_ledger_tick(ledger_source_tx_tick, tracker_id, LEDGER_SOURCE_TX_END_TICK,
			tdma_network_now(&end_tick) ? (int32_t)(end_tick - ledger_source_tx_tick) : -32768);
	}
#endif
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		tx_success_count++;
		// Reset ENOMEM error counter on successful transmission
		consecutive_enomem_errors = 0;
		if (esb_conn_state != ESB_ST_PAIRING && !connection_get_data_collection() && esb_is_idle()) {
#if defined(CONFIG_SOC_SERIES_NRF54L)
			/* nRF54L: keep HFCLK up while ESB is active; idle stop is
			 * handled in esb_thread after ESB_CLOCK_IDLE_STOP_MS. */
#else
			clocks_stop();
#endif
		}
		break;
	case ESB_EVENT_TX_FAILED:
		drop_failed_tx_payload();
		esb_start_queued_tx();
		tx_failed_count++;

#if ESB_TRACK_LAST_TX
		// Detailed packet type diagnostics for TX_FAILED
		const char *pkt_desc = "UNKNOWN";
		if (last_tx.type == 0x00) {
			pkt_desc = "device info";
		} else if (last_tx.type == 0x01) {
			pkt_desc = "packet 1";
		} else if (last_tx.type == 0x02) {
			pkt_desc = "packet 2";
		} else if (last_tx.type == 0x03) {
			pkt_desc = "status";
		} else if (last_tx.type == 0x04) {
			pkt_desc = "packet 4";
		} else if (last_tx.type == ESB_PING_TYPE) {
			pkt_desc = "PING";
		} else {
			pkt_desc = "OTHER";
		}

		LOG_DBG(
			"TX FAILED: type=%s(0x%02X) len=%u noack=%d age=%lldms attempts=%u",
			pkt_desc,
			last_tx.type,
			last_tx.length,
			last_tx.noack,
			k_uptime_get() - last_tx.timestamp,
			event->tx_attempts
		);
#endif

		// Log TX statistics every 100 failures for debugging
		uint32_t now = k_uptime_get_32();
		if (tx_failed_count % 100 == 0 || (now - last_log_time > 5000)) {
			last_log_time = now;
			uint32_t total = tx_success_count + tx_failed_count;
			uint32_t fail_rate = total > 0 ? (tx_failed_count * 100 / total) : 0;
			if (esb_conn_state == ESB_ST_PAIRING) {
				LOG_INF("TX Stats (pairing: waiting for receiver, normal): success=%u failed=%u rate=%u%%",
					tx_success_count, tx_failed_count, fail_rate);
			} else {
				LOG_INF("TX Stats: success=%u failed=%u rate=%u%%", tx_success_count, tx_failed_count, fail_rate);
			}
		}

		esb_ping_timeout(k_uptime_get());

		if (esb_conn_state != ESB_ST_PAIRING && !connection_get_data_collection() && esb_is_idle()) {
#if defined(CONFIG_SOC_SERIES_NRF54L)
			/* nRF54L: keep HFCLK up while ESB is active; idle stop is
			 * handled in esb_thread after ESB_CLOCK_IDLE_STOP_MS. */
#else
			clocks_stop();
#endif
		}
		break;
	case ESB_EVENT_RX_RECEIVED: {
		int err = 0;
		err = esb_read_rx_payload(&rx_payload);
		if (err == -ENODATA) {
			return;
		}
		if (err) {
			LOG_ERR("Error while reading rx packet: %d", err);
			return;
		}
		if (!paired_addr[0]) // zero, not paired
		{
			LOG_DBG("tx: %16llX rx: %16llX", *(uint64_t *)tx_payload_pair.data, *(uint64_t *)rx_payload.data);
			if (rx_payload.length == 8) {
				if (!pair_ack_pending) {
					LOG_DBG("Ignoring unsolicited pairing response");
					break;
				}
				if (rx_payload.data[0] != tx_payload_pair.data[0]) {
					LOG_DBG(
						"Ignoring pairing response with mismatched checksum "
						"%02X",
						rx_payload.data[0]
					);
					pair_ack_pending = false;
					break;
				}
				uint64_t responder_addr = 0;
				memcpy(&responder_addr, &rx_payload.data[2], 6);
				responder_addr &= 0xFFFFFFFFFFFFULL;
				uint64_t local_addr = (*(uint64_t *)NRF_FICR->DEVICEADDR) & 0xFFFFFFFFFFFFULL;
				if (responder_addr == local_addr) {
					LOG_WRN(
						"Ignoring pairing response sourced from local device "
						"address"
					);
					pair_ack_pending = false;
					break;
				}
				memcpy(paired_addr, rx_payload.data, sizeof(paired_addr));
				pair_ack_pending = false;
			}
		} else {
			if (relay_pong_is_extended(rx_payload.length) && rx_payload.data[0] == ESB_PONG_TYPE) {
				/* Extended PONG: legacy 13 bytes plus the relay trailer. */
				own_trailer_valid = relay_trailer_decode_len(&rx_payload.data[ESB_PONG_LEN],
					(uint8_t)(rx_payload.length - ESB_PONG_LEN), &own_trailer);
				esb_receive_pong(&rx_payload);
				own_trailer_valid = false;
				break;
			}
			switch (rx_payload.length) {
			case ESB_PONG_LEN: {
				esb_receive_pong(&rx_payload);
			} break;
			case ESB_SENSOR_DATA_LEN: {
				// received other tracker's sensor data, likely due to shared pipe, just ignore
			} break;
			default:
#if CONFIG_CONNECTION_RAW_COLLECTION
				/* ACK payload from receiver carrying ARQ retransmit requests */
				if (rx_payload.length >= 4 &&
				    rx_payload.data[0] == RAW_ARQ_MARKER) {
					uint8_t retx_n = rx_payload.data[1];
					uint8_t max_entries = (rx_payload.length - 2) / 2;
					if (retx_n > max_entries) {
						retx_n = max_entries;
					}
					for (uint8_t i = 0; i < retx_n; i++) {
						uint16_t seq = sys_get_be16(&rx_payload.data[2 + i * 2]);
						(void)connection_request_raw_retransmit(seq);
					}
				}
				/* OTA packets from receiver (in ACK payload) —
				 * queue for deferred processing in thread context
				 * (flash ops and logging not safe in ISR) */
				else
#endif
				if (rx_payload.length >= 2 &&
					 rx_payload.data[0] >= ESB_OTA_DATA_TYPE &&
					 rx_payload.data[0] <= ESB_OTA_DATA_CRC32_TYPE) {
					uint8_t head = (uint8_t)atomic_get(&ota_rx_head);
					uint8_t next = (head + 1) % OTA_RX_QUEUE_SIZE;
					if (next != atomic_get(&ota_rx_tail)) {
						memcpy(ota_rx_queue[head].data,
						       rx_payload.data, rx_payload.length);
						ota_rx_queue[head].length = rx_payload.length;
						atomic_set(&ota_rx_head, next);
						connection_signal_wake();
					}
				}
				else {
					LOG_WRN("Ignoring invalid payload length %u", rx_payload.length);
				}
			} // end of rx_payload length switch
		}
		break;
	} // end of ESB_EVENT_RX_RECEIVED
	} // end of event switch
}

/* ESB pipe addresses (base addresses big-endian; prefixes for pipes 0-7). */
static const uint8_t discovery_base_addr_0[4] = {0x62, 0x39, 0x8A, 0xF2};
static const uint8_t discovery_base_addr_1[4] = {0x28, 0xFF, 0x50, 0xB8};
static const uint8_t discovery_addr_prefix[8] = {0xFE, 0xFF, 0x29, 0x27, 0x09, 0x02, 0xB2, 0xD6};

static uint8_t base_addr_0[4], base_addr_1[4], addr_prefix[8] = {0};

static void esb_presence_reset(void)
{
	unsigned key = irq_lock();
	receiver_heard_seen = false;
	control_seen = false;
	control_acquisition_backoff_ms = 0;
	control_member_history = 0;
	relayed_confirm_seen = false;
	layout_confirm_seen = false;
	layout_stale = false;
	own_pong_seen = false;
	own_trailer_valid = false;
	tdma_session_reset();
#if defined(CONFIG_CONNECTION_RELAY)
	if (!raw_rx_active) {
		radio_capture_rx_release();
		atomic_clear(&capture_rx_acquired);
	}
#endif
	relay_reset();
	irq_unlock(key);
}

int esb_initialize(bool tx)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (esb_raw_rx_quiesce()) {
		k_mutex_unlock(&esb_radio_lock);
		return -ETIMEDOUT;
	}
	/* Retire an earlier instance before starting a new configuration. */
	if (esb_initialized) {
		esb_deinitialize();
	}
	int err;

	struct esb_config config = ESB_DEFAULT_CONFIG;
	config.bitrate = ESB_BITRATE_2MBPS_BLE;

	if (tx) {
		config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.event_handler = event_handler;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		config.tx_capture_handler = radio_capture_record;
#endif
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = RADIO_RETRANSMIT_DELAY;
		config.retransmit_count = 1;
		config.tx_mode = ESB_TXMODE_MANUAL_START;
		config.selective_auto_ack = true;
		config.use_fast_ramp_up = true;
	} else {
		config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.mode = ESB_MODE_PRX;
		config.event_handler = event_handler;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		config.tx_capture_handler = radio_capture_record;
#endif
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = RADIO_RETRANSMIT_DELAY;
		config.selective_auto_ack = true;
		config.use_fast_ramp_up = true;
	}
	err = esb_init(&config);
	bool driver_initialized = err == 0;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	if (!err) {
		int capture_err = radio_capture_init();
		if (capture_err) {
			LOG_WRN("RADIO capture unavailable: %d", capture_err);
		}
	}
#endif

	if (!err) {
		// Read and apply RF channel from retained/NVS (stored value is encoded).
		uint8_t ch = esb_rf_channel_decode(retained->rf_channel);
		uint8_t configured_channel = ch == ESB_RF_CHANNEL_DEFAULT ? RADIO_RF_CHANNEL : ch;
		if (ch != ESB_RF_CHANNEL_DEFAULT) {
			LOG_INF("Restoring RF channel from NVS: %u", ch);
			err = esb_set_rf_channel(ch);
		} else {
			LOG_INF("Using default RF channel: %u", RADIO_RF_CHANNEL);
			err = esb_set_rf_channel(RADIO_RF_CHANNEL);
			if (retained->rf_channel != ESB_RF_CHANNEL_DEFAULT) {
				retained->rf_channel = ESB_RF_CHANNEL_DEFAULT;
				retained_update();
			}
		}
		if (!err) {
			radio_channel = configured_channel;
		}
	}

	if (!err) {
		err = esb_set_base_address_0(base_addr_0);
	}

	if (!err) {
		err = esb_set_base_address_1(base_addr_1);
	}

	if (!err) {
		err = esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix));
	}

	if (err) {
		/* The driver is live after esb_init even if address setup failed. */
		if (driver_initialized) {
			esb_disable();
		}
		esb_deinitialize();
		LOG_ERR("ESB initialization failed: %d", err);
		set_status(SYS_STATUS_CONNECTION_ERROR, true);
		esb_raw_rx_resume();
		k_mutex_unlock(&esb_radio_lock);
		return err;
	}
	LOG_INF("ESB initialized, %sX mode", tx ? "T" : "R");
	esb_initialized = true;
	channel_search = false;
	channel_wait_normal = true;
	atomic_set(&channel_redirect_pending, false);
	channel_confirmed = false;
	channel_legacy_peer = false;
	ping_channel_confirm_sent = false;
	esb_wom_reset();
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	ping_pending = false;
	memset(ping_history, 0, sizeof(ping_history));
	esb_clear_time_sync_state();
	own_pong_time = k_uptime_get();
	esb_presence_reset();
	++radio_session_generation;
	esb_raw_rx_resume();
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
	return 0;
}

void esb_deinitialize(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (esb_raw_rx_quiesce()) {
		k_mutex_unlock(&esb_radio_lock);
		return;
	}
	if (esb_initialized) {
		esb_initialized = false;
		/* Writers cannot enqueue across this disable/init boundary. */
		esb_disable();
	}
#if defined(CONFIG_CONNECTION_RELAY) || defined(CONFIG_TDMA_DIAGNOSTICS)
	radio_capture_deinit();
#endif
	esb_presence_reset();
	++radio_session_generation;
	pair_ack_pending = false;
	if (pairing_search_active && esb_conn_state == ESB_ST_PAIRING) {
		memset(paired_addr, 0, sizeof(paired_addr));
	}
	channel_search = false;
	channel_wait_normal = true;
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	atomic_set(&channel_redirect_pending, false);
	channel_confirmed = false;
	channel_legacy_peer = false;
	ping_channel_confirm_sent = false;
	esb_wom_reset();
	if (pair_provisional) {
		pair_provisional = false;
		pairing_search_active = false;
		channel_confirm_capable = false;
		memset(paired_addr, 0, sizeof(paired_addr));
		esb_conn_state = ESB_ST_PAIRING;
		led_result(pair_feedback, led_event_id(), LED_FAILED);
	}
	ping_pending = false;
	memset(ping_history, 0, sizeof(ping_history));
	esb_clear_time_sync_state();
	esb_raw_rx_resume();
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
}

int esb_reinitialize(void)
{
	if (esb_conn_state == ESB_ST_SUSPENDED) {
		return 0; /* Apply the stored channel when the radio wakes. */
	}
	esb_deinitialize();
	k_msleep(10);
	return esb_initialize(true);
}

inline void esb_set_addr_discovery(void)
{
	memcpy(base_addr_0, discovery_base_addr_0, sizeof(base_addr_0));
	memcpy(base_addr_1, discovery_base_addr_1, sizeof(base_addr_1));
	memcpy(addr_prefix, discovery_addr_prefix, sizeof(addr_prefix));
}

inline void esb_set_addr_paired(void)
{
	// Recreate receiver address
	uint8_t addr_buffer[16] = {0};
	for (int i = 0; i < 4; i++) {
		addr_buffer[i] = paired_addr[i + 2];
		addr_buffer[i + 4] = paired_addr[i + 2] + paired_addr[6];
	}
	for (int i = 0; i < 8; i++) {
		addr_buffer[i + 8] = paired_addr[7] + i;
	}
	for (int i = 0; i < 16; i++) {
		if (addr_buffer[i] == 0x00 || addr_buffer[i] == 0x55
			|| addr_buffer[i] == 0xAA) { // Avoid invalid addresses (see nrf datasheet)
			addr_buffer[i] += 8;
		}
	}
	memcpy(base_addr_0, addr_buffer, sizeof(base_addr_0));
	memcpy(base_addr_1, addr_buffer + 4, sizeof(base_addr_1));
	memcpy(addr_prefix, addr_buffer + 8, sizeof(addr_prefix));
}

static int esb_send_pair_step(uint8_t step)
{
	tx_payload_pair.data[1] = step;
	int err = esb_write_payload(&tx_payload_pair);
	if (err == -ENOSPC) {
		esb_flush_tx();
		err = esb_write_payload(&tx_payload_pair);
	}
	if (err) {
		LOG_ERR("Failed to queue pairing burst step %u: %d", step, err);
		return err;
	}
	err = esb_start_tx();
	if (err == -EBUSY) {
		LOG_DBG("Pairing burst step %u already pending", step);
		err = 0;
	} else if (err) {
		LOG_ERR("Failed to start pairing burst step %u: %d", step, err);
	}
	return err;
}

static void esb_reset_pair(void)
{
	pairing_request = 0;
	bool reset = paired_addr[0] || esb_conn_state != ESB_ST_PAIRING || pairing_search_active;
	if (reset) {
		esb_deinitialize();
		esb_conn_state = ESB_ST_PAIRING;
		pairing_search_active = false;
		channel_confirm_capable = false;
	}
	memset(paired_addr, 0, sizeof(paired_addr));
	if (reset) {
		tracker_events_session_changed();
	}
}

int esb_set_pair(uint64_t addr)
{
	// Use device address as unique identifier (although it is not actually guaranteed, see datasheet)
	uint64_t *device_addr = (uint64_t *)NRF_FICR->DEVICEADDR;
	uint8_t buf[6] = {0};
	memcpy(buf, device_addr, 6);
	uint8_t checksum = crc8_ccitt(0x07, buf, 6);
	if (checksum == 0) {
		checksum = 8;
	}
	if ((addr & 0xFF) != checksum) {
		LOG_INF("Incorrect checksum");
		led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_REJECTED);
		return -EINVAL;
	}
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	esb_reset_pair();
	memcpy(paired_addr, &addr, sizeof(paired_addr));
	tracker_events_session_changed();
	LOG_INF("Paired");
	int err = sys_write(PAIRED_ID, retained->paired_addr, paired_addr, sizeof(paired_addr));
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_PARTIAL : LED_SUCCESS);
	return err;
}

#if USER_SHUTDOWN_ENABLED
/* The radio mutex excludes writers. Drain any relay window before deciding
 * whether a late delivery has already ended this outage. */
static bool esb_timeout_locked(int64_t started, bool pairing)
{
	if (shutdown_requested || radio_user_disabled || !esb_initialized
	    || k_uptime_get() - started <= CONFIG_CONNECTION_TIMEOUT_DELAY
	    || get_status(SYS_STATUS_SERIAL_ACTIVE) || get_status(SYS_STATUS_CALIBRATION_RUNNING)
#if CONFIG_CONNECTION_OVER_HID
	    || get_status(SYS_STATUS_USB_CONNECTED)
#endif
#if CONFIG_SENSOR_USE_TCAL
	    || sensor_tcal_get_auto_calibration()
#endif
#if CONFIG_SENSOR_TCAL_HEATED
	    || sensor_tcal_heated_busy()
#endif
	    || test_mode_get() || connection_get_data_collection() || connection_get_data_collection_batch()
	    || connection_get_ota_suppressed() || esb_ota_is_active() || esb_raw_rx_quiesce()) {
		return false;
	}
	bool idle = esb_is_idle();
	bool still_lost = pairing ? !paired_addr[0] :
		esb_conn_state == ESB_ST_RECOVERING && ping_failures >= TX_ERROR_THRESHOLD
		&& started > 0 && started == connection_error_start_time;
	if (!idle || !still_lost || atomic_get(&ota_rx_head) != atomic_get(&ota_rx_tail)) {
		esb_raw_rx_resume();
		return false;
	}

	if (get_status(SYS_STATUS_PLUGGED)) {
		esb_deinitialize();
		esb_conn_state = ESB_ST_SUSPENDED;
		ping_failures = 0;
		ping_success_streak = 0;
		connection_error_start_time = 0;
		set_status(SYS_STATUS_CONNECTION_ERROR, false);
		clocks_stop();
		LOG_INF("Connection timeout on external power, ESB suspended");
	} else {
		shutdown_requested = sys_request_system_off() == 0;
		if (shutdown_requested) {
			relay_wake();
			LOG_WRN("Connection timeout after %dm, shutting down", CONFIG_CONNECTION_TIMEOUT_DELAY / 60000);
		}
	}
	esb_raw_rx_resume();
	return shutdown_requested || esb_conn_state == ESB_ST_SUSPENDED;
}
#endif

static void esb_pair(bool allow_automatic_pair)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
#if CONFIG_CONNECTION_OVER_HID
	allow_automatic_pair = allow_automatic_pair && !get_status(SYS_STATUS_USB_CONNECTED);
#endif
	if (radio_user_disabled || esb_conn_state != ESB_ST_PAIRING
	    || (!paired_addr[0] && !pairing_request && !allow_automatic_pair)) {
		k_mutex_unlock(&esb_radio_lock);
		return;
	}

	// Reset ping state when starting pairing
	ping_failures = 0;
	set_status(SYS_STATUS_CONNECTION_ERROR, false);
	connection_error_start_time = 0;
	shutdown_requested = false;
	ping_pending = false;
	// Reset time sync state
	esb_clear_time_sync_state();
	if (!paired_addr[0]) // zero, no receiver paired
	{
		LOG_INF("Pairing");
		esb_set_addr_discovery();
		esb_initialize(true);
		//		timer_init(); // TODO: shouldn't be here!!!
		tx_payload_pair.noack = false;
		// Use device address as unique identifier (although it is not actually guaranteed, see datasheet)
		uint64_t *addr = (uint64_t *)NRF_FICR->DEVICEADDR;
		memcpy(&tx_payload_pair.data[2], addr, 6);
		LOG_INF("Device address: %012llX", *addr & 0xFFFFFFFFFFFF);
		uint8_t checksum = crc8_ccitt(0x07, &tx_payload_pair.data[2], 6);
		if (checksum == 0) {
			checksum = 8;
		}
		LOG_INF("Checksum: %02X", checksum);
		tx_payload_pair.data[0] = checksum; // Use checksum to make sure packet is for this device
		struct led_token pairing = led_begin(LED_OWNER_RADIO, pairing_request ? pairing_request : led_request_id());
		pairing_request = 0;
		pairing_search_active = true;
#if USER_SHUTDOWN_ENABLED
		int64_t pair_start_time = k_uptime_get();
#endif
		uint8_t pair_home = radio_channel;
		unsigned pair_index = 0;
		unsigned pair_bursts = 0;
		uint32_t pair_generation = radio_session_generation;
		k_mutex_unlock(&esb_radio_lock);
		while (paired_addr[0] != checksum) {
			k_mutex_lock(&esb_radio_lock, K_FOREVER);
			if (!esb_initialized || radio_user_disabled
			    || pair_generation != radio_session_generation) {
				pairing_search_active = false;
				led_result(pairing, led_event_id(), LED_FAILED);
				k_mutex_unlock(&esb_radio_lock);
				return;
			}
			if (!esb_is_idle()) {
				k_mutex_unlock(&esb_radio_lock);
				watchdog_feed(WDT_CHANNEL_ESB);
				k_msleep(5);
				continue;
			}
			if (pair_bursts >= 3) {
				pair_ack_pending = false;
				esb_flush_tx();
				esb_flush_rx();
				unsigned next = (pair_index + 1) % channel_candidate_count(pair_home);
				uint8_t ch = channel_candidate(pair_home, next);
				if (esb_set_rf_channel(ch) == 0) {
					radio_channel = ch;
					pair_index = next;
				}
				pair_bursts = 0;
			}
			++pair_bursts;

#if USER_SHUTDOWN_ENABLED
			if (esb_timeout_locked(pair_start_time, true)) {
				led_result(pairing, led_event_id(), LED_FAILED);
				if (esb_conn_state == ESB_ST_SUSPENDED) {
					pairing_search_active = false;
					k_mutex_unlock(&esb_radio_lock);
					return;
				}
			}
#endif
			if (paired_addr[0]) {
				LOG_INF("Incorrect checksum: %02X", paired_addr[0]);
				paired_addr[0] = 0; // Packet not for this device
			}
			esb_flush_rx();
			esb_flush_tx();
			pair_ack_pending = false; // Reset before sending

			/* Feed ESB watchdog during pairing to prevent timeout */
			watchdog_feed(WDT_CHANNEL_ESB);

			/* The radio remains active between the three burst steps. */
			atomic_inc(&tx_clock_users);
			int clock_err = clocks_start();
			if (clock_err) {
				atomic_dec(&tx_clock_users);
				LOG_ERR("Pairing clock start failed: %d", clock_err);
				pairing_search_active = false;
				led_result(pairing, led_event_id(), LED_FAILED);
				k_mutex_unlock(&esb_radio_lock);
				return;
			}

			if (esb_send_pair_step(0)) {
				atomic_dec(&tx_clock_users);
				k_mutex_unlock(&esb_radio_lock);
				k_msleep(100);
				continue;
			}
			k_msleep(20); /* Deferred receiver registration may miss the first burst. */
			pair_ack_pending = true; // Set before step 1 which expects receiver response
			if (esb_send_pair_step(1)) {
				atomic_dec(&tx_clock_users);
				pair_ack_pending = false;
				k_mutex_unlock(&esb_radio_lock);
				k_msleep(100);
				continue;
			}
			k_msleep(2);
			esb_send_pair_step(2); // "acknowledge" pairing from receiver
			k_msleep(60 + (k_cycle_get_32() % 23));
			atomic_dec(&tx_clock_users);
			k_mutex_unlock(&esb_radio_lock);
		}
		/* Pair ACK is only an address hint. Confirm on the paired pipes before
		 * publishing success or writing either address or RF channel. */
		k_mutex_lock(&esb_radio_lock, K_FOREVER);
		if (radio_user_disabled || pair_generation != radio_session_generation
		    || paired_addr[0] != checksum) {
			pairing_search_active = false;
			led_result(pairing, led_event_id(), LED_FAILED);
			k_mutex_unlock(&esb_radio_lock);
			return;
		}
		pairing_search_active = false;
		tracker_events_session_changed();
		esb_deinitialize();
		pair_feedback = pairing;
		pair_provisional = true;
		pairing_search_active = true;
		pair_confirm_deadline = k_uptime_get() + CONFIG_CONNECTION_TIMEOUT_DELAY;
	}
	if (!paired_addr[0] || radio_user_disabled) {
		k_mutex_unlock(&esb_radio_lock);
		return;
	}
	LOG_INF("Tracker ID: %u", paired_addr[1]);
	uint64_t receiver_address = 0;
	memcpy(&receiver_address, &paired_addr[2], 6);
	LOG_INF("Receiver address: %012llX", receiver_address);

	connection_set_id(paired_addr[1]);
	set_tracker_id(paired_addr[1]);

	esb_set_addr_paired();
	esb_conn_state = ESB_ST_PAIRED;
	clocks_stop();
	if (esb_initialize(true)) {
		esb_conn_state = ESB_ST_PAIRING;
	}
	k_mutex_unlock(&esb_radio_lock);
}

int esb_clear_pair(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	esb_reset_pair();
	int err = sys_write(PAIRED_ID, retained->paired_addr, paired_addr, sizeof(paired_addr));
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
	LOG_INF("Pairing data reset");
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_PARTIAL : LED_SUCCESS);
	return err;
}

int esb_user_pair(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	LOG_INF("Pairing requested");
	esb_reset_pair();
	pairing_request = led_request_id();
	led_request_event(LED_OWNER_RADIO, pairing_request, led_event_id(), LED_ACCEPTED);
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
	return 0;
}

int esb_user_set_enabled(bool enabled)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	int err = 0;
	if (enabled) {
		if (esb_conn_state == ESB_ST_SUSPENDED) {
			esb_conn_state = ESB_ST_PAIRING;
		} else {
			err = esb_reinitialize();
		}
	} else {
		esb_deinitialize();
		if (esb_initialized) {
			/* Raw RX did not quiesce; the radio is still on. */
			err = -EBUSY;
		} else {
			/* Terminal radio-off also fences a queued or in-flight start. */
			clocks_stop();
		}
	}
	if (!err) radio_user_disabled = !enabled;
	k_mutex_unlock(&esb_radio_lock);
	esb_signal_wake();
	led_maintenance_publish(LED_OWNER_RADIO, radio_user_disabled);
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_FAILED : LED_SUCCESS);
	return err;
}

void esb_process_ota_rx_queue(void)
{
	for (;;) {
		uint8_t idx = (uint8_t)atomic_get(&ota_rx_tail);
		if (idx == atomic_get(&ota_rx_head)) {
			break;
		}
		if (ota_rx_queue[idx].data[0] != ESB_OTA_DATA_TYPE &&
		    ota_rx_queue[idx].data[0] != ESB_OTA_DATA_CRC32_TYPE) {
			LOG_WRN("OTA queue: non-data type=0x%02X len=%u",
				ota_rx_queue[idx].data[0], ota_rx_queue[idx].length);
		}
		esb_ota_process_rx_packet(ota_rx_queue[idx].data,
					  ota_rx_queue[idx].length);
		atomic_set(&ota_rx_tail, (idx + 1) % OTA_RX_QUEUE_SIZE);
	}
}

/* MANUAL_START can drain an already-active FIFO. Keep RX masked until the
 * successful queue operation and its PING identity and timestamps are visible. */
static int esb_queue_ping(const struct esb_payload *payload)
{
	unsigned key = irq_lock();
	int status = esb_write_payload(payload);
	if (status == 0) {
		uint64_t kernel_ticks = k_uptime_ticks();
		struct ping_history_entry *entry = &ping_history[ping_history_idx];
		entry->counter = payload->data[2];
		entry->ping_ticks = (uint32_t)net_ticks_from_kernel64(kernel_ticks);
		entry->ping_ticks_kernel = (uint32_t)kernel_ticks;
		entry->valid = true;
		ping_history_idx = (ping_history_idx + 1) % PING_HISTORY_SIZE;
		ping_send_time = (int64_t)k_ticks_to_ms_floor64(kernel_ticks);
		ping_ctr_sent = payload->data[2];
		ping_channel_confirm_sent = (payload->data[7] & ESB_PING_FLAG_CHANNEL_CONFIRM) != 0;
		wom_command.sent_flag = payload->data[7];
		wom_command.sent_token =
			(payload->data[7] == ESB_PING_FLAG_WOM_RESULT
			 || payload->data[7] == ESB_PING_FLAG_WOM_ERROR)
			? ((uint16_t)payload->data[10] << 8) | payload->data[11] : 0;
		ping_counter++;
		ping_pending = true;
	}
	irq_unlock(key);
	if (status == 0) {
		esb_signal_wake();
	}
	return status;
}

static void esb_prepare_ping(uint8_t *data)
{
	data[7] &= ~ESB_PING_FLAG_CHANNEL_CONFIRM;
	if (!channel_confirmed && !channel_legacy_peer) {
		/* Never echo an unexecuted control while asking for channel proof. */
		data[7] = ESB_PING_FLAG_CHANNEL_CONFIRM;
	}
	// Set sequence number
	data[2] = ping_counter;
	struct esb_network_clock clock;
	if (esb_get_network_clock(&clock)) {
		uint32_t server_time_ticks = clock.receiver_ticks;
		data[3] = (server_time_ticks >> 24) & 0xFF;
		data[4] = (server_time_ticks >> 16) & 0xFF;
		data[5] = (server_time_ticks >> 8) & 0xFF;
		data[6] = server_time_ticks & 0xFF;
	} else {
		LOG_DBG("Sending PING while time not synced - attempting to re-sync");
	}
	esb_wom_prepare_ping(data);
	// Calculate crc8 checksum over first 12 bytes
	uint8_t crc_calc = crc8_ccitt(0x07, data, ESB_PING_LEN - 1);
	data[ESB_PING_LEN - 1] = crc_calc;
}

/* Claim and submit without an interruptible ownership handoff. The caller
 * has already admitted this slot; final validation still uses the live clock. */
#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
static int esb_submit_guarded(const struct esb_payload *payload, uint32_t wait_cycles)
{
#ifndef CONFIG_RELAY_CYCLE_DIAGNOSTICS
	(void)wait_cycles;
#endif
	unsigned key = irq_lock();
	if (esb_air_claim() != 0) {
		direct_fail[1]++;
		irq_unlock(key);
		return -EBUSY;
	}
	int err = -EAGAIN;
	LEDGER_SOURCE_REASON(LEDGER_REFUSAL_FINAL);
	if (!channel_wait_normal && !layout_stale && esb_initialized && esb_is_idle()
	    && (tdma_profile_get() || esb_layout_granted()) && tdma_slot_tx_valid((uint8_t)payload->length)) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_QUEUE);
		err = esb_write_payload(payload);
		if (err == 0) {
#if defined(CONFIG_SOC_SERIES_NRF54L)
			last_tx_time = k_uptime_get();
#endif
			esb_write_queued++;
			consecutive_enomem_errors = 0;
#ifdef CONFIG_RELAY_LEDGER_TIMING
			ledger_source_tx_tick = ledger_source_target_tick;
			ledger_source_tx_pending = ledger_source_target_tick != 0;
#endif
			esb_start_queued_tx();
#ifdef CONFIG_RELAY_LEDGER_TIMING
			ledger_source_start_cycles = relay_cycle_now();
#endif

#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
			if (wait_cycles) {
				relay_cycle_max(&direct_start_cycles_max, wait_cycles);
			}
#endif
		} else if (err == -ENOMEM) {
			esb_write_dropped++;
		}
	}
#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_source_final_cycles = relay_cycle_now();
#endif

	direct_fail[2] += err == -EAGAIN;
	irq_unlock(key);
	esb_air_release();
	return err;
}

static bool esb_pre_jitter_done;

#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
static int esb_write_clocked(uint8_t *data, bool no_ack, size_t data_length, bool stream_source)
{
	bool jitter_done = esb_pre_jitter_done;
	esb_pre_jitter_done = false;
	LEDGER_SOURCE_REASON(LEDGER_REFUSAL_NONE);
#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_source_admit_cycles = ledger_source_write_cycles;
#endif
	LEDGER_WINDOW_RESET();
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		return -EACCES;
	}
	if (channel_wait_normal && !esb_ota_is_active()
	    && data_length > 0 && data[0] != ESB_PING_TYPE
	    && data[0] != ESB_OTA_FW_INFO_TYPE) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_CHANNEL);
		return -EAGAIN;
	}
	if (data_length < 1) {
		LOG_ERR("Invalid data length %u", data_length);
		return -EINVAL;
	}

	bool is_ping = data[0] == ESB_PING_TYPE;
	bool is_raw = (data[0] >= 0x10 && data[0] <= 0x14);
	bool is_batch_raw = is_raw && connection_get_data_collection_batch();
	/* Meta (0x12) and calibration (0x14) are the host's only calibration
	 * source; keep their reliable retry path even in lossy batch mode.
	 * TDMA admission below still schedules them like batch stream data. */
	bool is_batch_stream = is_batch_raw
		&& data[0] != ESB_RAW_META_TYPE && data[0] != ESB_RAW_CAL_TYPE;
	/* Batch stream loss is intentional: an ACK timeout plus hardware retry
	 * can outlive the slot reserved for one raw packet. Keep ACK/retries for
	 * metadata, calibration, PING, and reliable single-target collection. */
	no_ack = no_ack || is_batch_stream || tdma_profile_get();
	bool drop_on_fifo_full = is_batch_stream || (no_ack && !is_raw);
	bool guarded_noack = no_ack && !is_raw && tdma_is_enabled();
	/* Guarded relay data checks its live grant at admission and again under
	 * irq_lock before queueing. Keep the early gate for all other traffic. */
	bool admission_checks_grant = guarded_noack && tdma_profile_get();
	if (stream_source && !admission_checks_grant) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_LAYOUT);
		return -EAGAIN;
	}
	if ((layout_stale || (!admission_checks_grant && !esb_layout_granted()))
	    && !esb_ota_is_active() && !is_ping && data[0] != ESB_OTA_FW_INFO_TYPE) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_LAYOUT);
		return -EAGAIN;
	}
	if (!stream_source) drop_failed_tx_payload_if_pending();

	struct esb_payload tx_payload = ESB_CREATE_PAYLOAD(0);
	tx_payload.pipe = 1 + (tracker_id % 7);
	tx_payload.noack = no_ack;
	tx_payload.length = data_length;

	if (is_ping) {
		esb_prepare_ping(data);
	}
	memcpy(tx_payload.data, data, data_length);

#if ESB_TRACK_LAST_TX
	// Record this packet for TX_FAILED diagnostics
	last_tx.type = data[0];
	last_tx.noack = no_ack;
	last_tx.length = data_length;
	last_tx.timestamp = k_uptime_get();
#endif

	/*
	 * Synchronized PING already claimed the shared own-slot frame in the
	 * connection thread. Normal NoACK claims it here. Both must queue only while
	 * ESB is idle: MANUAL_START auto-drains queued payloads once a TX chain runs.
	 */
	uint32_t wait_cycles = 0;
	int64_t sync_age = is_ping && tdma_is_enabled() ? esb_get_sync_age_ms() : -1;
	if (sync_age >= 0 && sync_age <= PING_INTERVAL_MS * 10) {
		if (!esb_is_idle()) {
			tdma_note_radio_busy();
			return -EBUSY;
		}
	} else if (is_batch_raw || (no_ack && !is_raw)) {
#if CONFIG_CONNECTION_TDMA
		/* A staged withdrawal can disable TDMA after the early gate.
		 * Prepared sources must still take non-sleeping admission. */
		if (stream_source || tdma_is_enabled()) {
			do {
				/* Payload bytes and metadata are ready before the slot wait. */
#ifdef CONFIG_RELAY_LEDGER_TIMING
				ledger_source_admit_cycles = relay_cycle_now();
#endif
				/* The relay payload is ready and this wait only spins to the
				 * existing slot edge. Defer IRQ work through final submission
				 * so a preemption cannot consume its one-tick deadline margin. */
				unsigned admission_key = admission_checks_grant ? irq_lock() : 0;
				bool admitted = admission_checks_grant
					? tdma_admit_stream_source((uint8_t)data_length)
					: tdma_wait_for_slot((uint8_t)data_length);
#ifdef CONFIG_RELAY_LEDGER_TIMING
				ledger_source_wait_cycles = relay_cycle_now();
#endif
				if (!admitted) {
					if (admission_checks_grant) irq_unlock(admission_key);
					direct_fail[0]++;
					LEDGER_SOURCE_REASON(LEDGER_REFUSAL_ADMISSION);
					return -EAGAIN;
				}
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
				if (!wait_cycles) {
					wait_cycles = relay_cycle_now();
				}
#endif
				/* Enter the protected final path
				 * immediately, avoiding repeated idle checks and an unlocked
				 * claim/relock interval after admission. */
				if (admission_checks_grant) {
					int result = esb_submit_guarded(&tx_payload, wait_cycles);
					irq_unlock(admission_key);
					return result;
				}
				if (esb_is_idle()) {
					break;
				}
				tdma_note_radio_busy();
			} while (esb_ready());
			if (!esb_is_idle()) {
				return -EBUSY;
			}
		} else
#endif
		{
			if (!jitter_done) {
				uint32_t jitter_us = (k_cycle_get_32() & 0x3FF) % 1000;
				if (jitter_us > 100) {
					k_usleep(jitter_us);
				}
			}
		}
	}

	/* Own the air from here to TX start; a relay RX window in another
	 * slot may still be closing. */
	if (!guarded_noack && esb_air_claim() != 0) {
		direct_fail[1]++;
		return -EBUSY;
	}

	if (guarded_noack) {
		return esb_submit_guarded(&tx_payload, wait_cycles);
	}

	// Try to queue the packet (now inside the TDMA slot window)
	int queue_status = is_ping && data_length == ESB_PING_LEN
		? esb_queue_ping(&tx_payload) : esb_write_payload(&tx_payload);

	if (queue_status == -ENOMEM && drop_on_fifo_full) {
		esb_write_dropped++;
		if (esb_is_idle()) {
			esb_start_queued_tx();
		}
		esb_air_release();
		return queue_status;
	}

	if (queue_status == -ENOMEM) {
		if (esb_is_idle()) {
			(void)esb_flush_tx();
		} else {
			k_msleep(1);
			drop_failed_tx_payload_if_pending();
		}
		queue_status = is_ping && data_length == ESB_PING_LEN
			? esb_queue_ping(&tx_payload) : esb_write_payload(&tx_payload);
	}

	// manually repeat raw IMU/mag packets for better reliability
	// Skip duplication for raw meta and calibration
	// which are sent at controlled intervals with guaranteed delivery
	if (queue_status == 0 && is_raw && !is_batch_raw
	    && data[0] != ESB_RAW_META_TYPE && data[0] != ESB_RAW_CAL_TYPE) {
		tx_payload.noack = true;
		int dup_status = esb_write_payload(&tx_payload);
		if (dup_status == 0) {
			esb_write_dup_queued++;
		}
	}
# if 0
	if (no_ack && !is_raw) {
		// manually repeat packet for noack packets for better reliability
		int dup_ret = esb_write_payload(&tx_payload);
		if (dup_ret != 0) {
			LOG_WRN("Redundant copy queue failed: %d", dup_ret);
		} else {
			esb_write_dup_queued++;
		}
		queue_status = dup_ret;
	}
#endif
	if (is_ping && queue_status == 0 && data_length == ESB_PING_LEN) {
		LOG_DBG("PING queued (ctr=%u)", (unsigned)tx_payload.data[2]);
	} else if (is_ping && queue_status != 0) {
		// PING failed to queue - this is critical!
		const char *err_str = "unknown";
		if (queue_status == -ENOMEM) {
			err_str = "ENOMEM (FIFO full)";
		} else if (queue_status == -ENOSPC) {
			err_str = "ENOSPC (FIFO full)";
		} else if (queue_status == -EACCES) {
			err_str = "EACCES (access denied)";
		} else if (queue_status == -ENODATA) {
			err_str = "ENODATA (no data available)";
		}

		// Only log if this is the first failure or every 10th failure
		if (consecutive_enomem_errors == 1 || consecutive_enomem_errors % 10 == 0) {
			LOG_ERR(
				"esb_write: PING failed to queue (ctr=%u, err=%d %s, consecutive=%u)",
				tx_payload.data[2],
				queue_status,
				err_str,
				consecutive_enomem_errors
			);
		}
	}

	// Handle -ENOMEM error (ESB in bad state) with recovery mechanism
	if (queue_status == -ENOMEM || queue_status == -ENOSPC) {
		int64_t now = k_uptime_get();

		// Reset counter if this is the first error in a while
		if (now - last_enomem_time > ENOMEM_ERROR_WINDOW_MS) {
			consecutive_enomem_errors = 0;
		}

		consecutive_enomem_errors++;
		last_enomem_time = now;

		// Try simple flush first (only if ESB is idle)
		int flush_result = esb_flush_tx();

		if (flush_result == 0) {
			// Flush succeeded
			LOG_DBG("TX FIFO flushed successfully, err_count=%u", consecutive_enomem_errors);
			consecutive_enomem_errors = 0; // Reset after successful flush
		} else if (flush_result == -EBUSY) {
			// ESB is busy transmitting, this is normal - just wait
			if (consecutive_enomem_errors >= ENOMEM_ERROR_THRESHOLD) {
				// Only log warning if we've hit threshold
				LOG_WRN("ESB TX FIFO full for %u consecutive attempts (ESB busy)", consecutive_enomem_errors);

				// Only use suspend as last resort after many failures
				if (consecutive_enomem_errors >= ENOMEM_ERROR_THRESHOLD * 2) {
					LOG_ERR("Forcing recovery after %u errors", consecutive_enomem_errors);

					// Suspend and flush
					int suspend_result = esb_suspend();
					if (suspend_result == 0 || suspend_result == -EALREADY) {
						flush_result = esb_flush_tx();
						if (flush_result == 0) {
							LOG_INF("Recovered via suspend+flush");
							consecutive_enomem_errors = 0;
						} else {
							// Complete reinitialization
							LOG_ERR("Reinitializing ESB");
							esb_deinitialize();
							k_msleep(1);
							esb_initialize(true);
							consecutive_enomem_errors = 0;
						}
					}
				}
			}
			// Wait for hardware to finish current transmission
			k_msleep(1);
		}
	} else if (queue_status == 0) {
		// Success - reset error counter
		consecutive_enomem_errors = 0;
	}

	// Log error if queue failed
	if (queue_status != 0 && consecutive_enomem_errors % 10 == 1) {
		// Only log every 10th error to reduce noise
		LOG_ERR("esb_write: failed to queue packet, err=%d (logged every 10 errors)", queue_status);
	}

	// Record last TX time
	if (queue_status == 0) {
#if defined(CONFIG_SOC_SERIES_NRF54L)
		unsigned key = irq_lock();
		last_tx_time = k_uptime_get();
		irq_unlock(key);
#endif
		esb_write_queued++;
	}

	/*
	 * In MANUAL_START mode the radio auto-drains the FIFO once started.
	 * esb_start_tx() only needs to kick the first packet; if -EBUSY,
	 * the TX chain is already running and our queued packet will be
	 * sent automatically.  No retry or recovery needed.
	 */
	if (queue_status == 0) {
		esb_start_queued_tx();
	}
	esb_air_release();
	return queue_status;
}

void esb_source_end(struct esb_source_guard *guard)
{
	if (!guard->active) return;
	guard->active = false;
#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
    uint32_t elapsed = relay_cycle_now() - guard->irq_start;
    unsigned bucket = MIN(guard->irq_length, 255U);
    source_irq_probe[bucket].count++;
    if (elapsed > source_irq_probe[bucket].maximum) {
        source_irq_probe[bucket].maximum = elapsed;
        source_irq_probe[bucket].target = guard->irq_target;
    }
#endif
	irq_unlock(guard->key);
	esb_write_rate_tick();
	esb_release_tx_clock(false);
	k_mutex_unlock(&esb_radio_lock);
}

bool esb_source_begin(struct esb_source_guard *guard, uint32_t target)
{
	guard->active = false;
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING || radio_user_disabled) {
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	atomic_inc(&tx_clock_users);
	int err = clock_status ? 0 : clocks_start();
	/* Recovery and its logging must precede the fresh-pose wake. */
	if (!err) drop_failed_tx_payload_if_pending();
	if (err || !tdma_wait_network_tick(target - 4U)) {
		esb_release_tx_clock(false);
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	guard->key = irq_lock();
#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
    guard->irq_start = relay_cycle_now();
    guard->irq_target = target;
    guard->irq_length = 0;
#endif
	guard->active = true;
	return true;
}

int esb_source_write(struct esb_source_guard *guard, uint8_t *data, size_t length)
{
#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
    guard->irq_length = length;
#endif
	/* A profile change must never enter a sleeping legacy wait under IRQ lock. */
	int err = -EAGAIN;
	LEDGER_SOURCE_REASON(LEDGER_REFUSAL_LAYOUT);
#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_source_setup_cycles = relay_cycle_now();
	ledger_source_wait_cycles = ledger_source_final_cycles = ledger_source_start_cycles = 0;
#endif
	if (tdma_profile_get() && tdma_is_enabled()) {
		err = esb_write_clocked(data, true, length, true);
	}
	esb_source_end(guard);
	return err;
}

int esb_write(uint8_t *data, bool no_ack, size_t data_length)
{
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		return -EACCES;
	}
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING || radio_user_disabled) {
		k_mutex_unlock(&esb_radio_lock);
		return -EACCES;
	}
	bool jitter_done = false;
#if !defined(CONFIG_SOC_SERIES_NRF54L) && !IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH)
	if (data_length < 1) {
		LOG_ERR("Invalid data length %u", data_length);
		k_mutex_unlock(&esb_radio_lock);
		return -EINVAL;
	}
	if (channel_wait_normal && !esb_ota_is_active()
	    && data[0] != ESB_PING_TYPE && data[0] != ESB_OTA_FW_INFO_TYPE) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_CHANNEL);
		k_mutex_unlock(&esb_radio_lock);
		return -EAGAIN;
	}
	bool pre_is_ping = data[0] == ESB_PING_TYPE;
	bool pre_is_raw = (data[0] >= 0x10 && data[0] <= 0x14);
	bool pre_is_batch_raw = pre_is_raw && connection_get_data_collection_batch();
	bool pre_is_batch_stream = pre_is_batch_raw
		&& data[0] != ESB_RAW_META_TYPE && data[0] != ESB_RAW_CAL_TYPE;
	bool pre_no_ack = no_ack || pre_is_batch_stream || tdma_profile_get();
	bool pre_tdma = tdma_is_enabled();
	bool pre_guarded_noack = pre_no_ack && !pre_is_raw && pre_tdma;
	bool pre_admission_checks_grant = pre_guarded_noack && tdma_profile_get();
	if ((layout_stale || (!pre_admission_checks_grant && !esb_layout_granted()))
	    && !esb_ota_is_active() && !pre_is_ping && data[0] != ESB_OTA_FW_INFO_TYPE) {
		LEDGER_SOURCE_REASON(LEDGER_REFUSAL_LAYOUT);
		k_mutex_unlock(&esb_radio_lock);
		return -EAGAIN;
	}
	static uint32_t hfxo_lead_ticks = 66U; /* ~2.0 ms initial conservative lead */
	static uint32_t hfxo_max_start_ticks;
	static uint8_t hfxo_start_samples;
	bool can_presleep = (pre_is_batch_raw || (pre_no_ack && !pre_is_raw))
		&& !pre_is_ping && atomic_get(&tx_clock_users) == 0 && !tdma_profile_get();
	if (can_presleep) {
#if CONFIG_CONNECTION_TDMA
		if (pre_tdma) {
			enum tdma_presleep_result pre = tdma_presleep_for_slot((uint8_t)data_length, hfxo_lead_ticks);
			if (pre == TDMA_PRESLEEP_DEFER) {
				direct_fail[0]++;
				LEDGER_SOURCE_REASON(LEDGER_REFUSAL_ADMISSION);
				if (esb_is_idle() && esb_conn_state != ESB_ST_PAIRING && !connection_get_data_collection()) {
					clocks_stop();
				}
				k_mutex_unlock(&esb_radio_lock);
				return -EAGAIN;
			}
		} else
#endif
		{
			uint32_t jitter_us = (k_cycle_get_32() & 0x3FF) % 1000;
			if (jitter_us > 100) {
				k_usleep(jitter_us);
			}
			jitter_done = true;
		}
	}
#endif
	atomic_inc(&tx_clock_users);
	/* The reference prevents clocks_stop while the existing HFXO is used. */
#if !defined(CONFIG_SOC_SERIES_NRF54L) && !IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH)
	bool cold_start = !clock_status;
	uint64_t start_ticks = cold_start ? k_uptime_ticks() : 0;
#endif
	int err = clock_status ? 0 : clocks_start();
#if !defined(CONFIG_SOC_SERIES_NRF54L) && !IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH)
	if (err == 0 && cold_start) {
		uint64_t elapsed = net_ticks_from_kernel64(k_uptime_ticks() - start_ticks);
		if (elapsed > 66U) {
			elapsed = 66U;
		}
		if ((uint32_t)elapsed > hfxo_max_start_ticks) {
			hfxo_max_start_ticks = (uint32_t)elapsed;
		}
		if (hfxo_start_samples < 8U) {
			hfxo_start_samples++;
		}
		if (hfxo_start_samples >= 8U) {
			uint32_t adapted = hfxo_max_start_ticks + 6U;
			if (adapted < 16U) {
				adapted = 16U;
			}
			hfxo_lead_ticks = adapted < 66U ? adapted : 66U;
		}
	}
#endif
#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_source_setup_cycles = relay_cycle_now();
	ledger_source_wait_cycles = ledger_source_final_cycles = ledger_source_start_cycles = 0;
#endif

	if (err == 0) {
		esb_pre_jitter_done = jitter_done;
		err = esb_write_clocked(data, no_ack, data_length, false);
		esb_pre_jitter_done = false;
		/* Reporting can log and must run after the guarded submission. */
		esb_write_rate_tick();
	}
	esb_release_tx_clock(false);
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

/* R0-R1 is the existing two-attempt ACK exchange, with control frame owning its timing. */
int esb_write_maintenance(uint8_t *data)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	int err = -EAGAIN;
	if (esb_initialized && esb_conn_state != ESB_ST_PAIRING && !radio_user_disabled && esb_is_idle()) {
		drop_failed_tx_payload_if_pending();
		esb_prepare_ping(data);
		struct esb_payload payload = ESB_CREATE_PAYLOAD(0);
		payload.pipe = 1 + (tracker_id % 7);
		payload.noack = false;
		payload.length = ESB_PING_LEN;
		memcpy(payload.data, data, ESB_PING_LEN);
		uint32_t target;
#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS)
		relay_cycle_max(&maintenance_prepare_cycles_max, control_end_cycles);
#endif
		if (relay_next_maintenance(&target) && tdma_wait_network_tick(target)
		    && esb_air_claim() == 0) {
			unsigned key = irq_lock();
			/* Check after preparation and air ownership so a late owner stays silent. */
			if (relay_take_maintenance()) {
				err = esb_queue_ping(&payload);
				if (err == 0) {
					maintenance_sent++;
#if ESB_TRACK_LAST_TX || defined(CONFIG_SOC_SERIES_NRF54L)
					int64_t tx_now = k_uptime_get();
#endif
#if ESB_TRACK_LAST_TX
					last_tx.type = ESB_PING_TYPE;
					last_tx.noack = false;
					last_tx.length = ESB_PING_LEN;
					last_tx.timestamp = tx_now;
#endif
#if defined(CONFIG_SOC_SERIES_NRF54L)
					last_tx_time = tx_now;
#endif
					esb_start_queued_tx();
				}
			}
			irq_unlock(key);
			esb_air_release();
		}
	}
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

int esb_write_ping(uint8_t *data, bool force_resync)
{
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		return -EACCES;
	}
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING || radio_user_disabled) {
		k_mutex_unlock(&esb_radio_lock);
		return -EACCES;
	}
	atomic_inc(&tx_clock_users);
	/* The reference prevents clocks_stop while the existing HFXO is used. */
	int err = clock_status ? 0 : clocks_start();
	if (err == 0) {
		/* Clock startup must finish before guarded admission. */
		if (!force_resync && tdma_wait_for_ping_window() == TDMA_PING_DEFERRED) {
			err = -EAGAIN;
		} else {
			err = esb_write_clocked(data, false, ESB_PING_LEN, false);
			esb_write_rate_tick();
		}
	}
	/* Deferred PINGs keep HFXO warm for the next window without retaining
	 * ownership; TX completion or an explicit lifecycle stop can release it. */
	bool keep_clock_warm = err == -EAGAIN;
	esb_release_tx_clock(keep_clock_warm);
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

/* The connection owner submits a repair only in its live control grant. */
#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
int esb_write_relay(void)
{
	LEDGER_REPAIR_REASON(LEDGER_REFUSAL_GATE);
#ifdef CONFIG_RELAY_FRAME_LEDGER
	ledger_repair_wait_lateness = -32768;
#ifdef CONFIG_RELAY_LEDGER_TIMING
	ledger_repair_build_cycles = ledger_repair_final_cycles = 0;
	uint32_t admitted_cycles = 0;
#endif
#endif
	LEDGER_WINDOW_RESET();
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		return -EACCES;
	}
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	int err = -EAGAIN;
	/* relay admission and final validation both check the live grant. */

	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING || radio_user_disabled ||
	    channel_wait_normal || layout_stale || !tdma_profile_get() || esb_ota_is_active() ||
	    connection_get_data_collection() || connection_get_data_collection_batch() || !tdma_is_enabled()) {
		k_mutex_unlock(&esb_radio_lock);
		return err;
	}
	atomic_inc(&tx_clock_users);
	drop_failed_tx_payload_if_pending();
	err = clock_status ? 0 : clocks_start();
	if (err == 0) {
		/* Control grants name the repair slot directly. */
		uint32_t repair_target;
		uint8_t repair_slot;
		{
			if (!relay_next_repair(&repair_target, &repair_slot)) {
				LEDGER_REPAIR_REASON(LEDGER_REFUSAL_NO_TARGET);
				esb_release_tx_clock(false);
				k_mutex_unlock(&esb_radio_lock);
				return -EAGAIN;
			}
		}
		struct esb_payload tx_payload = ESB_CREATE_PAYLOAD(0);
		tx_payload.pipe = 1 + (tracker_id % 7);
		tx_payload.noack = true;
#ifdef CONFIG_RELAY_LEDGER_TIMING
		uint32_t build_cycles = relay_cycle_now();
#endif
		size_t length = relay_build_repair(tx_payload.data, repair_slot);
#ifdef CONFIG_RELAY_LEDGER_TIMING
		ledger_repair_build_cycles = relay_cycle_now() - build_cycles;
#endif
		/* Repair bytes are already final. Prepare diagnostics before admission,
		 * leaving the unchanged final deadline for validation and submission. */
		{
			tx_payload.length = length;
#if ESB_TRACK_LAST_TX
			last_tx.type = tx_payload.data[0];
			last_tx.noack = true;
			last_tx.length = length;
			last_tx.timestamp = k_uptime_get();
#endif
		}
		/* Hand off before the target so admission's clock/config work does not
		 * start at the TX edge. It still waits for the unchanged target offset. */
		if (!length || !tdma_wait_network_tick(repair_target - 4U)) {
			LEDGER_REPAIR_REASON(length ? LEDGER_REFUSAL_WAIT : LEDGER_REFUSAL_EMPTY);
			relay_repair_result(-EAGAIN);
			esb_release_tx_clock(false);
			k_mutex_unlock(&esb_radio_lock);
			return -EAGAIN;
		}
#ifdef CONFIG_RELAY_FRAME_LEDGER
		ledger_repair_wait_lateness = ledger_wait_lateness;
#endif
		/* Bind admission to the granting frame: a late owner must not reuse
		 * the same R slot of a later frame that may belong to another tracker. */
		uint32_t admit_now;
		bool admitted = tdma_wait_for_repair_slot(repair_slot, (uint8_t)length)
			&& tdma_network_now(&admit_now)
			&& (int32_t)(admit_now - repair_target) < (int32_t)RELAY_SLOT_TICKS;
#ifdef CONFIG_RELAY_LEDGER_TIMING
		admitted_cycles = relay_cycle_now();
#endif
		LEDGER_REPAIR_REASON(admitted ? LEDGER_REFUSAL_BUSY : LEDGER_REFUSAL_ADMISSION);
		err = admitted && esb_is_idle() ? 0 : -EAGAIN;
		if (err == 0) {
			err = esb_air_claim();
		}
		if (err == 0) {
			unsigned key = irq_lock();
#ifdef CONFIG_RELAY_LEDGER_TIMING
			ledger_repair_final_cycles = relay_cycle_now() - admitted_cycles;
#endif
			bool valid = tdma_repair_tx_valid(repair_slot, (uint8_t)length);
			bool ready = valid && !layout_stale && !channel_wait_normal;
			LEDGER_REPAIR_REASON(ready ? LEDGER_REFUSAL_QUEUE : LEDGER_REFUSAL_FINAL);
			err = ready ? esb_write_payload(&tx_payload) : -EAGAIN;
			if (err == 0) {
#if defined(CONFIG_SOC_SERIES_NRF54L)
				last_tx_time = k_uptime_get();
#endif
				esb_start_queued_tx();
			}
			irq_unlock(key);
			esb_air_release();
		}
		relay_repair_result(err);
	}
	esb_release_tx_clock(false);
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

/* Called only by the connection TX owner, never by an ISR/second producer.
 * Returns true while ordinary producer work must yield to rendezvous. */
bool esb_channel_search_poll(bool blocked)
{
	static int64_t ping_warning_at;
	static uint32_t ping_warning_session;

	/* A joiner's staging may already have promoted in the sensor thread.
	 * The fast path must not strand channel proof, a retune, or capture release. */
	if (!pair_provisional && !channel_wait_normal && !channel_search
	    && !atomic_get(&channel_found) && !atomic_get(&channel_redirect_pending)) {
		if (tdma_profile_get()) {
			return false;
		}
		if (esb_initialized && esb_conn_state != ESB_ST_PAIRING && !blocked
		    && !esb_ota_is_active() && atomic_get(&ota_rx_head) == atomic_get(&ota_rx_tail)
		    && ping_warning_at == 0
#if defined(CONFIG_CONNECTION_RELAY)
		    && !atomic_get(&capture_rx_acquired)
#endif
		) {
			unsigned age_key = irq_lock();
			int64_t now_fast = k_uptime_get();
			uint32_t lost_ms = (uint32_t)((uint32_t)now_fast - own_pong_time);
			struct link_inputs link = esb_link_inputs_locked((uint32_t)now_fast);
			irq_unlock(age_key);
			bool keep_channel = IS_ENABLED(CONFIG_CONNECTION_RELAY)
				? link_classify(&link) != LINK_LOST : ping_failures < 3 && lost_ms < 4500;
			if (keep_channel) {
				return false;
			}
		}
	}

	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (pair_provisional && k_uptime_get() >= pair_confirm_deadline) {
		esb_deinitialize(); /* Roll back the RAM-only identity and feedback. */
		pairing_search_active = false;
		k_mutex_unlock(&esb_radio_lock);
		return true;
	}
	if (ping_warning_session != radio_session_generation) {
		ping_warning_session = radio_session_generation;
		ping_warning_at = 0;
	}
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		ping_warning_at = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
#if defined(CONFIG_CONNECTION_RELAY)
	unsigned capture_key = irq_lock();
	if (!raw_rx_active && !tdma_profile_get()) {
		radio_capture_rx_release();
		atomic_clear(&capture_rx_acquired);
	}
	irq_unlock(capture_key);
#endif
	blocked |= esb_ota_is_active() || atomic_get(&ota_rx_head) != atomic_get(&ota_rx_tail);
	if (blocked && !atomic_get(&channel_found)) {
		/* Holds freeze retunes, not same-channel proof. Keep an outstanding
		 * proof PING alive so a pending UNSUPPRESS/ABORT can follow it. */
		unsigned key = irq_lock();
		if (atomic_get(&channel_redirect_pending)) {
			/* An advertisement held across another channel owner's exchange
			 * must be re-probed, not replayed as a deferred retune. */
			atomic_set(&channel_redirect_pending, false);
			ping_pending = false;
		}
		irq_unlock(key);
		int64_t now = k_uptime_get();
		search_deadline = now + 300;
		search_probe_at = now + 80;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	if (atomic_get(&channel_found)) {
		uint8_t stored = retained->rf_channel;
		uint8_t configured = esb_rf_channel_decode(stored);
		if (configured == ESB_RF_CHANNEL_DEFAULT) {
			configured = RADIO_RF_CHANNEL;
		}
		/* Do not reinterpret an explicit same-channel setting on startup.
		 * Only pairing or an automatic relocation chooses a new encoding. */
		if (channel_confirmed && (pair_provisional || configured != radio_channel)) {
			stored = radio_channel == RADIO_RF_CHANNEL
				? ESB_RF_CHANNEL_DEFAULT : esb_rf_channel_encode(radio_channel);
		}
		int address_error = 0;
		if (pair_provisional) {
			address_error = sys_write(PAIRED_ID, retained->paired_addr, paired_addr, sizeof(paired_addr));
		}
		int channel_error = 0;
		if (channel_confirmed && retained->rf_channel != stored) {
			channel_error = sys_write(RF_CHANNEL_ID, &retained->rf_channel, &stored, sizeof(stored));
			if (channel_error < 0) {
				LOG_WRN("Recovered channel persistence failed: %d", channel_error);
			}
		}
		if (pair_provisional) {
			pair_provisional = false;
			pairing_search_active = false;
			led_result(pair_feedback, led_event_id(),
				address_error || channel_error ? LED_PARTIAL : LED_SUCCESS);
			LOG_INF("Pairing confirmed on channel %u", radio_channel);
		}
		atomic_set(&channel_found, false);
		channel_search = false;
		channel_wait_normal = false;
		atomic_set(&channel_heard, false);
		esb_signal_wake();
		relay_wake();
		ping_warning_at = 0;
		set_status(SYS_STATUS_CONNECTION_ERROR, false);
		connection_error_start_time = 0;
		shutdown_requested = false;
		ping_success_streak = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	/* PONG RX updates own_pong_time in IRQ context. Sample it with the
	 * clock so a newer PONG cannot wrap the unsigned age into a false loss.
	 * Lost own PINGs alone never trigger a search: while the receiver is
	 * still heard (overheard PONGs) or within the uplink holdover, the
	 * tracker keeps its slot and sync and peers may relay its data. */
	unsigned age_key = irq_lock();
	int64_t now = k_uptime_get();
	uint32_t lost_ms = (uint32_t)((uint32_t)now - own_pong_time);
	struct link_inputs link = esb_link_inputs_locked((uint32_t)now);
	irq_unlock(age_key);
	bool keep_channel = IS_ENABLED(CONFIG_CONNECTION_RELAY)
		? link_classify(&link) != LINK_LOST : ping_failures < 3 && lost_ms < 4500;
	if (!channel_search && !channel_wait_normal && !atomic_get(&channel_redirect_pending)
	    && keep_channel) {
		ping_warning_at = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	/* Fast probes replace ping_send_time: retain legacy loss accounting
	 * independently of their cadence, including configured shutdown. */
	uint32_t missed = lost_ms / get_ping_interval_ms();
	if (missed > ping_failures) {
		ping_failures = missed;
	}
	/* Search probes refresh ping_send_time, so neither callback failures nor
	 * pending-PONG timeouts reliably report sustained loss. This owner reports
	 * progress by elapsed time, including counter jumps and a busy radio. */
	if (ping_failures >= 3 && now >= ping_warning_at) {
		LOG_WRN("Ping failed, total failures: %u", ping_failures);
		ping_warning_at = now + 10000;
	}
	if (ping_failures >= TX_ERROR_THRESHOLD && connection_error_start_time == 0) {
		connection_error_start_time = now;
		esb_conn_state = ESB_ST_RECOVERING;
		set_status(SYS_STATUS_CONNECTION_ERROR, true);
		esb_signal_wake();
	}
	/* MANUAL_START drains the FIFO: only idle + locked admission permits
	 * changing physical channel. No queued pose or OTA frame crosses it. */
	if (!esb_is_idle()) {
		k_mutex_unlock(&esb_radio_lock);
		return channel_search || channel_wait_normal || atomic_get(&channel_redirect_pending);
	}
	drop_failed_tx_payload_if_pending();
	/* Retunes and flushes below must not race a relay RX window. */
	if (esb_raw_rx_quiesce()) {
		k_mutex_unlock(&esb_radio_lock);
		return true;
	}
	if (!channel_search) {
		search_home = radio_channel;
		search_index = 0;
		search_step = 0;
		unsigned key = irq_lock();
		if (!channel_wait_normal) {
			/* Re-probe legacy peers on recovery, but never downgrade a
			 * receiver that demonstrated dedicated support this session. */
			channel_legacy_peer = false;
			channel_confirmed = false;
		}
		channel_search = true;
		channel_wait_normal = true;
		atomic_set(&channel_heard, false);
		atomic_set(&channel_found, false);
		ping_pending = false;
		irq_unlock(key);
		search_deadline = now + 240 + (k_cycle_get_32() % 61);
		search_probe_at = now;
		esb_flush_tx();
		esb_flush_rx();
		esb_clear_time_sync_state();
		memset(ping_history, 0, sizeof(ping_history));
		esb_presence_reset();
	}
	if (atomic_get(&channel_redirect_pending)) {
		unsigned key = irq_lock();
		uint8_t target = channel_redirect;
		ping_pending = false;
		atomic_set(&channel_found, false);
		atomic_set(&channel_heard, false);
		channel_confirmed = false;
		irq_unlock(key);
		esb_flush_tx();
		esb_flush_rx();
		esb_clear_time_sync_state();
		memset(ping_history, 0, sizeof(ping_history));
		esb_presence_reset();
		if (esb_set_rf_channel(target) != 0) {
			/* Keep the redirect pending; never publish a failed tune. */
			esb_raw_rx_resume();
			k_mutex_unlock(&esb_radio_lock);
			return true;
		}
		key = irq_lock();
		radio_channel = target;
		atomic_set(&channel_redirect_pending, false);
		irq_unlock(key);
		search_deadline = now + 300;
		search_probe_at = now;
	}
	if (now >= search_deadline) {
		/* A valid own NORMAL keeps this candidate while sync converges. */
		/* Invalidate the old outstanding probe atomically with the final
		 * RX result check; a late ISR must never confirm the next channel. */
		unsigned key = irq_lock();
		bool heard = atomic_get(&channel_heard) || atomic_get(&channel_found);
		atomic_set(&channel_heard, false);
		if (!heard) {
			ping_pending = false;
			channel_confirmed = false;
			channel_legacy_peer = false;
		}
		irq_unlock(key);
		if (heard) {
			search_deadline = now + 1000;
		} else {
			/* Every LINK_SEARCH_HOME_EVERY-th probe revisits home: a body
			 * over the receiver blocks every uplink at once and looks
			 * exactly like a channel move. */
			uint32_t next_step = search_step + 1U;
			uint8_t next_index = link_search_step_is_home(next_step) ? 0
				: (uint8_t)link_search_step_candidate(next_step, channel_candidate_count(search_home));
			uint8_t candidate = channel_candidate(search_home, next_index);
			esb_flush_tx();
			esb_flush_rx();
			if (esb_set_rf_channel(candidate) == 0) {
				radio_channel = candidate;
				search_index = next_index;
				search_step = next_step;
			}
			esb_clear_time_sync_state();
			memset(ping_history, 0, sizeof(ping_history));
			esb_presence_reset();
			search_deadline = now + 240 + (k_cycle_get_32() % 61);
			search_probe_at = now;
		}
	}
	if (now >= search_probe_at) {
		uint8_t ping[ESB_PING_LEN] = {ESB_PING_TYPE};
		ping[1] = tracker_id;
		ping[7] = esb_get_ping_ack_flag();
		esb_get_ping_request_data(&ping[8]);
		(void)esb_write_ping(ping, true);
		search_probe_at = now + 80 + (k_cycle_get_32() % 23);
	}
	esb_raw_rx_resume();
	k_mutex_unlock(&esb_radio_lock);
	return true;
}

int esb_channel_control_begin(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (esb_raw_rx_quiesce()) {
		k_mutex_unlock(&esb_radio_lock);
		return -ETIMEDOUT;
	}
	relay_reset();
	return 0;
}

void esb_channel_control_end(void)
{
	connection_request_ping_resync();
	esb_raw_rx_resume();
	k_mutex_unlock(&esb_radio_lock);
}

bool esb_ready(void)
{
	return esb_initialized && esb_conn_state != ESB_ST_PAIRING;
}

void esb_led_connection_facts(struct led_connection_facts *facts)
{
	unsigned key = irq_lock();
	struct link_inputs link = esb_link_inputs_locked(k_uptime_get_32());
	/* Healthy also while relayed: data provably reaches the receiver. Without an
	 * own PONG this session, only a confirmed relayed delivery counts (the own
	 * PONG age runs from session start, so it alone would read as healthy). */
	facts->healthy = esb_initialized && esb_conn_state == ESB_ST_PAIRED
		&& !esb_ota_is_active() && !channel_search && !channel_wait_normal && !layout_stale
		&& (IS_ENABLED(CONFIG_CONNECTION_RELAY)
			? (own_pong_seen || link.relayed_age_ms < LINK_RELAYED_TIMEOUT_MS) && link_delivering(&link)
			: own_pong_seen && ping_failures < 3 && (uint32_t)(k_uptime_get_32() - own_pong_time) < 4500);
	facts->radio_required = !radio_user_disabled && esb_conn_state != ESB_ST_SUSPENDED;
	facts->paired = paired_addr[0] != 0 && !pair_provisional;
	facts->pairing = pairing_search_active;
	irq_unlock(key);
}

uint8_t esb_get_ping_ack_flag(void)
{
	if (!channel_confirmed && !channel_legacy_peer) {
		return ESB_PING_FLAG_CHANNEL_CONFIRM;
	}
#if CONFIG_CONNECTION_RAW_COLLECTION
	/* A metadata PONG can replace the normal confirmation of a prior
	 * control command; acknowledge its token before that older flag. */
	if (metadata_echo_pending) {
		return ESB_PONG_FLAG_DATA_COLLECT_METADATA;
	}
#endif
	if (wom_command.response_pending) {
		return wom_command.result_flag;
	}
	if (!esb_remote_command_supported(received_remote_command)) {
		return ESB_PONG_FLAG_NORMAL;
	}
	if (acked_remote_command != ESB_PONG_FLAG_NORMAL) {
		return acked_remote_command;
	}
	if (received_remote_command == ESB_PONG_FLAG_RESET_BAT) {
		return ESB_PONG_FLAG_NORMAL; /* Echo only after the reset has persisted. */
	}
	if (received_remote_command != ESB_PONG_FLAG_NORMAL) {
		return received_remote_command;
	}
	return ESB_PONG_FLAG_NORMAL;
}
void esb_get_ping_request_data(uint8_t out[4])
{
	unsigned key = irq_lock();
	uint8_t flag = esb_get_ping_ack_flag();
	memset(out, 0, 4);
	if (flag == ESB_PONG_FLAG_TEST_MODE_ON) {
		uint16_t tps = test_mode_get_target_tps();
		out[0] = (uint8_t)(tps >> 8);
		out[1] = (uint8_t)tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
	} else if (flag == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
		out[0] = (uint8_t)connection_get_data_collection_batch_rate();
	} else if (flag == ESB_PONG_FLAG_DATA_COLLECT_METADATA) {
		out[0] = received_metadata_mask;
		out[1] = received_metadata_chunk;
		out[2] = (uint8_t)(received_metadata_token >> 8);
		out[3] = (uint8_t)received_metadata_token;
#endif
	} else if (flag == ESB_PING_FLAG_WOM_RESULT
	           || flag == ESB_PING_FLAG_WOM_ERROR) {
		out[0] = wom_command.result >> 8;
		out[1] = wom_command.result;
		out[2] = wom_command.cached_token >> 8;
		out[3] = wom_command.cached_token;
	}
	irq_unlock(key);
}

static uint32_t esb_project_network_ticks(
	uint32_t local, uint32_t reference, uint32_t offset, int32_t skew_ppb
)
{
	uint32_t elapsed = local - reference;
	int64_t product = (int64_t)skew_ppb * elapsed;
	/* Truncation is exactly zero for the frequent control frame-to-control frame snapshots. Avoid
	 * the software signed 64-bit divide on Cortex-M4 in that case. */
	int64_t correction = product > -1000000000LL && product < 1000000000LL
		? 0 : product / 1000000000LL;
	/* Keep the receiver's low32 epoch; zero is a valid synchronized tick. */
	return local + offset + (uint32_t)correction;
}

bool esb_get_status_clock(uint32_t *local_ticks, uint32_t *network_ticks)
{
	/* ESB RX publishes these fields in interrupt context. Capture the kernel
	 * timestamp and all eligibility/estimator state together; do the 64-bit
	 * conversions and skew arithmetic after releasing the interrupt lock. */
	unsigned key = irq_lock();
	uint64_t kernel_ticks = k_uptime_ticks();
	bool synced = server_time_synced && esb_conn_state == ESB_ST_PAIRED
		&& !channel_wait_normal && !atomic_get(&channel_redirect_pending)
		&& get_status(SYS_STATUS_CONNECTION_ERROR) == 0;
	int64_t max_age_ms = tdma_status_clock_max_age_ms();
	int64_t last_sync_ms = g_last_sync_timestamp;
	uint32_t offset = sync_filter.offset;
	uint32_t reference_ticks = sync_filter.last_local_ticks;
	int32_t skew_ppb = sync_filter.skew_ppb;
	irq_unlock(key);

	uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks);
	*local_ticks = local;
	*network_ticks = local;
	int64_t age_ms = (int64_t)k_ticks_to_ms_floor64(kernel_ticks) - last_sync_ms;
	if (!synced || max_age_ms < 0 || age_ms < 0 || age_ms > max_age_ms) {
		return false;
	}

	*network_ticks = esb_project_network_ticks(local, reference_ticks, offset, skew_ppb);
	return true;
}

#if defined(__GNUC__) && !defined(__clang__)
/* Attribute provenance: Round 10 grant/source/repair cohorts and round 11 acceptance retained this group; no isolated attribute-only saving is established. Keep pending A/B. */
__attribute__((optimize("O3")))
#endif
bool esb_get_network_clock(struct esb_network_clock *clock)
{
	unsigned key = irq_lock();
	uint64_t kernel_ticks = k_uptime_ticks();
	bool synced = server_time_synced;
	int64_t last_sync_ms = g_last_sync_timestamp;
	uint32_t offset = sync_filter.offset;
	uint32_t reference_ticks = sync_filter.last_local_ticks;
	int32_t skew_ppb = sync_filter.skew_ppb;
	irq_unlock(key);

	int64_t age_ms = (int64_t)k_ticks_to_ms_floor64(kernel_ticks) - last_sync_ms;
	if (!synced || age_ms < 0) {
		return false;
	}
	if (age_ms > TIME_SYNC_TIMEOUT_MS) {
		bool expired = false;
		key = irq_lock();
		if (server_time_synced && g_last_sync_timestamp == last_sync_ms) {
			server_time_synced = false;
			expired = true;
		}
		irq_unlock(key);
		if (expired) {
			LOG_WRN("Time sync timeout: %lld ms since last sync, clearing sync state", (long long)age_ms);
		}
		return false;
	}
	uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks);
	clock->receiver_ticks = esb_project_network_ticks(local, reference_ticks, offset, skew_ppb);
	clock->local_kernel_ticks = kernel_ticks;
	clock->sync_age_ms = (int32_t)age_ms;
	return true;
}

int64_t esb_get_sync_age_ms(void)
{
	struct esb_network_clock clock;
	return esb_get_network_clock(&clock) ? clock.sync_age_ms : -1;
}

static int64_t esb_remote_deadline_locked(void)
{
	uint8_t cmd = received_remote_command;
	if ((!channel_confirmed && !channel_legacy_peer) || atomic_get(&channel_redirect_pending)
	    || cmd == ESB_PONG_FLAG_NORMAL || remote_command_receive_time <= 0
#if CONFIG_CONNECTION_RAW_COLLECTION
	    || cmd == ESB_PONG_FLAG_DATA_COLLECT_METADATA
#endif
	    || (remote_command_rejected && (cmd == ESB_PONG_FLAG_RESET_BAT
	        || !esb_remote_command_supported(cmd)))) {
		return INT64_MAX;
	}
	if (cmd == acked_remote_command
	    && !(cmd == ESB_PONG_FLAG_TEST_MODE_ON && received_test_rate_tps != acked_test_rate_tps)
#if CONFIG_CONNECTION_RAW_COLLECTION
	    && !(cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON && received_batch_rate_hz != acked_batch_rate_hz)
#endif
	) {
		return INT64_MAX;
	}
	bool ota = cmd >= ESB_PONG_FLAG_OTA_QUERY_INFO && cmd <= ESB_PONG_FLAG_OTA_UNSUPPRESS;
	return remote_command_receive_time + (ota && !remote_command_rejected ? 0 : 100);
}

static void esb_remote_process(void)
{
	unsigned key = irq_lock();
	if (k_uptime_get() < esb_remote_deadline_locked()) {
		irq_unlock(key);
		return;
	}
	uint8_t cmd = received_remote_command;
	uint32_t generation = remote_command_generation;
	executing_shutdown_generation = generation;
	if (cmd == ESB_PONG_FLAG_TEST_MODE_ON) {
		executing_test_rate_tps = received_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
	} else if (cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
		executing_batch_rate_hz = received_batch_rate_hz;
#endif
	} else if (cmd == ESB_PONG_FLAG_SET_CHANNEL) {
		executing_channel_value = received_channel_value;
	} else if (cmd == ESB_PONG_FLAG_SENS_SET) {
		memcpy(executing_sens_cdeg, received_sens_cdeg, sizeof(executing_sens_cdeg));
	} else if (cmd == ESB_PONG_FLAG_SENS_AUTO) {
		executing_sens_auto_axis = received_sens_auto_axis;
		executing_sens_auto_revolutions = received_sens_auto_revolutions;
	}
	irq_unlock(key);

	int err = esb_remote_command_execute(cmd);
	key = irq_lock();
	if (generation == remote_command_generation) {
		/* A refused collection start or TDMA off still consumes the request. */
		bool consumed = err == 0 || (err == -EBUSY
			&& (cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
			    || cmd == ESB_PONG_FLAG_DATA_COLLECT_ON || cmd == ESB_PONG_FLAG_TDMA_OFF));
		remote_command_rejected = !consumed;
		if (!consumed) {
			remote_command_receive_time = k_uptime_get();
		} else {
			acked_remote_command = cmd;
			if (cmd == ESB_PONG_FLAG_TEST_MODE_ON) {
				acked_test_rate_tps = executing_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
			} else if (cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
				acked_batch_rate_hz = executing_batch_rate_hz;
#endif
			}
		}
	}
	irq_unlock(key);
}

static uint32_t esb_idle_wait_ms(int64_t pair_retry_at)
{
	unsigned key = irq_lock();
	int64_t now = k_uptime_get();
	int64_t due = now + 5000; /* ESB watchdog: 10 s */
	int64_t command_at = esb_remote_deadline_locked();
	due = MIN(due, command_at);
	if (!radio_user_disabled && esb_conn_state == ESB_ST_PAIRING) {
		due = MIN(due, pair_retry_at);
	}
	if (ping_pending) {
		int64_t expires = ping_send_time + get_ping_interval_ms() - 100 + 1;
		due = MIN(due, expires);
	}
	bool confirm_due = pair_provisional && pair_confirm_deadline <= now;
	if (pair_provisional && !confirm_due) {
		due = MIN(due, pair_confirm_deadline);
	}
#if USER_SHUTDOWN_ENABLED
	if (!radio_user_disabled && esb_conn_state == ESB_ST_SUSPENDED) {
		due = MIN(due, now + 100);
	}
	if (esb_conn_state == ESB_ST_RECOVERING && !shutdown_requested && connection_error_start_time) {
		int64_t timeout = connection_error_start_time + CONFIG_CONNECTION_TIMEOUT_DELAY + 1;
		/* USB, calibration or an active radio can veto an expired timeout. */
		due = MIN(due, timeout > now ? timeout : now + 100);
	}
#endif
#if defined(CONFIG_SOC_SERIES_NRF54L)
	if (clock_status && !IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH) && esb_conn_state != ESB_ST_PAIRING
	    && !connection_get_data_collection()) {
		int64_t stop = last_tx_time + ESB_CLOCK_IDLE_STOP_MS + 1;
		due = MIN(due, stop > now ? stop : now + 100);
	}
#endif
#if defined(CONFIG_CONNECTION_RELAY)
	static bool listening;
	static uint32_t listen_pong;
	uint32_t age = (uint32_t)now - own_pong_time;
	bool wake_relay = false;
	if (!esb_presence_eligible_locked()) {
		listening = false;
	} else if (age < LINK_LISTEN_AFTER_MS) {
		listening = false;
		due = MIN(due, now + LINK_LISTEN_AFTER_MS - age);
	} else if (!listening || listen_pong != own_pong_time) {
		struct link_inputs in = esb_link_inputs_locked((uint32_t)now);
		wake_relay = link_wants_presence(&in);
		listening = wake_relay;
		listen_pong = own_pong_time;
	}
#endif
	irq_unlock(key);
	if (confirm_due) {
		/* The connection owner rolls back provisional pairing. */
		connection_signal_wake();
	}
#if defined(CONFIG_CONNECTION_RELAY)
	if (wake_relay) {
		relay_wake();
	}
#endif
	return due > now ? (uint32_t)(due - now) : 0;
}

static void esb_thread(void)
{
	int64_t pair_retry_at = 0;
#if CONFIG_CONNECTION_OVER_HID
	int64_t start_time = k_uptime_get();
#endif

	/* Register ESB thread with watchdog */
	if (watchdog_register_thread(WDT_CHANNEL_ESB, 0) < 0) {
		LOG_ERR("ESB watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}

	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (!pairing_request && !paired_addr[0]) {
		memcpy(paired_addr, retained->paired_addr, sizeof(paired_addr));
	}
	k_mutex_unlock(&esb_radio_lock);

	if (IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH) && !IS_ENABLED(CONFIG_CLOCK_USE_LFXO)) {
		/* LF_SYNTH must not be selected before the HFXO request succeeds. */
		clocks_request_start_internal(0, true);
	} else {
		/* Do not submit a late boot start after terminal radio-off. */
		k_mutex_lock(&esb_radio_lock, K_FOREVER);
		if (!radio_user_disabled) {
			clocks_request_start(0);
		}
		k_mutex_unlock(&esb_radio_lock);
		if (IS_ENABLED(CONFIG_CLOCK_USE_LFXO)) {
			/* XTAL startup is independent of HFXO readiness. */
			clock_init_external_async();
		}
	}

	while (1) {
#if USER_SHUTDOWN_ENABLED
		if (esb_conn_state == ESB_ST_SUSPENDED) {
			k_mutex_lock(&esb_radio_lock, K_FOREVER);
			if (esb_conn_state == ESB_ST_SUSPENDED && !radio_user_disabled
			    && !get_status(SYS_STATUS_PLUGGED)) {
				esb_conn_state = ESB_ST_PAIRING;
			}
			k_mutex_unlock(&esb_radio_lock);
		}
#endif
		if (!radio_user_disabled && esb_conn_state == ESB_ST_PAIRING
		    && (pairing_request || k_uptime_get() >= pair_retry_at)) {
#if CONFIG_CONNECTION_OVER_HID
			esb_pair(k_uptime_get() - start_time > 750);
#else
			esb_pair(true);
#endif
			pair_retry_at = k_uptime_get() + 100;
#if CONFIG_CONNECTION_OVER_HID
			if (k_uptime_get() <= start_time + 750) {
				pair_retry_at = MIN(pair_retry_at, start_time + 751);
			}
#endif
		}
#if defined(CONFIG_SOC_SERIES_NRF54L)
		/* Stop HFCLK only after a longer idle period without any ESB TX.
		 * Frequent XO/PLL restarts are unreliable on nRF54L (anomaly 20). */
		unsigned key = irq_lock();
		bool clock_ready = clock_status;
		int64_t last_tx_snapshot = last_tx_time;
		irq_unlock(key);
		if (clock_ready && !IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH) && esb_conn_state != ESB_ST_PAIRING
		    && !connection_get_data_collection() && esb_is_idle()
		    && k_uptime_get() - last_tx_snapshot > ESB_CLOCK_IDLE_STOP_MS) {
			clocks_stop();
		}
#endif

		// Check for shutdown timeout if connection errors persist
		if (ping_failures >= TX_ERROR_THRESHOLD && !test_mode_get()) {
#if CONFIG_CONNECTION_OVER_HID
			// only raise error while not potentially communicating by usb
			if (get_status(SYS_STATUS_CONNECTION_ERROR) == false && get_status(SYS_STATUS_USB_CONNECTED) == false && get_status(SYS_STATUS_CALIBRATION_RUNNING) == false)
#else
			if (get_status(SYS_STATUS_CONNECTION_ERROR) == false && get_status(SYS_STATUS_CALIBRATION_RUNNING) == false)
#endif
				set_status(SYS_STATUS_CONNECTION_ERROR, true);
#if USER_SHUTDOWN_ENABLED
			k_mutex_lock(&esb_radio_lock, K_FOREVER);
			esb_timeout_locked(connection_error_start_time, false);
			k_mutex_unlock(&esb_radio_lock);
#endif
		}
		esb_wom_process();
		esb_remote_process();
		esb_ping_timeout(k_uptime_get());

		/* Feed watchdog at end of each loop iteration */
		watchdog_feed(WDT_CHANNEL_ESB);
		uint32_t wait_ms = esb_idle_wait_ms(pair_retry_at);
		k_sem_take(&esb_wake_sem, K_MSEC(wait_ms));
	}
}

#if defined(CONFIG_RELAY_CYCLE_DIAGNOSTICS) || defined(CONFIG_RELAY_LEDGER_TIMING) || defined(CONFIG_RELAY_IRQ_DIAGNOSTICS)
static int relay_cycle_init_once(void) { relay_cycle_init(); return 0; }
SYS_INIT(relay_cycle_init_once, APPLICATION, 0);
#endif
