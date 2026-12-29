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
#ifndef SLIMENRF_ESB
#define SLIMENRF_ESB

#include <esb.h>

/* ---------------------------------------------------------------------------
 * RF channel storage encoding (retained/NVS byte).
 *
 * User-facing channel is 0-100. Stored byte encodes:
 *   0xFF        -> default channel (CONFIG_RADIO_RF_CHANNEL)
 *   0           -> invalid/uninitialized (legacy data) -> default
 *   128         -> channel 0
 *   1..100      -> channel value
 *
 * Keeps 0 unambiguous as "no setting" so upgrading old devices can never
 * accidentally land on channel 0. */
#define ESB_RF_CHANNEL_DEFAULT 0xFF
#define ESB_RF_CHANNEL_ZERO_ENC 128

static inline uint8_t esb_rf_channel_encode(uint8_t channel)
{
	return channel == 0 ? ESB_RF_CHANNEL_ZERO_ENC : channel;
}

static inline uint8_t esb_rf_channel_decode(uint8_t stored)
{
	if (stored == ESB_RF_CHANNEL_ZERO_ENC) {
		return 0; /* channel 0 */
	}
	if (stored == ESB_RF_CHANNEL_DEFAULT || stored == 0 || stored > 100) {
		return ESB_RF_CHANNEL_DEFAULT; /* default (incl. legacy/invalid) */
	}
	return stored;
}
int clocks_start(void);
void clocks_stop(void);
#if CONFIG_CLOCK_USE_LF_SYNTH && !CONFIG_CLOCK_USE_LFXO
/* Single boot handoff to main before switching to synthesized LFCLK. */
bool esb_wait_boot_hfxo(void);
#endif
void esb_on_lfclk_switched(void);
int esb_initialize(bool);
void esb_deinitialize(void);
/* Quiesce TX then re-init PTX (channel/NVS already applied in esb_initialize). */
int esb_reinitialize(void);
/* Channel control holds this boundary across storage and radio reinit. */
int esb_channel_control_begin(void);
void esb_channel_control_end(void);
/* Connection-owner rendezvous service; true reserves this iteration. */
bool esb_channel_search_poll(bool blocked);

void esb_set_addr_discovery(void);
void esb_set_addr_paired(void);

int esb_set_pair(uint64_t addr);

int esb_clear_pair(void);
int esb_user_pair(void);
int esb_user_set_enabled(bool enabled);

void esb_process_ota_rx_queue(void);
int esb_write(uint8_t *data, bool no_ack, size_t data_length);
/* One connection-thread source transaction. Setup and sleeping precede the
 * unchanged fresh-pose wake; capture through TX submission is IRQ guarded. */
struct esb_source_guard { unsigned key; bool active;
#ifdef CONFIG_RELAY_IRQ_DIAGNOSTICS
    uint32_t irq_start, irq_target;
    unsigned irq_length;
#endif
};
bool esb_source_begin(struct esb_source_guard *guard, uint32_t target);
int esb_source_write(struct esb_source_guard *guard, uint8_t *data, size_t length);
void esb_source_end(struct esb_source_guard *guard);
/* Start the clock before guarded admission; -EAGAIN defers with HFXO warm.
 * force_resync bypasses admission for unslotted startup recovery. */
int esb_write_ping(uint8_t *data, bool force_resync);
/* Profile 1: the PING in R0-R1 when control frame named this tracker; -EAGAIN if late. */
int esb_write_maintenance(uint8_t *data);

/* ---- Receiver-presence supervision and peer relay (relay.c) ---- */
#include "link_supervision.h"
struct relay_rx_frame;
enum link_state esb_link_state(void);
bool esb_link_wants_presence(void);
/* Raw RX arbitration: begin succeeds only while ESB is idle, no writer owns
 * the air and no lifecycle path blocks it; end must follow every begin. */
bool esb_raw_rx_begin(void);
void esb_raw_rx_end(void);
/* Success owns a block token, released by resume. Refusal owns none. */
int esb_raw_rx_quiesce(void);
void esb_raw_rx_resume(void);
/* Hold/release one HF clock reference for relay windows. */
int esb_relay_clock(bool hold);
uint8_t esb_get_radio_channel(void);
/* The last own PONG carried a relay trailer (relay-aware receiver). */
bool esb_receiver_relay_aware(void);
bool esb_layout_granted(void);
/* relay only: caller supplies its current network-clock snapshot. */
bool esb_relay_granted_at(uint32_t receiver_ticks);
/* Whether relay control has been lost. */
bool esb_relay_profile_lost(void);
/* Profile-1 activation: move the clock to receiver time; returns the shift. */
int32_t esb_adopt_receiver_time(void);
/* Leaving profile 1: move the clock back to the ACK RX reference; returns
 * the shift. */
int32_t esb_restore_ack_reference(void);
#if defined(CONFIG_CONNECTION_RELAY)
bool esb_relay_control_window(uint32_t start);
uint32_t esb_relay_acquisition_sleep_ms(bool control_received);
#else
static inline bool esb_relay_control_window(uint32_t start)
{
	(void)start;
	return false;
}
static inline uint32_t esb_relay_acquisition_sleep_ms(bool control_received)
{
	(void)control_received;
	return 1U;
}
#endif
bool esb_relay_control_receive(const struct relay_rx_frame *frame);
/* Overheard PONG from a presence window; true for any CRC-valid PONG. */
bool esb_presence_frame(const struct relay_rx_frame *frame, const uint32_t *ping_end);
void esb_print_link_status(void);
/* Relay repair: only in a repair slot granted by the current control frame. */
int esb_write_relay(void);

/**
 * Coherent, read-only status clock snapshot (both output pointers required).
 * Always fills local_ticks with low32 local time in the fixed 32768 Hz domain.
 * network_ticks defaults to local_ticks; true means a paired, error-free
 * connection with valid runtime TDMA config and a fresh accepted time sync.
 * A synchronized network_ticks value of zero is valid. No epoch unwrapping.
 */
bool esb_get_status_clock(uint32_t *local_ticks, uint32_t *network_ticks);

#define PING_INTERVAL_MS 997
// Ping/Pong types for ACK payload validation
#define ESB_PING_TYPE 0xF0
#define ESB_PONG_TYPE 0xF1
/* PING byte 7: low seven bits acknowledge commands; bit 7 requests channel proof. */
#define ESB_PING_FLAG_CHANNEL_CONFIRM 0x80
/* Response only: physical channel, version, two zero reserved bytes at 8..11. */
#define ESB_PONG_FLAG_CHANNEL_CONFIRM 0x37
#define ESB_CHANNEL_CONFIRM_VERSION 1

// Ping/Pong packet sizes
#define ESB_PING_LEN 13 // with CRC-8
#define ESB_PONG_LEN 13 // with CRC-8
#define ESB_SENSOR_DATA_LEN 17
#define ESB_MAX_PAYLOAD_LEN CONFIG_ESB_MAX_PAYLOAD_LENGTH
#define ESB_COMPOSITE_TYPE 0xFE // Composite packet containing multiple sub-packets

// Remote command flags for PONG data[7] (shared with receiver)
#define ESB_PONG_FLAG_NORMAL 0x00
#define ESB_PONG_FLAG_SHUTDOWN 0x01
#define ESB_PONG_FLAG_CALIBRATE 0x02     // Trigger gyro/accel ZRO calibration
#define ESB_PONG_FLAG_CALIBRATE_ACC 0x03 // Trigger 18-orientation accelerometer calibration
#define ESB_PONG_FLAG_MEOW 0x04          // Trigger meow output
#define ESB_PONG_FLAG_SCAN 0x05          // Trigger sensor scan
#define ESB_PONG_FLAG_MAG_CLEAR 0x06     // Clear magnetometer calibration
#define ESB_PONG_FLAG_REBOOT 0x07        // Reboot tracker
#define ESB_PONG_FLAG_CLEAR 0x08         // Clear pairing data
#define ESB_PONG_FLAG_DFU 0x09           // Enter DFU bootloader
#define ESB_PONG_FLAG_SET_CHANNEL 0x0A   // Set RF channel (data[8-11] contains channel value)
#define ESB_PONG_FLAG_CLEAR_CHANNEL 0x0B // Clear RF channel setting (restore default)
#define ESB_PONG_FLAG_SENS_SET 0x0C
#define ESB_PONG_FLAG_SENS_RESET 0x0D
#define ESB_PONG_FLAG_RESET_ZRO 0x0E
#define ESB_PONG_FLAG_RESET_ACC 0x0F
#define ESB_PONG_FLAG_RESET_BAT 0x10
#define ESB_PONG_FLAG_PING 0x11
#define ESB_PONG_FLAG_RESET_TCAL 0x12
#define ESB_PONG_FLAG_TCAL_AUTO_ON 0x13  // Enable T-Cal auto-calibration
#define ESB_PONG_FLAG_TCAL_AUTO_OFF 0x14 // Disable T-Cal auto-calibration
#define ESB_PONG_FLAG_FUSION_RESET 0x15  // Reset fusion (invalidate quaternion)
#define ESB_PONG_FLAG_TCAL_BOOT_ON 0x16  // Enable T-Cal boot calibration
#define ESB_PONG_FLAG_TCAL_BOOT_OFF 0x17 // Disable T-Cal boot calibration
#define ESB_PONG_FLAG_MAG_CAL 0x18       // Trigger magnetometer calibration
#define ESB_PONG_FLAG_MAG_ON 0x19        // Enable magnetometer
#define ESB_PONG_FLAG_MAG_OFF 0x1A       // Disable magnetometer
#define ESB_PONG_FLAG_TCAL_ON 0x1B       // Enable T-Cal (temperature calibration)
#define ESB_PONG_FLAG_TCAL_OFF 0x1C      // Disable T-Cal (temperature calibration)
#define ESB_PONG_FLAG_TDMA_ON 0x1D       // Enable TDMA scheduling
#define ESB_PONG_FLAG_TDMA_OFF 0x1E      // Disable TDMA scheduling
#define ESB_PONG_FLAG_TEST_MODE_ON 0x1F  // Enable battery drain test mode
#define ESB_PONG_FLAG_TEST_MODE_OFF 0x20 // Disable battery drain test mode
#define ESB_PONG_FLAG_DFU_OTA 0x21       // Enter OTA DFU bootloader
#define ESB_PONG_FLAG_DATA_COLLECT_ON 0x22  // Start raw data collection
#define ESB_PONG_FLAG_DATA_COLLECT_OFF 0x23 // Stop raw data collection
#define ESB_PONG_FLAG_SENS_AUTO 0x24        // Auto-calibrate gyro sensitivity
#define ESB_PONG_FLAG_MAG_AUTO_ON 0x25      // Enable online magnetometer calibration
#define ESB_PONG_FLAG_MAG_AUTO_OFF 0x26     // Disable online magnetometer calibration
#define ESB_PONG_FLAG_TCAL_HEATED_START 0x27 // Request heated T-Cal with the configured default target
#define ESB_WOM_TIMEOUT_CLEAR 0xffff
#define ESB_WOM_ENTER 0xfffe
#define ESB_PONG_FLAG_WOM_CONTROL 0x28 // BE16 operation (0=query, 0xffff=clear, 0xfffe=enter), BE16 token
#define ESB_PING_FLAG_WOM_RESULT 0x29 // Response only: minutes, 0=cleared, 0xfffe=entry accepted; matching token
#define ESB_PING_FLAG_WOM_ERROR 0x2A // Response only: positive errno, matching token
#define ESB_PONG_FLAG_OTA_QUERY_INFO 0x30   // Request firmware info for ESB OTA
#define ESB_PONG_FLAG_OTA_ABORT 0x31        // Abort ESB OTA update
#define ESB_PONG_FLAG_OTA_SUPPRESS 0x32     // Suppress tracker during OTA (reduce poll rate)
#define ESB_PONG_FLAG_OTA_UNSUPPRESS 0x33   // Resume normal poll rate after OTA
#define ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON 0x34  // Start batch raw data collection (data[8] = target Hz, 0 = accel ODR)
#define ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF 0x35 // Stop batch raw data collection
#define ESB_PONG_FLAG_DATA_COLLECT_METADATA 0x36 // Request metadata/calibration mask/chunk; token bytes 10-11

// Raw data collection packet types
// DEPRECATED on tracker: ESB_RAW_IMU/MAG unused; live TX is ESB_RAW_IMU_QUAT_TYPE.
// Kept for wire-format docs / receiver + analyzer compatibility.
#define ESB_RAW_IMU_TYPE    0x10  // DEPRECATED: legacy raw IMU (float)
#define ESB_RAW_MAG_TYPE    0x11  // DEPRECATED: reserved raw mag
// Metadata (ODR, range, sensor IDs): captured once per collection session,
// sent at session start, and replayed on explicit requests.
#define ESB_RAW_META_TYPE   0x12
#define ESB_RAW_IMU_QUAT_TYPE 0x13  // Raw IMU with gyrQuat (packet-loss resistant)
#define ESB_RAW_CAL_TYPE    0x14  // Extended calibration metadata (sub-typed)

// ACK payload marker for raw-data ARQ retransmit requests (receiver → tracker)
#define RAW_ARQ_MARKER 0xAA

// ESB_RAW_CAL_TYPE sub-types (byte[2])
#define RAW_CAL_SUB_ACCEL   0x01  // Accel calibration: accBAinv[4][3] (48 bytes)
#define RAW_CAL_SUB_MAG     0x02  // Mag calibration: magBAinv[4][3] (48 bytes)
#define RAW_CAL_SUB_GYRO    0x03  // Gyro cal: gyroBias[3] + gyroSensScale[3] (24 bytes)
#define RAW_CAL_SUB_TCAL    0x04  // T-Cal state: enabled, count, temp range, correction offset
#define RAW_CAL_SUB_TCAL_POINTS 0x05  // T-Cal raw points (chunked, 2 per packet)

// ESB OTA packet types (used during firmware update over ESB)
#define ESB_OTA_DATA_TYPE       0x20  // OTA firmware data (receiver → tracker)
#define ESB_OTA_STATUS_TYPE     0x21  // OTA status report (tracker → receiver)
#define ESB_OTA_FW_INFO_TYPE    0x22  // Firmware info report (tracker → receiver)
#define ESB_OTA_BEGIN_TYPE      0x23  // Begin OTA session (receiver → tracker)
#define ESB_OTA_VERIFY_TYPE     0x24  // Request CRC verification (receiver → tracker)
#define ESB_OTA_ACTIVATE_TYPE   0x25  // Activate new firmware (receiver → tracker)
#define ESB_OTA_DATA_CRC32_TYPE 0x26  // OTA firmware data + LE32 CRC32 (receiver → tracker)

bool esb_ready(void);
struct led_connection_facts;
void esb_led_connection_facts(struct led_connection_facts *facts);

// Get remote command flag to echo back in PING
void esb_get_ping_request_data(uint8_t out[4]);
uint8_t esb_get_ping_ack_flag(void);

// Additional delay applied to the base ping interval after repeated failures.
uint32_t esb_get_ping_backoff_ms(void);

/* Receiver time is a wrapping 32768 Hz wire timestamp, including zero.
 * Availability and the local sample used for bounded waits are explicit. */
struct esb_network_clock {
	uint64_t local_kernel_ticks;
	uint32_t receiver_ticks;
	int32_t sync_age_ms;
};
bool esb_get_network_clock(struct esb_network_clock *clock);

// Get time since last successful PONG sync in milliseconds (-1 if never synced)
int64_t esb_get_sync_age_ms(void);

// Helper: log esb_write call frequency
void esb_write_rate_tick(void);

#endif
