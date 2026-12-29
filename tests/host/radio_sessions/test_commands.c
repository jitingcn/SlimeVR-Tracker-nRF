#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <setjmp.h>
#include <math.h>
#include <stdarg.h>
#include "connection/tracker_event_protocol.h"
#include "../harness/include/atomic.h"
static unsigned warning_count, rejected_events, event_notifications;
static uint8_t rejected_kind, rejected_reason;
static char last_warning[256];
static void host_warning(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(last_warning, sizeof(last_warning), format, args);
    va_end(args);
    warning_count++;
}
static void cal_event_reject(uint8_t kind, uint8_t reason)
{
    rejected_events++;
    rejected_kind = kind;
    rejected_reason = reason;
}
static void tracker_events_notify(void) { event_notifications++; }
#include "../led_feedback_stub.h"
#ifndef CONFIG_SENSOR_TCAL_HEATED
#define CONFIG_SENSOR_TCAL_HEATED 0
#endif
#define CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C 44
#define CONFIG_CONNECTION_TDMA 1
#ifndef CONFIG_CONNECTION_OVER_HID
#define CONFIG_CONNECTION_OVER_HID 0
#endif
#define IS_ENABLED(option) 0
#define USER_SHUTDOWN_ENABLED 0
#define ESB_ST_PAIRING 0
#define ESB_ST_RECOVERING 2
#define SYS_STATUS_CONNECTION_ERROR 1
#define SYS_STATUS_CALIBRATION_RUNNING 2
#define SYS_STATUS_USB_CONNECTED 4
#define TX_ERROR_THRESHOLD 10
#define WDT_CHANNEL_ESB 1
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define LOG_DBG(...) ((void)0)
static void host_info(const char *format, ...) {}
#define LOG_INF(...) host_info(__VA_ARGS__)
#define LOG_WRN(...) host_warning(__VA_ARGS__)
#define LOG_ERR(...) ((void)0)
static uint8_t received_remote_command, acked_remote_command;
static uint32_t received_test_rate_tps;
static uint16_t acked_test_rate_tps;
static uint8_t received_batch_rate_hz, acked_batch_rate_hz;
static uint8_t received_metadata_mask, received_metadata_chunk, received_sens_auto_axis;
static uint16_t received_metadata_token, received_sens_auto_revolutions;
static bool metadata_echo_pending;
static uint32_t received_channel_value, applied_channel;
static unsigned channel_calls;
static int channel_control_set(int channel) { applied_channel = channel; ++channel_calls; return 0; }
static int16_t received_sens_cdeg[3];
static struct esb_payload { uint8_t data[13], length; } rx_payload = {.length = 13};
static uint16_t sys_get_be16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
static uint32_t sys_get_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static unsigned metadata_requests;
static uint8_t metadata_mask, metadata_chunk;
static uint16_t metadata_token;
static void connection_request_raw_metadata(uint8_t mask, uint8_t chunk, uint16_t token)
{
    metadata_requests++;
    metadata_mask = mask;
    metadata_chunk = chunk;
    metadata_token = token;
}
static unsigned irq_depth;
static void (*on_lock)(void), (*on_unlock)(void);
static inline unsigned irq_lock(void) {
    if (!irq_depth && on_lock) on_lock();
    return irq_depth++;
}
static inline void irq_unlock(unsigned key) {
    assert(irq_depth == key + 1);
    irq_depth = key;
    if (!key && on_unlock) on_unlock();
}
static unsigned battery_reset_calls;
static int battery_reset_result;
static int sys_reset_battery_tracker(void)
{
    assert(!irq_depth);
    battery_reset_calls++;
    return battery_reset_result;
}
static void receive_control(uint8_t flag);
static void receive_stop(void);
static bool inject_stop, replaced_shutdown, batch_active = true;
static int64_t remote_command_receive_time = 1, now_ms = 1000;
static uint8_t paired_addr[8];
static struct { uint8_t paired_addr[8]; } retained_state, *const retained = &retained_state;
static int esb_conn_state = 1;
static uint32_t ping_failures, ping_success_streak;
static bool ping_pending, ping_channel_confirm_sent;
static bool channel_wait_normal, channel_search;
static atomic_t channel_redirect_pending, channel_found, channel_heard;
static bool channel_confirmed = true, channel_legacy_peer;
static unsigned fw_info_requests, abort_requests;
static void esb_ota_handle_query_info(void) { ++fw_info_requests; }
static void esb_ota_request_abort(void) { ++abort_requests; }
static bool radio_user_disabled;
static uint32_t pairing_request;
#define K_FOREVER 0
static int esb_radio_lock;
static void k_mutex_lock(int *lock, int timeout) {
    (void)timeout; ++*lock;
}
static void k_mutex_unlock(int *lock) {
    assert(*lock > 0); --*lock;
}
static int64_t ping_send_time, connection_error_start_time;
static unsigned feeds, registrations, shutdown_calls, test_mode_changes;
static unsigned stop_after = 120, reject_count;
static int batch_result;
static jmp_buf thread_stop;
static int64_t k_uptime_get(void) { return now_ms; }
static int watchdog_register_thread(int channel, int timeout) { registrations++; return 0; }
#define SYS_REBOOT_COLD 0
static void sys_reboot(int reason) { assert(!"unexpected watchdog reboot"); }
static void watchdog_feed(int channel)
{
    assert(channel == WDT_CHANNEL_ESB);
    feeds++;
    if (shutdown_calls <= reject_count) assert(acked_remote_command != 1);
    if (replaced_shutdown) assert(acked_remote_command != 1);
}
static void k_msleep(int ms)
{
    now_ms += ms;
    if (ms == 1500 && inject_stop && shutdown_calls == 1) {
        inject_stop = false;
        receive_stop();
        replaced_shutdown = true;
    }
    if (feeds >= stop_after) longjmp(thread_stop, 1);
}
static int clocks_start(void) { assert(esb_radio_lock && !radio_user_disabled); return 0; }
static unsigned pair_attempts;
static int64_t first_attempt;
static void esb_pair(bool allow_automatic_pair)
{
    if (!pair_attempts++) {
        first_attempt = now_ms;
        return;
    }
    assert(now_ms - first_attempt == 100);
    esb_conn_state = 1;
}
static bool test_mode_get(void) { return false; }
static int get_status(int status) { return 0; }
static void set_status(int status, bool value) {}
static int get_ping_interval_ms(void) { return 997; }
int sys_command_shutdown(void);
static int connection_set_data_collection_batch(bool enabled, uint16_t rate)
{
#ifdef HOST_CAPABILITY_MATRIX
    batch_calls++;
    last_batch_enabled = enabled;
    last_batch_rate = rate;
#endif
    if (!enabled) { batch_active = false; return 0; }
    return batch_result;
}
static int tdma_command_result;
static bool tdma_command_on;
static int tdma_user_set_enabled(bool enabled)
{
    tdma_command_on = enabled;
    return tdma_command_result;
}
static unsigned char private_profile;
static unsigned char tdma_profile_get(void) { return private_profile; }
static bool private_staged;
static bool tdma_profile_staged(void) { return private_staged; }
static bool ota_suppressed;
static void connection_set_ota_suppressed(bool enable) { ota_suppressed = enable; }
#if CONFIG_CONNECTION_RAW_COLLECTION
static unsigned raw_stop_calls;
static void connection_stop_raw_collection(void)
{
    raw_stop_calls++;
#ifdef HOST_CAPABILITY_MATRIX
    if (raw_enabled) connection_set_data_collection(false);
    if (last_batch_enabled) connection_set_data_collection_batch(false, 0);
#else
    batch_active = false;
#endif
}
#endif
#ifndef HOST_CAPABILITY_MATRIX
static unsigned data_collect_calls;
static int data_collect_result;
static int connection_set_data_collection(bool enable) { (void)enable; data_collect_calls++; return data_collect_result; }
#endif
static void reboot_counter_write(int count) {}
static bool sys_exit_feedback_allowed(bool reboot) { (void)reboot; return false; }
static int sys_request_system_off(void)
{
    shutdown_calls++;
    return shutdown_calls <= reject_count ? -EBUSY : 0;
}
static unsigned heated_calls;
static int heated_result;
#if CONFIG_SENSOR_TCAL_HEATED
static int sensor_tcal_heated_start(float target)
{
    assert(isfinite(target) && target == CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
    heated_calls++;
    return heated_result;
}
#endif
static uint16_t wom_minutes = 10;
static uint16_t wom_default_minutes = 10, wom_last_set_minutes;
static unsigned wom_writes, wom_queries;
static int wom_set_error;
static bool inject_wom_request, reset_during_wom;
static bool in_wom_rx;
static unsigned wom_enter_calls;
static int wom_enter_error;
static int sys_request_WOM_now(void)
{
    assert(!in_wom_rx && irq_depth == 0);
    ++wom_enter_calls;
    return wom_enter_error;
}
static uint16_t target_tps = 250;
static uint16_t test_mode_get_target_tps(void) { return target_tps; }
static void test_mode_set_target_tps(uint16_t tps) { assert(!irq_depth); target_tps = tps; }
static void test_mode_user_set(bool enable) { ++test_mode_changes; }
static uint16_t test_mode_effective_tps(void) { return target_tps; }
static uint16_t tdma_frame_ticks_get(void) { return 32; }
static float applied_sensitivity[3];
static int sensor_calibration_set_sensitivity(const float degrees[3])
{
    assert(!irq_depth);
    memcpy(applied_sensitivity, degrees, sizeof(applied_sensitivity));
    return 0;
}
static uint16_t connection_get_data_collection_batch_rate(void) { return 100; }
static void esb_wom_receive(uint16_t minutes, uint16_t token);
static void esb_wom_reset(void);
static void esb_clear_time_sync_state(void) {}
static void esb_presence_reset(void) {}
static void connection_request_ping_resync(void) {}
static uint16_t wom_timeout_get_minutes(void) { ++wom_queries; return wom_minutes; }
static int wom_timeout_set_minutes(uint16_t minutes)
{
    ++wom_writes;
    wom_last_set_minutes = minutes;
    if (inject_wom_request) {
        inject_wom_request = false;
        esb_wom_receive(30, 101);
    }
    if (reset_during_wom) {
        reset_during_wom = false;
        esb_wom_reset();
    }
    if (wom_set_error) return wom_set_error;
    wom_minutes = minutes ? minutes : wom_default_minutes;
    return 0;
}
#define HOST_ESB_OWNER
#include "relay_off.h"
#define K_MSEC(ms) (ms)
static bool esb_wake_sem;
static bool pair_provisional;
static int64_t pair_confirm_deadline;
static void k_sem_give(bool *sem) { *sem = true; }
static void k_sem_take(bool *sem, unsigned ms)
{
    assert(!irq_depth && ms < 10000);
    if (*sem) ms = 0;
    *sem = false;
    k_msleep(ms);
}
#ifndef HOST_CAPABILITY_MATRIX
#define CONFIG_SENSOR_USE_SENS_CALIBRATION 1
#define CONFIG_SOC_SERIES_NRF54L 1
#define CONFIG_CONNECTION_RELAY 1
static uint8_t sens_axis;
static uint16_t sens_revolutions;
static unsigned sens_calls;
static int sensor_request_calibration_sens(uint8_t axis, uint16_t revolutions)
{
    assert(!irq_depth);
    ++sens_calls;
    sens_axis = axis;
    sens_revolutions = revolutions;
    return 0;
}
static bool clock_status, busy, esb_initialized;
static int64_t last_tx_time;
static bool esb_is_idle(void) { return !busy; }
static bool connection_get_data_collection(void) { return false; }
static void clocks_stop(void) { assert(!irq_depth && !busy); clock_status = false; }
static unsigned relay_wakes;
#define relay_wake() (++relay_wakes)
static uint32_t own_pong_time;
static unsigned connection_wakes;
static void connection_signal_wake(void) { ++connection_wakes; }
static struct link_inputs host_link_inputs(uint32_t now)
{
    return (struct link_inputs){.own_pong_age_ms = now - own_pong_time,
                                .heard_age_ms = LINK_AGE_NEVER, .relayed_age_ms = LINK_AGE_NEVER};
}
#define esb_link_inputs_locked host_link_inputs
#endif
#include "commands.inc"

static void run_shutdown(unsigned rejected)
{
    feeds = registrations = shutdown_calls = 0;
    reject_count = rejected;
    receive_control(ESB_PONG_FLAG_NORMAL);
    uint32_t before = led_test_identity;
    receive_control(ESB_PONG_FLAG_SHUTDOWN);
    assert(led_test_identity == before);
    now_ms += 100;
    int64_t start = now_ms;
    if (setjmp(thread_stop) == 0) {
        esb_thread();
        assert(!"ESB thread exited before physical power termination");
    }
    assert(registrations == 1 && feeds == stop_after);
    assert(shutdown_calls == rejected + 1);
    assert(shutdown_feedback_generation == remote_command_generation);
    assert(led_test_identity == before + 3);
    assert(acked_remote_command == ESB_PONG_FLAG_SHUTDOWN);
    assert(now_ms - start > 10000);
}

static void run_heated_request(int result)
{
    receive_control(ESB_PONG_FLAG_NORMAL);
    heated_calls = 0;
    heated_result = result;
    receive_control(ESB_PONG_FLAG_TCAL_HEATED_START);
    now_ms += 100;
    feeds = 0;
    stop_after = 3;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_TCAL_HEATED_START);
    assert(heated_calls == (CONFIG_SENSOR_TCAL_HEATED ? 1U : 0U));
    /* Busy/OTA refusal must not become a delayed start after conditions clear,
     * even if the receiver repeats its PONG before observing the echo. */
    heated_result = 0;
    receive_control(ESB_PONG_FLAG_TCAL_HEATED_START);
    now_ms += 100;
    feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(heated_calls == (CONFIG_SENSOR_TCAL_HEATED ? 1U : 0U));
    assert(acked_remote_command == ESB_PONG_FLAG_TCAL_HEATED_START);
}
static void request_wom(uint16_t minutes, uint16_t token)
{
    rx_payload.data[8] = minutes >> 8;
    rx_payload.data[9] = minutes;
    rx_payload.data[10] = token >> 8;
    rx_payload.data[11] = token;
    in_wom_rx = true;
    receive_control(ESB_PONG_FLAG_WOM_CONTROL);
    in_wom_rx = false;
}

static void run_wom_owner(void)
{
    now_ms += 100;
    feeds = 0;
    stop_after = 3;
    if (setjmp(thread_stop) == 0) esb_thread();
}

static void expect_wom(uint8_t flag, uint16_t result, uint16_t token)
{
    uint8_t data[4];
    assert(esb_get_ping_ack_flag() == flag);
    esb_get_ping_request_data(data);
    assert(sys_get_be16(data) == result && sys_get_be16(data + 2) == token);
}

static void test_wom_transactions(void)
{
    channel_confirmed = true;
    channel_legacy_peer = channel_wait_normal = channel_search = false;
    receive_control(ESB_PONG_FLAG_NORMAL);
    esb_wom_reset();
    request_wom(20, 1);
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL && !wom_writes);
    run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 1);
    assert(wom_writes == 1);
    request_wom(20, 1); run_wom_owner();
    assert(wom_writes == 1);
    /* An unrelated NORMAL before admission cannot consume the outcome. */
    receive_control(ESB_PONG_FLAG_NORMAL);
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 1);
    wom_command.sent_flag = ESB_PING_FLAG_WOM_RESULT;
    wom_command.sent_token = 1;
    channel_wait_normal = true;
    receive_control(ESB_PONG_FLAG_NORMAL);
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 1);
    channel_wait_normal = false;
    receive_control(ESB_PONG_FLAG_NORMAL);
    assert(!wom_command.response_pending && !wom_command.cached);
    request_wom(20, 2); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 2);
    assert(wom_writes == 2); /* New token, same value is fresh. */

    request_wom(0, 3); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 3);
    unsigned queries = wom_queries;
    wom_minutes = 25; /* Local mutation invalidates a stale successful answer. */
    request_wom(0, 3); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 25, 3);
    assert(wom_queries == queries + 2);
    request_wom(0, 4); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 25, 4);
    assert(wom_queries == queries + 3);
    wom_set_error = -EIO;
    request_wom(40, 5); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EIO, 5);
    assert(wom_minutes == 25 && wom_writes == 3);
    wom_set_error = 0;
    request_wom(40, 5); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EIO, 5);
    assert(wom_writes == 3); /* Failure is terminal for this token too. */
    request_wom(35792, 6); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EINVAL, 6);
    request_wom(15, 0); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EINVAL, 0);
    assert(wom_writes == 3);
    wom_minutes = 0;
    request_wom(0, 7); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, ENOTSUP, 7);

    request_wom(35791, 8);
    channel_confirmed = false;
    run_wom_owner();
    assert(wom_writes == 3 && esb_get_ping_ack_flag() == ESB_PING_FLAG_CHANNEL_CONFIRM);
    channel_confirmed = true;
    atomic_set(&channel_redirect_pending, true);
    run_wom_owner();
    assert(wom_writes == 3);
    atomic_set(&channel_redirect_pending, false);
    run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 35791, 8);
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_METADATA);
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_DATA_COLLECT_METADATA);
    metadata_echo_pending = false;
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 35791, 8);
    receive_control(ESB_PONG_FLAG_OTA_QUERY_INFO);
    run_wom_owner();
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_OTA_QUERY_INFO);
    receive_control(ESB_PONG_FLAG_NORMAL);

    /* RX during blocking persistence must not publish the old token as new. */
    request_wom(22, 100);
    inject_wom_request = true;
    esb_wom_process();
    assert(wom_minutes == 22 && !wom_command.response_pending);
    assert(wom_command.requested && wom_command.token == 101);
    esb_wom_process();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 30, 101);
    /* Flag/payload split across a newer request is repaired before CRC. */
    uint8_t ping[13] = {[7] = ESB_PING_FLAG_WOM_RESULT};
    request_wom(31, 102);
    esb_wom_prepare_ping(ping);
    assert(ping[7] == ESB_PONG_FLAG_NORMAL && sys_get_be32(&ping[8]) == 0);
    esb_wom_process();
    ping[7] = ESB_PING_FLAG_WOM_ERROR;
    esb_wom_prepare_ping(ping);
    assert(ping[7] == ESB_PING_FLAG_WOM_RESULT);
    assert(sys_get_be16(&ping[8]) == 31 && sys_get_be16(&ping[10]) == 102);
    request_wom(32, 103);
    reset_during_wom = true;
    esb_wom_process();
    assert(!wom_command.cached && !wom_command.requested && !wom_command.response_pending);
    /* Completed token1 may be reused after a fast receiver reboot: NORMAL
     * consumption must already have retired the old transaction cache. */
    wom_minutes = 10;
    request_wom(0, 1); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 10, 1);
    wom_minutes = 20;
    ping[7] = ESB_PING_FLAG_WOM_RESULT;
    esb_wom_prepare_ping(ping);
    assert(ping[7] == ESB_PING_FLAG_WOM_RESULT);
    assert(sys_get_be16(&ping[8]) == 10); /* Completed snapshot, drained first. */
    assert(!wom_command.requested);
    wom_command.sent_flag = ESB_PING_FLAG_WOM_RESULT;
    wom_command.sent_token = 1;
    receive_control(ESB_PONG_FLAG_NORMAL);
    assert(!wom_command.cached);
    request_wom(0, 1); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 1);
    /* A detected restart retires even an unconsumed/error response. */
    g_last_rx_raw_ticks = 123456;
    channel_wait_normal = false; atomic_set(&channel_found, true);
    channel_confirmed = true; channel_legacy_peer = true;
    memcpy(&rx_payload.data[3], (uint8_t[]){0, 0, 4, 210}, 4);
    assert(host_receiver_restart() == 1);
    assert(strcmp(last_warning, "Receiver clock restart detected old=123456 new=1234 count=1") == 0);
    assert(channel_wait_normal && !atomic_get(&channel_found) && !channel_confirmed && !channel_legacy_peer);
    channel_wait_normal = false; channel_confirmed = true;
    assert(!wom_command.cached && !wom_command.response_pending);
    wom_minutes = 30;
    request_wom(0, 1); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 30, 1);
    /* Pending same-token sets cannot report an old success after local change. */
    request_wom(20, 2); run_wom_owner();
    unsigned writes = wom_writes;
    wom_minutes = 40;
    request_wom(20, 2); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 20, 2);
    assert(wom_minutes == 20 && wom_writes == writes + 1);
    /* CLEAR is an action, not a zero-minute setting or cached readback. */
    writes = wom_writes;
    queries = wom_queries;
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 200);
    assert(wom_writes == writes && !wom_command.response_pending);
    run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 200);
    assert(wom_last_set_minutes == 0 && wom_minutes == wom_default_minutes);
    assert(wom_writes == writes + 1 && wom_queries == queries);
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 200); run_wom_owner();
    assert(wom_writes == writes + 1 && wom_queries == queries);
    wom_minutes = 27; /* Local changes must not cause the same clear to rerun. */
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 200); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 200);
    assert(wom_minutes == 27 && wom_writes == writes + 1);
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 201); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 201);
    assert(wom_minutes == wom_default_minutes && wom_writes == writes + 2);
    /* The old zero operation still queries without calling persistence. */
    request_wom(0, 202); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, wom_default_minutes, 202);
    assert(wom_writes == writes + 2);
    wom_minutes = 28;
    wom_set_error = -EIO;
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 203); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EIO, 203);
    assert(wom_minutes == 28 && wom_writes == writes + 3);
    wom_set_error = 0;
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 203); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EIO, 203);
    assert(wom_writes == writes + 3);
    /* An exact compiled default need not have an integer-minute readback. */
    wom_default_minutes = 0;
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 204); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 204);
    assert(wom_minutes == 0 && wom_writes == writes + 4);
    request_wom(0, 205); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, ENOTSUP, 205);
    assert(wom_writes == writes + 4);
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 0); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EINVAL, 0);
    assert(wom_writes == writes + 4);
    /* Consumed CLEAR may be performed anew even if a fresh epoch reuses it. */
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 206); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 206);
    wom_command.sent_flag = ESB_PING_FLAG_WOM_RESULT;
    wom_command.sent_token = 206;
    receive_control(ESB_PONG_FLAG_NORMAL);
    assert(!wom_command.cached && !wom_command.response_pending);
    wom_minutes = 29;
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 206); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 206);
    assert(wom_minutes == 0 && wom_writes == writes + 6);
    puts("commands: WOM tokens, cached failures, query, proof holds and persistence snapshots");
}

static void test_wom_enter(void)
{
    receive_control(ESB_PONG_FLAG_NORMAL);
    esb_wom_reset();
    unsigned writes = wom_writes, queries = wom_queries;
    wom_minutes = 0; /* Unsupported minute readback does not veto entry. */
    request_wom(ESB_WOM_ENTER, 300);
    assert(wom_enter_calls == 0 && !wom_command.response_pending);
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL);
    request_wom(ESB_WOM_ENTER, 300); /* Duplicate in RX is still deferred. */
    channel_confirmed = false;
    run_wom_owner();
    assert(wom_enter_calls == 0);
    channel_confirmed = true;
    atomic_set(&channel_redirect_pending, true);
    run_wom_owner();
    assert(wom_enter_calls == 0 && !wom_command.response_pending);
    atomic_set(&channel_redirect_pending, false);
    run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, ESB_WOM_ENTER, 300);
    assert(wom_enter_calls == 1 && wom_minutes == 0);
    request_wom(ESB_WOM_ENTER, 300); run_wom_owner();
    wom_minutes = 37;
    request_wom(ESB_WOM_ENTER, 300); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, ESB_WOM_ENTER, 300);
    assert(wom_enter_calls == 1 && wom_writes == writes && wom_queries == queries);
    receive_control(ESB_PONG_FLAG_NORMAL); /* No sent witness: cache survives. */
    request_wom(ESB_WOM_ENTER, 300); run_wom_owner();
    assert(wom_enter_calls == 1);
    wom_command.sent_flag = ESB_PING_FLAG_WOM_RESULT;
    wom_command.sent_token = 300;
    receive_control(ESB_PONG_FLAG_NORMAL);
    assert(!wom_command.cached);
    request_wom(ESB_WOM_ENTER, 300); run_wom_owner();
    assert(wom_enter_calls == 2); /* New epoch permits fresh core admission. */

    const int errors[] = {-EBUSY, -ENOTSUP, -EIO};
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        uint16_t token = 301 + i;
        unsigned calls = wom_enter_calls;
        wom_enter_error = errors[i];
        request_wom(ESB_WOM_ENTER, token);
        assert(wom_enter_calls == calls && !wom_command.response_pending);
        assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL);
        run_wom_owner();
        expect_wom(ESB_PING_FLAG_WOM_ERROR, -errors[i], token);
        assert(wom_enter_calls == calls + 1);
        wom_enter_error = 0;
        request_wom(ESB_WOM_ENTER, token); run_wom_owner();
        expect_wom(ESB_PING_FLAG_WOM_ERROR, -errors[i], token);
        assert(wom_enter_calls == calls + 1); /* No late retry after veto clears. */
    }
    unsigned calls = wom_enter_calls;
    request_wom(ESB_WOM_ENTER, 0); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_ERROR, EINVAL, 0);
    assert(wom_enter_calls == calls && wom_writes == writes && wom_queries == queries);
    request_wom(ESB_WOM_ENTER, 304); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, ESB_WOM_ENTER, 304);
    assert(wom_enter_calls == calls + 1 && wom_minutes == 37);
    request_wom(0, 305); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 37, 305);
    request_wom(ESB_WOM_TIMEOUT_CLEAR, 306); run_wom_owner();
    expect_wom(ESB_PING_FLAG_WOM_RESULT, 0, 306);
    assert(wom_writes == writes + 1 && wom_enter_calls == calls + 1);
    puts("commands: deferred WOM entry admission, terminal errors and action-only duplicate cache");
}


#ifndef HOST_CAPABILITY_MATRIX
static void replace_command(void)
{
    assert(!irq_depth);
    on_lock = on_unlock = NULL;
    received_sens_auto_axis = 2;
    received_sens_auto_revolutions = 7;
    remote_command_receive_time = now_ms;
    ++remote_command_generation;
}

static void test_owner_deadlines(void)
{
    unsigned idle = esb_idle_wait_ms(0);
    assert(idle > 1100 && idle < 10000);
    esb_conn_state = ESB_ST_PAIRING;
    esb_signal_wake();
    stop_after = 3;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(pair_attempts == 2 && esb_conn_state != ESB_ST_PAIRING);
    pair_provisional = true;
    pair_confirm_deadline = now_ms + 17;
    assert(esb_idle_wait_ms(0) == 17 && !connection_wakes);
    now_ms += 17;
    assert(esb_idle_wait_ms(0) == idle && connection_wakes == 1);
    pair_provisional = false;

    ping_pending = true;
    ping_send_time = now_ms;
    assert(esb_idle_wait_ms(0) == 898);
    now_ms += 897;
    esb_ping_timeout(now_ms);
    assert(ping_pending && esb_idle_wait_ms(0) == 1);
    esb_ping_timeout(++now_ms);
    assert(!ping_pending && ping_failures == 1);
    ping_failures = 0;

    unsigned key = irq_lock();
    clock_status = true;
    esb_clock_started_locked();
    irq_unlock(key);
    assert(esb_idle_wait_ms(0) == 3001);
    now_ms += 3001;
    busy = true;
    feeds = 0;
    stop_after = 1;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(clock_status && esb_idle_wait_ms(0) > 0);
    busy = false;
    feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(!clock_status);

    esb_initialized = true;
    now_ms = UINT32_MAX - 400;
    own_pong_time = now_ms;
    assert(esb_idle_wait_ms(0) == 1100 && !relay_wakes);
    now_ms += 1099;
    assert(esb_idle_wait_ms(0) == 1 && !relay_wakes);
    ++now_ms;
    assert(esb_idle_wait_ms(0) == idle && relay_wakes == 1);
    assert(esb_idle_wait_ms(0) == idle && relay_wakes == 1);
    channel_wait_normal = true;
    assert(esb_idle_wait_ms(0) == idle && relay_wakes == 1);
    channel_wait_normal = false;
    assert(esb_idle_wait_ms(0) == idle && relay_wakes == 2);
    esb_initialized = false;

    receive_control(ESB_PONG_FLAG_SENS_AUTO);
    remote_command_receive_time = 0;
    esb_remote_process();
    assert(!sens_calls && esb_idle_wait_ms(0) == idle);
    remote_command_receive_time = now_ms;
    received_sens_auto_axis = 1;
    received_sens_auto_revolutions = 4;
    assert(esb_idle_wait_ms(0) == 100);
    now_ms += 100;
    atomic_set(&channel_redirect_pending, 1);
    assert(esb_idle_wait_ms(0) == idle);
    esb_remote_process();
    assert(!sens_calls);
    atomic_set(&channel_redirect_pending, 0);
    on_lock = replace_command;
    esb_remote_process();
    assert(!sens_calls && esb_idle_wait_ms(0) == 100);
    now_ms += 100;
    received_sens_auto_axis = 1;
    received_sens_auto_revolutions = 4;
    on_unlock = replace_command;
    esb_remote_process();
    assert(sens_calls == 1 && sens_axis == 1 && sens_revolutions == 4);
    assert(acked_remote_command == ESB_PONG_FLAG_NORMAL);
    now_ms += 100;
    esb_remote_process();
    assert(sens_calls == 2 && sens_axis == 2 && sens_revolutions == 7);
    assert(acked_remote_command == ESB_PONG_FLAG_SENS_AUTO);
    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_OTA_QUERY_INFO);
    assert(esb_idle_wait_ms(0) == 0);
    esb_remote_process();
    assert(fw_info_requests == 1 && esb_idle_wait_ms(0) == idle);
    receive_control(ESB_PONG_FLAG_NORMAL);
    fw_info_requests = 0;
    stop_after = 120;
}
#endif

int main(void)
{
#ifndef HOST_CAPABILITY_MATRIX
    test_owner_deadlines();
#endif
    const struct esb_remote_args args = {0};
    tdma_command_result = -EBUSY;
    assert(esb_remote_command_execute(ESB_PONG_FLAG_TDMA_OFF, &args) == -EBUSY && !tdma_command_on);
    tdma_command_result = 0;
    assert(esb_remote_command_execute(ESB_PONG_FLAG_TDMA_ON, &args) == 0 && tdma_command_on);
    run_shutdown(0);
    run_shutdown(3);
    /* Terminal rate refusal is consumed, but must not prevent an explicit OFF. */
    receive_control(ESB_PONG_FLAG_NORMAL);
    rx_payload.data[8] = 100;
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON);
    now_ms += 100;
    feeds = 0; stop_after = 3;
    batch_result = -EBUSY;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(feeds == 3 && test_mode_changes == 0);
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(!batch_active && test_mode_changes == 0);

#ifndef HOST_CAPABILITY_MATRIX
    /* A collection start refused in the relay profile is consumed once
     * and does not start by itself after the profile ends. */
    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_ON);
    now_ms += 100; feeds = 0; stop_after = 3; private_profile = 1;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_DATA_COLLECT_ON && !data_collect_calls);
    private_profile = 0; now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(!data_collect_calls && test_mode_changes == 0);
    /* A staged private layout refuses too: collection must not straddle activation. */
    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_ON);
    now_ms += 100; feeds = 0; private_staged = true;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_DATA_COLLECT_ON && !data_collect_calls);
    private_staged = false;
    puts("commands: collection start refused in (or staged into) the relay profile is final");

    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_DATA_COLLECT_ON);
    now_ms += 100; feeds = 0; data_collect_result = -EBUSY;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_DATA_COLLECT_ON);
    assert(data_collect_calls == 1 && test_mode_changes == 0);
    data_collect_result = 0;

    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_OTA_SUPPRESS);
    now_ms += 100; feeds = 0; batch_active = true;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_OTA_SUPPRESS);
    assert(ota_suppressed && raw_stop_calls == 2 && !batch_active && test_mode_changes == 0);

    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_OTA_SUPPRESS);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(acked_remote_command == ESB_PONG_FLAG_OTA_SUPPRESS);
    assert(raw_stop_calls == 3 && test_mode_changes == 0);
    ota_suppressed = false;
#endif

    /* A newer PONG may replace a refused shutdown during its next LED delay. */
    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_SHUTDOWN);
    now_ms += 100; feeds = shutdown_calls = 0; reject_count = 1;
    inject_stop = true; batch_active = true;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(replaced_shutdown && !batch_active);
    assert(acked_remote_command == ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF);
    assert(!inject_stop);
    puts("commands: rejected shutdown retries, accepted shutdown keeps feeding; batch rejection propagates");
    run_heated_request(0);
    run_heated_request(-EBUSY);
    run_heated_request(-ENOTSUP);
    puts("commands: heated start consumed once, including refusal and disabled feature");
    receive_control(ESB_PONG_FLAG_NORMAL);
    memset(&rx_payload.data[8], 0, 4);
    rx_payload.data[11] = 51;
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    uint32_t generation = remote_command_generation;
    assert(received_channel_value == 51);
    now_ms += 100; feeds = 0; stop_after = 3;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(channel_calls == 1 && applied_channel == 51);
    assert(acked_remote_command == ESB_PONG_FLAG_SET_CHANNEL);
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    assert(remote_command_generation == generation);
    rx_payload.data[11] = 100;
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    assert(received_channel_value == 100 && remote_command_generation == generation + 1);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(channel_calls == 2 && applied_channel == 100);
    rx_payload.data[11] = 0;
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    assert(received_channel_value == 0 && remote_command_generation == generation + 2);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(channel_calls == 3 && applied_channel == 0);
    /* Executed commands and metadata survive the confirmation NORMAL while
     * scheduling remains gated. Dedicated replies never enter this tail. */
    for (volatile unsigned mode = 0; mode < 2; ++mode) {
        channel_wait_normal = mode == 0;
        channel_search = mode == 1;
        metadata_echo_pending = true;
        receive_control(ESB_PONG_FLAG_NORMAL);
        assert(acked_remote_command == ESB_PONG_FLAG_SET_CHANNEL);
        assert(received_remote_command == ESB_PONG_FLAG_SET_CHANNEL);
        assert(metadata_echo_pending);
        channel_wait_normal = channel_search = false;
        receive_control(ESB_PONG_FLAG_SET_CHANNEL);
        now_ms += 100; feeds = 0;
        if (setjmp(thread_stop) == 0) esb_thread();
        assert(channel_calls == 3); /* Receiver retry is not a new command. */
    }
    receive_control(ESB_PONG_FLAG_NORMAL); /* Ordinary acknowledged NORMAL. */
    assert(acked_remote_command == ESB_PONG_FLAG_NORMAL);
    assert(received_remote_command == ESB_PONG_FLAG_NORMAL && !metadata_echo_pending);
    /* A command not executed before proof remains queued, not discarded. */
    rx_payload.data[11] = 51;
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    channel_wait_normal = true;
    channel_confirmed = false;
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(channel_calls == 3 && acked_remote_command == ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_NORMAL);
    assert(received_remote_command == ESB_PONG_FLAG_SET_CHANNEL);
    channel_wait_normal = false;
    channel_confirmed = true;
    receive_control(ESB_PONG_FLAG_SET_CHANNEL);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(channel_calls == 4 && applied_channel == 51);
    assert(acked_remote_command == ESB_PONG_FLAG_SET_CHANNEL);
    for (volatile unsigned legacy = 0; legacy < 2; ++legacy) {
        channel_wait_normal = false;
        receive_control(ESB_PONG_FLAG_NORMAL);
        channel_wait_normal = true;
        channel_confirmed = !legacy; channel_legacy_peer = legacy;
        receive_control(ESB_PONG_FLAG_OTA_QUERY_INFO);
        now_ms += 100; feeds = 0;
        if (setjmp(thread_stop) == 0) esb_thread();
        assert(fw_info_requests == legacy + 1 && channel_wait_normal);
        assert(acked_remote_command == ESB_PONG_FLAG_OTA_QUERY_INFO);
        receive_control(ESB_PONG_FLAG_OTA_QUERY_INFO);
        now_ms += 100; feeds = 0;
        if (setjmp(thread_stop) == 0) esb_thread();
        assert(fw_info_requests == legacy + 1);
    }
    channel_wait_normal = false;
    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_OTA_ABORT);
    now_ms += 100; feeds = 0;
    if (setjmp(thread_stop) == 0) esb_thread();
    assert(abort_requests == 1);
    receive_control(ESB_PONG_FLAG_NORMAL);
    battery_reset_result = -EIO;
    receive_control(ESB_PONG_FLAG_RESET_BAT);
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL && battery_reset_calls == 0);
    run_wom_owner();
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL && battery_reset_calls == 1);
    receive_control(ESB_PONG_FLAG_RESET_BAT);
    run_wom_owner();
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL && battery_reset_calls == 1);
    receive_control(ESB_PONG_FLAG_NORMAL);
    battery_reset_result = 0;
    receive_control(ESB_PONG_FLAG_RESET_BAT);
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_NORMAL);
    run_wom_owner();
    assert(esb_get_ping_ack_flag() == ESB_PONG_FLAG_RESET_BAT && battery_reset_calls == 2);
    receive_control(ESB_PONG_FLAG_NORMAL);
    test_wom_transactions();
    test_wom_enter();

    receive_control(ESB_PONG_FLAG_NORMAL);
    receive_control(ESB_PONG_FLAG_SENS_SET);
    memcpy(received_sens_cdeg, (int16_t[]){-125, 50, 375}, sizeof(received_sens_cdeg));
    now_ms += 100;
    esb_remote_process();
    assert(acked_remote_command == ESB_PONG_FLAG_SENS_SET);
    assert(applied_sensitivity[0] == -1.25f && applied_sensitivity[1] == 0.5f && applied_sensitivity[2] == 3.75f);
    receive_control(ESB_PONG_FLAG_NORMAL);
    rx_payload.data[8] = 1;
    rx_payload.data[9] = 44;
    receive_control(ESB_PONG_FLAG_TEST_MODE_ON);
    now_ms += 100;
    esb_remote_process();
    assert(test_mode_changes == 1 && target_tps == 300);
    assert(acked_remote_command == ESB_PONG_FLAG_TEST_MODE_ON && acked_test_rate_tps == 300);
    return 0;
}
