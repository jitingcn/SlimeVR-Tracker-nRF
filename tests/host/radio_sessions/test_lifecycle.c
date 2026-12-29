#include <errno.h>
/* Full production connection_thread plus real collection setters; hardware,
 * packet encoding and scheduler leaves are replaced with deterministic doubles. */
#define main collection_existing_main
#include "test_collection.c"
#undef main
#include <setjmp.h>
#define LOG_ERR(...) ((void)0)

#define WDT_CHANNEL_CONNECTION 0
#define PING_INTERVAL_MS 1000
#define PING_QUEUE_RETRY_MS 5
#define ESB_PING_LEN 13
#define ESB_PING_TYPE 0
#define ESB_PONG_FLAG_TEST_MODE_ON 1
#define ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON 2
#define ESB_PONG_FLAG_DATA_COLLECT_METADATA 3
#define SYS_STATUS_CONNECTION_ERROR 2
#define SYS_STATUS_CALIBRATION_RUNNING 32
#define COMPOSITE_LOOKAHEAD_MS 10
#ifndef ATOMIC_INIT
#define ATOMIC_INIT(x) (x)
#endif
#include "snapshot_types.inc"
struct tdma_layout {uint8_t profile,slot_index,slot_ticks,epoch;};
static int esb_relay_clock(bool hold) { (void)hold;return 0; }
static uint8_t tdma_profile_get(void) { return 0; }
static bool esb_relay_profile_lost(void) { return false; }
static void tdma_profile_drop(void) {}
static bool tdma_stream_next(uint32_t *t,bool *b) { (void)t;(void)b;return false; }
static bool esb_relay_control_window(uint32_t t) { (void)t;return false; }
static uint32_t esb_relay_acquisition_sleep_ms(bool ok) { (void)ok;return 1; }
static bool tdma_wait_network_tick(uint32_t t) { (void)t;return true; }
static bool tdma_layout_get(struct tdma_layout *l) { (void)l;return false; }

static jmp_buf iteration_done;
static unsigned iterations, search_calls, ping_calls, ota_calls;
static unsigned sleep_ms;
static bool disconnected, searching, radio_available, hid_available, test_enabled;
static bool force_ping;
static int ping_result;
static int64_t dc_conn_error_start;
static atomic_t next_ping_deadline_ms, ping_resync_requested, ping_server_phase_aligned;
static uint32_t ping_interval_ms, ping_aligned_interval_ms;
static struct { atomic_t due, attempts, queue_ok, queue_fail, retry_deferred; } ping_sched_stats;
static int sensor_data_snapshot;
static bool sensor_ids_set;
static volatile uint32_t battery_generation, status_generation;
static uint32_t battery_accepted, status_accepted;
static int64_t last_mag_time, last_info_time, last_status_time, last_runtime_time;
static struct { unsigned tps; bool mag_turn, pose_after_event; } test_rate_schedule;
struct composite_builder { uint8_t types[5]; unsigned n, sub_max; struct { uint32_t token; uint8_t packet[17]; } event; };
#define SUB_DATA_LEN_COMPACT 13
#define SUB_DATA_LEN_MAG 14
#define SUB_DATA_LEN_QUAT 14
#define SUB_DATA_LEN_INFO 13
static void tracker_events_complete(uint32_t token, bool ok, uint32_t now) {}
static bool atomic_cas(atomic_t *p, int old, int value) { if (*p != old) return false; *p = value; return true; }
static uint32_t k_uptime_get_32(void) { return now_ms; }
static uint64_t k_uptime_ticks(void) { return (uint64_t)now_ms * 1000; }
static uint64_t k_ticks_to_us_near64(uint64_t ticks) { return ticks; }
static void k_msleep(unsigned ms) { sleep_ms = ms; }
static void k_usleep(unsigned us) {}
static int watchdog_register_thread(int channel, int flags) { return 0; }
#define SYS_REBOOT_COLD 0
static void sys_reboot(int reason) { assert(!"unexpected watchdog reboot"); }
static void watchdog_feed(int channel) { if (iterations++) longjmp(iteration_done, 1); }
static uint32_t ping_phase_ms(uint32_t interval) { return 0; }
static bool esb_ready(void) { return radio_available; }
static bool connection_hid_output_ready(void) { return hid_available; }
static bool sensor_output_ready(void) { return true; }
static bool sensor_rest_confirmed(void) { return false; }
static enum link_state esb_link_state(void) { return searching || disconnected ? LINK_LOST : LINK_HEALTHY; }
#if CONFIG_SENSOR_USE_MAGNETOMETER
static bool sensor_manual_mag_collecting(void) { return false; }
#endif
#if CONFIG_SENSOR_USE_TCAL
static bool sensor_tcal_get_auto_calibration(void) { return false; }
#endif
#if CONFIG_SENSOR_TCAL_HEATED
static bool sensor_tcal_heated_busy(void) { return false; }
#endif
static void esb_led_connection_facts(struct led_connection_facts *facts)
{
    facts->healthy = radio_available && !disconnected && !searching && !ota_active;
    facts->radio_required = true;
}
static int get_status(int mask) { return disconnected ? mask : 0; }
static void esb_process_ota_rx_queue(void) {}
static bool esb_channel_search_poll(bool suppressed) { search_calls++; return searching; }
uint32_t get_ping_interval_ms(void) { return ping_interval_ms; }
static bool tdma_ping_wake_delay_ms(uint32_t *delay) { *delay = force_ping ? 0 : 10; return true; }
static uint32_t ping_server_phase_delay_ms(uint32_t interval) { return 0; }
uint8_t connection_get_id(void) { return tracker_id; }
static uint8_t esb_get_ping_ack_flag(void) { return 0; }
static void esb_get_ping_request_data(uint8_t *data) {}
static int esb_write_maintenance(uint8_t *data) { (void)data; return -EAGAIN; }
static int esb_write_ping(uint8_t *data, bool force)
{
    assert(data[0] == ESB_PING_TYPE && data[1] == tracker_id && data[7] == 0);
    ping_calls++;
    return ping_result;
}
static void ping_stats_attempt(uint32_t now) {}
static uint32_t ping_next_periodic_deadline(uint32_t deadline, uint32_t now, uint32_t interval) { return now + interval; }
static void esb_ota_service(void)
{
    if (iterations) longjmp(iteration_done, 1);
    ota_calls++;
}
static void esb_ota_periodic_status(void) {}
static bool test_mode_get(void) { return test_enabled; }
static bool connection_send_tracker_event(void) { return false; }
bool connection_process_raw_data(void) { return false; }
static bool sensor_data_snapshot_qa_pending(int *snapshot) { return false; }
static bool sensor_data_snapshot_m_pending(int *snapshot) { return false; }
static void sensor_data_snapshot_capture(int *snapshot, sensor_data_capture_t *capture)
{
    memset(capture, 0, sizeof(*capture));
}
static bool test_rate_due(uint64_t now) { return false; }
static void test_rate_advance(uint64_t now) {}
static void test_rate_select_transport(bool stream, bool active) {}
static bool test_rate_stream_due(uint32_t target, uint8_t epoch) { return false; }
static void test_rate_stream_advance(uint32_t target) {}
static void composite_builder_reset(struct composite_builder *builder) { builder->n = 0; builder->event.token = 0; }
static bool composite_try_add(struct composite_builder *builder, uint8_t type)
{
    assert(builder->n < 5);
    builder->types[builder->n++] = type;
    return true;
}
static bool composite_try_add_due(struct composite_builder *builder, uint8_t type, bool due, int64_t *last, int64_t now)
{
    return due && composite_try_add(builder, type);
}
static uint8_t composite_type_mask(const struct composite_builder *builder)
{
    uint8_t mask = 0;
    for (unsigned i = 0; i < builder->n; ++i) mask |= 1u << builder->types[i];
    return mask;
}
struct esb_source_guard;
static int esb_source_write(struct esb_source_guard *source, const uint8_t *p, unsigned n) { return 0; }
static void composite_prepare_event(struct composite_builder *builder) { (void)builder; }
struct esb_source_guard { unsigned key; bool active; };
static bool esb_source_begin(struct esb_source_guard *g, uint32_t target) { (void)g; return tdma_wait_network_tick(target-4U); }
static void esb_source_end(struct esb_source_guard *g) { (void)g; }
static uint8_t send_composite_or_single(struct composite_builder *builder, const sensor_data_capture_t *capture, uint32_t ledger_tick, struct esb_source_guard *source, bool radio_ready)
{
    return composite_type_mask(builder);
}
static unsigned connection_send_retry_ms(void) { return 1; }
static void connection_idle_wait(int64_t now) {}
#include "relay_off.h"
/* Relay off: no forwarding records and no diagnostic frames are ever due. */
static int esb_write_relay(void) { assert(!"relay forwarding with relay off"); return -EAGAIN; }
static int esb_write(uint8_t *data, bool no_ack, size_t length)
{
    (void)data; (void)no_ack; (void)length;
    assert(!"relay diagnostic with relay off");
    return -EAGAIN;
}
static uint8_t composite_pose_type(const struct composite_builder *builder,
                                  bool precise, bool info_wanted, bool stream);
#include "lifecycle.inc"
static uint8_t composite_pose_type(const struct composite_builder *builder,
                                  bool precise, bool info_wanted, bool stream)
{
    assert(!stream); /* This fixture exercises legacy lifecycle transitions. */
    return !precise && info_wanted ? SUB_PACKET_COMPACT_QUAT : SUB_PACKET_QUAT_ACCEL;
}

static void tick(int64_t now)
{
    now_ms = now;
    iterations = 0;
    sleep_ms = 0;
    if (setjmp(iteration_done) == 0) connection_thread();
}
static void reset(bool batch)
{
    ota_active = false;
    connection_set_ota_suppressed(false);
    connection_set_data_collection(false);
    assert(batch_request(false, 0) == 0);
    now_ms = 100;
    if (batch) assert(batch_request(true, 5) == 0);
    else connection_set_data_collection(true);
    dc_conn_error_start = 0;
    disconnected = searching = radio_available = test_enabled = true;
    force_ping = hid_available = false;
    ping_result = 0;
    ping_resync_requested = ping_server_phase_aligned = 0;
    ping_aligned_interval_ms = 0;
    memset(&ping_sched_stats, 0, sizeof(ping_sched_stats));
    search_calls = ping_calls = ota_calls = 0;
}
static void active(bool batch)
{
    assert(connection_raw_collection_active());
    assert(connection_get_data_collection_batch() == batch);
    assert(test_enabled);
}
static void stopped(void)
{
    assert(!connection_get_data_collection());
    assert(!connection_get_data_collection_batch());
    assert(test_enabled);
}
int main(void)
{
    for (unsigned batch = 0; batch < 2; batch++) {
        reset(batch);
        tick(100);
        tick(60099); active(batch);
        tick(60100); active(batch); /* Strictly greater than 60 seconds. */
        tick(60101); stopped();
        assert(search_calls == 4);
        tick(120102); stopped(); /* Teardown is not repeated. */

        reset(batch);
        tick(100);
        tick(60099); active(batch);
        disconnected = false; /* Recovery while search still owns the loop. */
        tick(60100); active(batch);
        disconnected = true;
        tick(60101); active(batch);
        tick(120101); active(batch);
        tick(120102); stopped();

        /* The same deadline applies to other early-continue paths. */
        for (unsigned path = 0; path < 8; path++) {
            reset(batch);
            searching = path == 6;
            radio_available = path != 0 && path != 5;
            hid_available = path == 5;
            force_ping = path == 1 || path == 2 || path == 7;
            ping_result = path == 2 ? -EAGAIN : path == 7 ? -EIO : 0;
            ota_active = path == 3;
            connection_set_ota_suppressed(path == 4);
            if (path == 3 || path == 4) {
                connection_set_data_collection(false);
                assert(batch_request(false, 0) == 0);
            }
            tick(100);
            tick(60100);
            if (path == 3 || path == 4) {
                assert(!connection_raw_collection_active() && test_enabled);
                tick(60101);
                assert(!connection_raw_collection_active() && test_enabled);
            } else {
                active(batch);
                tick(60101); stopped();
            }
            assert(ping_calls == (force_ping ? 3U : 0U));
            assert(ping_sched_stats.due == (path == 1 || path == 7 ? 3 : 0));
            assert(ping_sched_stats.attempts == (path == 1 || path == 7 ? 3 : 0));
            assert(ping_sched_stats.queue_ok == (path == 1 ? 3 : 0));
            assert(ping_sched_stats.queue_fail == (path == 7 ? 3 : 0));
            assert(ping_sched_stats.retry_deferred == (path == 7 ? 3 : 0));
            assert(ota_calls == 3);
        }
    }
    /* An unrelated explicit test session must survive disconnection when
     * there is no collection session to clean up. */
    reset(false);
    connection_set_data_collection(false);
    tick(100);
    tick(120101);
    assert(test_enabled);
    assert(!connection_raw_collection_active());

    for (unsigned path = 0; path < 3; path++) {
        reset(false);
        connection_set_data_collection(false);
        searching = false;
        disconnected = path != 0;
        hid_available = path == 2;
        tick(200000);
        assert(!ping_calls && sleep_ms == (path == 1 ? 10U : 0U));
        force_ping = true;
        tick(200010);
        assert(ping_calls == 1 && sleep_ms == 0);
    }
    puts("lifecycle: collection timeout, OTA stop, recovery reset, both modes and unrelated test sessions");
    return 0;
}
