#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <stdarg.h>
#include <stdlib.h>
#include "system/status.h"
#include "../led_feedback_stub.h"
#define __maybe_unused
#define K_MUTEX_DEFINE(name) int name
#define K_FOREVER 0
#include "../harness/include/atomic.h"
static inline int atomic_inc(atomic_t *value) { return __atomic_fetch_add(value, 1, __ATOMIC_SEQ_CST); }
static inline int atomic_dec(atomic_t *value) { return __atomic_fetch_sub(value, 1, __ATOMIC_SEQ_CST); }
#define ESB_ST_PAIRING 0
static void warning_log(const char *format, ...);
#define LOG_WRN(...) warning_log(__VA_ARGS__)
#define LOG_INF(...) debug_log(__VA_ARGS__)
static void debug_log(const char *format, ...) { (void)format; }
#define LOG_DBG(...) debug_log(__VA_ARGS__)
#define LOG_ERR(...) ((void)0)
#define USER_SHUTDOWN_ENABLED 1
#define CONFIG_CONNECTION_TIMEOUT_DELAY 180000
#define WDT_CHANNEL_ESB 0
#define ESB_ST_RECOVERING 2
#define ESB_ST_SUSPENDED 3
#define TX_ERROR_THRESHOLD 300
#define ESB_ST_PAIRED 1
#define PAIRED_ID 32
#define RADIO_RF_CHANNEL 84
static struct { uint64_t DEVICEADDR[1]; } ficr = {{0x123456789abc}};
#define NRF_FICR (&ficr)
static uint8_t paired_addr[8], radio_channel;
static uint32_t radio_session_generation;
static bool pair_ack_pending, clock_status;
static bool own_pong_seen, pairing_search_active, radio_user_disabled;
static uint32_t pairing_request;
static int esb_radio_lock;
static int persistence_error, channel_error, clock_start_error, radio_init_error;
static unsigned clock_start_calls, clock_cold_starts, pair_payload_writes;
static unsigned pair_stop_attempts, pair_guarded_stops, pair_sleep_attempts, pair_sleep_guarded;
static bool interrupt_pair_prepare, interrupt_pair_sleep;
static int pair_payload_fail_step = -1;
static bool interrupt_pair_retry;
static unsigned pair_retry_attempts, pair_retry_stops, pair_retry_ack_cleared;
static unsigned address_writes, schedule_updates;
static uint8_t scheduled_slot, scheduled_total;
static struct esb_payload { uint8_t data[64], length; bool noack; } tx_payload_pair;
static uint8_t pair_target, pair_step;
static uint8_t pair_probe_channels[320], last_probe_channel;
static unsigned pair_probe_count, pair_probe_limit;
static void receive_pair(void);
static bool inject_late_pong;
static void late_pong(void);
static unsigned irq_depth, deferred_pongs, delivered_pongs;
static bool pong_after_clock_read, replace_after_clock_read, pong_irq_pending;
static void dispatch_pong_irq(void);
static unsigned irq_lock(void) {
    unsigned key = irq_depth;
    ++irq_depth;
    return key;
}
static void irq_unlock(unsigned key) {
    assert(irq_depth > key);
    irq_depth = key;
    if (irq_depth == 0) dispatch_pong_irq();
}
static uint32_t ping_interval_ms = 1497;
static uint32_t get_ping_interval_ms(void) { return ping_interval_ms; }
static int64_t registered_at = -1;
static void k_mutex_lock(int *lock, int timeout) { (void)timeout; ++*lock; }
static void k_mutex_unlock(int *lock) { assert(*lock > 0); --*lock; }
static bool esb_initialized = true, ota_active, idle = true, server_time_synced;
static int esb_conn_state = 1, status_state;
static uint32_t ping_failures, ping_success_streak;
static atomic_t ota_rx_head, ota_rx_tail;
static bool control_seen, relayed_confirm_seen;
static uint8_t control_member_history;
static unsigned maintenance_pong;
static struct { int8_t receiver_lag; } sync_filter;
static bool private_staged, private_profile, tdma_enabled = true;
static uint32_t private_activation;
static uint8_t private_epoch;
static bool ping_pending, shutdown_requested;
static int64_t connection_error_start_time, now, pair_ack_at;
static uint8_t tracker_id = 3, ping_counter, epoch;
static uint32_t ping_ctr_sent;
static int64_t ping_send_time;
#define PING_HISTORY_SIZE 8
struct ping_history_entry { uint8_t counter; uint32_t ping_ticks, ping_ticks_kernel; bool valid; };
static struct ping_history_entry ping_history[PING_HISTORY_SIZE];
static unsigned ping_history_idx;
static uint64_t k_uptime_ticks(void) { return (uint64_t)now; }
static uint64_t k_ticks_to_ms_floor64(uint64_t ticks) { return ticks; }
static uint64_t net_ticks_from_kernel64(uint64_t ticks) { return ticks; }
static void record_ping_admission(uint8_t counter);
static int64_t warning_times[256];
static uint32_t warning_failures[256];
static unsigned warning_count, timeout_warnings;
static bool trace_warnings;
static void warning_log(const char *format, ...) {
    assert(!irq_depth);
    if (strstr(format, "threshold")) { ++timeout_warnings; return; }
    if (!strstr(format, "total")) return;
    assert(warning_count < 256);
    va_list args; va_start(args, format);
    uint32_t failures = va_arg(args, unsigned);
    va_end(args);
    warning_times[warning_count] = now;
    warning_failures[warning_count++] = failures;
    if (trace_warnings) printf("ping-warning t=%lldms failures=%u\n", (long long)now, failures);
}
static unsigned probes, writes, changes, disables, tdma_resets, tx_flushes, rx_flushes;
static struct { uint8_t rf_channel, paired_addr[8]; } storage, *const retained = &storage;
static struct esb_payload rx_payload;
#define RF_CHANNEL_ID 31
static int64_t k_uptime_get(void) {
    int64_t sampled = now;
    if (pong_after_clock_read) {
        pong_after_clock_read = false;
        ++now; /* Hardware time advances after the owner's clock sample. */
        pong_irq_pending = true;
        if (irq_depth) ++deferred_pongs;
        else dispatch_pong_irq();
    }
    if (replace_after_clock_read) {
        replace_after_clock_read = false;
        ++now;
        record_ping_admission(ping_counter);
    }
    return sampled;
}
static uint32_t k_uptime_get_32(void) { return (uint32_t)now; }
static uint32_t k_cycle_get_32(void) { return (uint32_t)now; }
static bool esb_ota_is_active(void) { return ota_active; }
static unsigned abort_requests;
static void esb_ota_request_abort(void) { ++abort_requests; }
static void connection_signal_wake(void) {}
static void connection_request_info_burst(void) {}
static bool esb_is_idle(void) { assert(!irq_depth); return idle; }
static void esb_clear_time_sync_state(void) { server_time_synced = false; }
static void tdma_set_enabled(bool enabled) { tdma_enabled = enabled; }
static void tdma_stage_clear(void) { private_staged = false; }
static void tdma_session_reset(void) {
    assert(irq_depth);
    ++tdma_resets;
    tdma_enabled = false;
    private_profile = false;
    tdma_stage_clear();
}
static uint8_t tdma_profile_get(void) {
    if (private_staged && server_time_synced && (int32_t)((uint32_t)now - private_activation) >= 0) {
        tdma_enabled = true;
        private_profile = true;
        private_staged = false;
        epoch = private_epoch;
    }
    return private_profile;
}
static bool tdma_stage_config(uint8_t slot, uint8_t total, uint8_t width, uint8_t staged_epoch, uint32_t activation) {
    (void)slot; (void)width;
    private_staged = total & 0x80U;
    private_epoch = staged_epoch;
    private_activation = activation;
    return true;
}
static void drop_failed_tx_payload_if_pending(void) {}
static void esb_flush_tx(void) { assert(idle && !irq_depth); ++tx_flushes; }
static void esb_flush_rx(void) { assert(idle && !irq_depth); ++rx_flushes; }
static int esb_set_rf_channel(uint8_t ch) { assert(idle && !irq_depth && ch <= 100); ++changes; return channel_error; }
static uint8_t esb_get_ping_ack_flag(void);
static bool metadata_echo_pending;
static uint8_t acked_remote_command, received_remote_command;
static uint8_t received_metadata_mask, received_metadata_chunk;
static uint16_t received_metadata_token;
static uint16_t test_mode_get_target_tps(void) { return 250; }
static uint16_t connection_get_data_collection_batch_rate(void) { return 100; }
static uint8_t last_probe[13];
static int esb_write_ping(uint8_t *ping, bool force) {
    assert(force && ping[0] == 0xf0 && ping[1] == tracker_id);
    last_probe_channel = radio_channel;
    memcpy(last_probe, ping, sizeof(last_probe));
    ++probes; record_ping_admission(ping_counter); return 0;
}
#define IS_ENABLED_CONFIG_CLOCK_USE_LF_SYNTH 0
#define IS_ENABLED_CONFIG_CLOCK_USE_LFXO 0
static int clocks_start(void) {
    ++clock_start_calls;
    if (clock_start_error) return clock_start_error;
    if (!clock_status) ++clock_cold_starts;
    clock_status = true;
    return 0;
}
static void clocks_stop(void);
static void esb_set_addr_discovery(void) {}
static void esb_set_addr_paired(void) {}
static void tracker_events_session_changed(void) {}
static void connection_set_id(uint8_t id) { tracker_id = id; }
static void set_tracker_id(uint8_t id) { tracker_id = id; }
static uint8_t crc8_ccitt(uint8_t seed, const uint8_t *data, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        seed ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            seed = (seed & 0x80) ? (uint8_t)((seed << 1) ^ 0x07) : (uint8_t)(seed << 1);
    }
    return seed;
}
static void watchdog_feed(int channel) { (void)channel; assert(now < 2 * CONFIG_CONNECTION_TIMEOUT_DELAY); }
static bool expire_discovery, collecting, batch_active, suppress_ota, testing;
static bool connection_get_data_collection(void) { return collecting; }
static bool connection_get_data_collection_batch(void) { return batch_active; }
static bool connection_get_ota_suppressed(void) { return suppress_ota; }
static bool test_mode_get(void) { return testing; }
static bool cancel_pair_after_ack, clear_at_pair_retry;
int esb_clear_pair(void);
void esb_deinitialize(void);
static void k_msleep(int delay) {
    now += delay;
    if (expire_discovery && delay == 20) {
        expire_discovery = false;
        now += CONFIG_CONNECTION_TIMEOUT_DELAY;
    }
    if (interrupt_pair_sleep && (delay == 20 || delay == 2 || (delay >= 60 && delay <= 82))) {
        ++pair_sleep_attempts;
        clocks_stop();
        if (clock_status) ++pair_sleep_guarded;
    }
    if (interrupt_pair_retry && delay == 100) {
        ++pair_retry_attempts;
        if (!pair_ack_pending) ++pair_retry_ack_cleared;
        clocks_stop();
        if (!clock_status) ++pair_retry_stops;
    }
    if (cancel_pair_after_ack && delay == 2 && paired_addr[0]) {
        cancel_pair_after_ack = false;
        esb_deinitialize();
    }
    if (clear_at_pair_retry && delay == 100) {
        clear_at_pair_retry = false;
        assert(!esb_radio_lock && pairing_search_active && !paired_addr[0]);
        assert(esb_clear_pair() == 0);
    }
}
static unsigned off_requests;
static int sys_request_system_off(void) { ++off_requests; return 0; }
static int esb_initialize(bool tx) {
    (void)tx;
    esb_initialized = !radio_init_error;
    if (radio_init_error) return radio_init_error;
    ++radio_session_generation;
    radio_channel = retained->rf_channel == 128 ? 0 :
        retained->rf_channel == 0xff ? RADIO_RF_CHANNEL : retained->rf_channel;
    return 0;
}
static int esb_write_payload(const struct esb_payload *payload) {
    ++pair_payload_writes;
    if (interrupt_pair_prepare) {
        ++pair_stop_attempts;
        clocks_stop();
        if (clock_status) ++pair_guarded_stops;
    }
    pair_step = payload->data[1];
    if (pair_payload_fail_step == pair_step) {
        pair_payload_fail_step = -1;
        return -EIO;
    }
    return 0;
}
static int esb_start_tx(void) {
    /* Bound the pre-fix path if pairing transmits despite a failed start. */
    if (clock_start_error) ++radio_session_generation;
    if (pair_probe_limit && pair_step == 0) {
        assert(pair_probe_count < sizeof(pair_probe_channels));
        pair_probe_channels[pair_probe_count++] = radio_channel;
        if (pair_probe_count == pair_probe_limit) ++radio_session_generation;
    }
    if (radio_channel != pair_target) return 0;
    if (pair_step == 0 && registered_at < 0) registered_at = now;
    if (pair_step == 1 && pair_ack_pending && now - registered_at >= 100) {
        rx_payload.length = 8;
        rx_payload.data[0] = tx_payload_pair.data[0];
        rx_payload.data[1] = 3;
        memset(&rx_payload.data[2], 0x77, 6);
        pair_ack_at = k_uptime_get();
        receive_pair();
    }
    return 0;
}
static int sys_write(unsigned id, void *dst, const void *src, size_t len) {
    assert(!irq_depth);
    assert(id == RF_CHANNEL_ID || id == PAIRED_ID);
    if (id == RF_CHANNEL_ID) ++writes;
    else {
        assert(esb_radio_lock);
        ++address_writes;
    }
    if (!persistence_error) memcpy(dst, src, len);
    return persistence_error;
}
static void esb_disable(void) { ++disables; }
static uint8_t tdma_get_config_epoch(void) { return epoch; }
static bool tdma_update_config(uint8_t slot, uint8_t total, uint8_t ticks, uint8_t new_epoch) {
    if (!total || total > 16 || slot >= total || ticks < 16) return false;
    epoch = new_epoch;
    ++schedule_updates; scheduled_slot = slot; scheduled_total = total;
    tdma_enabled = true;
    return true;
}
static void connection_request_ping_resync(void) {}
#define TDMA_MAX_TRACKERS 16
static bool tdma_is_enabled(void) { return tdma_enabled; }
static uint32_t sys_get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
void set_status(enum sys_status status, bool value) {
    if (value) status_state |= status; else status_state &= ~status;
}
int get_status(enum sys_status status) { return status_state & status; }
#include "relay_off.h"
static unsigned relay_wakes;
#define relay_wake() (++relay_wakes)
#include "channels.inc"

static void start_discovery(void) {
    esb_conn_state = ESB_ST_PAIRING;
    set_status(SYS_STATUS_USB_CONNECTED, false);
    esb_pair(true);
}
/* Model the production stop guard; the native clock tests exercise the real
 * onoff manager and ISR path. */
static void clocks_stop(void) {
    if (atomic_get(&tx_clock_users) == 0) clock_status = false;
}
static void packet_crc(void) {
    rx_payload.data[12] = crc8_ccitt(7, rx_payload.data, 12);
}
static void normal_packet(uint8_t slot, uint8_t total) {
    memset(&rx_payload, 0, sizeof(rx_payload));
    rx_payload.length = ESB_PONG_LEN; rx_payload.data[0] = ESB_PONG_TYPE;
    rx_payload.data[1] = tracker_id; rx_payload.data[2] = ping_ctr_sent;
    rx_payload.data[8] = slot; rx_payload.data[9] = total;
    rx_payload.data[10] = 16; rx_payload.data[11] = epoch + 1;
    packet_crc();
}
static void dedicated_packet(uint8_t channel) {
    normal_packet(0, 1);
    rx_payload.data[7] = ESB_PONG_FLAG_CHANNEL_CONFIRM;
    rx_payload.data[8] = channel;
    rx_payload.data[9] = ESB_CHANNEL_CONFIRM_VERSION;
    rx_payload.data[10] = rx_payload.data[11] = 0;
    packet_crc();
}
enum { ESB_EVENT_TX_SUCCESS, ESB_EVENT_TX_FAILED };
struct esb_evt { int evt_id; unsigned tx_attempts; };
static int consecutive_enomem_errors;
static struct { uint8_t type, length; bool noack; int64_t timestamp; } last_tx;
static void drop_failed_tx_payload(void) {}
static void esb_start_queued_tx(void) {}
#include "tx_failures.inc"
static void failed_tx(void) {
    struct esb_evt event = {ESB_EVENT_TX_FAILED, 2};
    host_tx_event(&event);
}
static void late_pong(void) {
    normal_packet(0, 1);
    assert(!accept_pong());
}
static void dispatch_pong_irq(void) {
    assert(!irq_depth);
    if (pong_irq_pending) {
        pong_irq_pending = false;
        normal_packet(0, 1);
        assert(accept_pong());
        ++delivered_pongs;
    }
    /* The existing late-probe test targets invalidation, not an earlier
     * unrelated critical section such as the age snapshot. */
    if (inject_late_pong && !ping_pending) {
        inject_late_pong = false;
        late_pong();
    }
}

static void reset(uint8_t home) {
    assert(!irq_depth);
    pong_after_clock_read = replace_after_clock_read = pong_irq_pending = inject_late_pong = false;
    deferred_pongs = delivered_pongs = 0;
    tdma_resets = tx_flushes = rx_flushes = 0;
    ping_interval_ms = 1497;
    ++radio_session_generation;
    esb_conn_state = ESB_ST_PAIRED; connection_error_start_time = 0;
    ping_pending = false; ping_send_time = 0;
    shutdown_requested = false; off_requests = 0;
    ping_success_streak = 0; ping_counter = 0; ping_ctr_sent = 0;
    memset(ping_history, 0, sizeof(ping_history)); ping_history_idx = 0;
    warning_count = timeout_warnings = 0; last_tx.type = ESB_PING_TYPE;
    esb_initialized = true; idle = true; ota_active = false;
    atomic_set(&ota_rx_head, 0); atomic_set(&ota_rx_tail, 0); ping_failures = 3;
    channel_search = channel_wait_normal = false;
    atomic_set(&channel_found, false); atomic_set(&channel_heard, false);
    atomic_set(&channel_redirect_pending, false);
    pair_provisional = pairing_search_active = false;
    channel_confirm_capable = channel_legacy_peer = channel_confirmed = false;
    ping_channel_confirm_sent = false; abort_requests = 0;
    cancel_pair_after_ack = clear_at_pair_retry = false;
    pairing_request = 0;
    pair_ack_at = -1;
    pair_probe_count = pair_probe_limit = 0;
    channel_error = persistence_error = clock_start_error = radio_init_error = 0;
    clock_start_calls = clock_cold_starts = pair_payload_writes = 0;
    pair_stop_attempts = pair_guarded_stops = pair_sleep_attempts = pair_sleep_guarded = 0;
    interrupt_pair_prepare = interrupt_pair_sleep = false;
    pair_payload_fail_step = -1;
    interrupt_pair_retry = false;
    pair_retry_attempts = pair_retry_stops = pair_retry_ack_cleared = 0;
    assert(atomic_get(&tx_clock_users) == 0);
    radio_user_disabled = own_pong_seen = server_time_synced = false;
    private_staged = private_profile = false;
    tdma_enabled = true;
    address_writes = schedule_updates = 0;
    metadata_echo_pending = false; acked_remote_command = received_remote_command = 0;
    esb_wom_reset();
    radio_channel = home; now = 100; probes = changes = writes = disables = 0;
    own_pong_time = (uint32_t)now;
    storage.rf_channel = esb_rf_channel_encode(home);
    memset(storage.paired_addr, 0x5a, sizeof(storage.paired_addr));
    status_state = SYS_STATUS_CONNECTION_ERROR | SYS_STATUS_USB_CONNECTED;
}

/* One owner tick uses production maintenance, search, admission and callback. */
static void owner_tick(void) {
    maintenance_timeout();
    unsigned before = probes;
    (void)esb_channel_search_poll(false);
    if (probes != before) {
        assert(ping_send_time == now && ping_pending);
        failed_tx();
        assert(ping_pending); /* Fresh probes are not aged losses. */
    }
}
static void initial_losses(void) {
    ping_failures = 0;
    for (unsigned i = 0; i < 3; ++i) {
        record_ping_admission(ping_counter);
        now += get_ping_interval_ms() - 99;
        if (i == 1) maintenance_timeout(); else failed_tx();
        assert(ping_failures == i + 1 && !ping_pending);
        if (i < 2) {
            (void)esb_channel_search_poll(false);
            assert(warning_count == 0);
        }
    }
}
static void cadence(void) {
    reset(2); initial_losses();
    int64_t start = now;
    owner_tick();
    assert(warning_count == 1 && warning_failures[0] == 3);
    unsigned fast_probes = 0;
    for (++now; now <= start + 120000; ++now) {
        unsigned before = probes;
        int64_t previous = ping_send_time;
        owner_tick();
        if (probes != before && now - previous >= 80 && now - previous <= 102)
            ++fast_probes;
    }
    assert(fast_probes > 800 && probes > 1000);
    assert(warning_count == 13);
    int64_t minimum = INT64_MAX, maximum = 0;
    for (unsigned i = 1; i < warning_count; ++i) {
        int64_t spacing = warning_times[i] - warning_times[i - 1];
        if (spacing < minimum) minimum = spacing;
        if (spacing > maximum) maximum = spacing;
        assert(warning_failures[i] > warning_failures[i - 1]);
    }
    assert(minimum >= 10000 && maximum <= 10001);
    assert(ping_failures == (uint32_t)((now - 1 - own_pong_time) / get_ping_interval_ms()));
    /* Dedicated proof plus a fresh legacy NORMAL completes recovery. */
    dedicated_packet(radio_channel);
    assert(accept_pong() && ping_failures == 0 && !ping_pending);
    assert(channel_confirmed && !atomic_get(&channel_found));
    esb_wake_pending = false;
    record_ping_admission(ping_counter);
    assert(esb_wake_pending);
    esb_wake_pending = false;
    normal_packet(0, 1);
    assert(accept_pong() && !ping_pending && esb_wake_pending);
    server_time_synced = true;
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(atomic_get(&channel_found) && !esb_channel_search_poll(false));
    unsigned recovered_count = warning_count;
    now += 100; owner_tick(); assert(warning_count == recovered_count);
    warning_count = 0;
    initial_losses(); owner_tick();
    assert(warning_count == 1 && warning_failures[0] == 3);
    /* Counter jumps and busy radio cannot starve the warning owner. */
    reset(2); idle = false;
    now += 123456; owner_tick();
    assert(warning_count == 1 && warning_failures[0] > 80 && probes == 0);
    uint32_t jumped = ping_failures;
    now += 10000; owner_tick();
    assert(warning_count == 2 && ping_failures > jumped && changes == 0);
}
static void warning_lifecycle(void) {
    reset(2); owner_tick(); assert(warning_count == 1);
    /* No inactive poll occurs between the radio generations. */
    esb_initialized = false; ++radio_session_generation;
    now += 1; esb_initialized = true; owner_tick();
    assert(warning_count == 2);
    for (unsigned mode = 0; mode < 2; ++mode) {
        if (mode == 0) esb_initialized = false; else esb_conn_state = ESB_ST_PAIRING;
        now += 1; (void)esb_channel_search_poll(false);
        assert(warning_count == 2 + mode);
        esb_initialized = true; esb_conn_state = ESB_ST_PAIRED;
        now += 1; owner_tick(); assert(warning_count == 3 + mode);
    }
    channel_search = channel_wait_normal = false; ping_failures = 0; own_pong_time = now;
    now += 1; owner_tick(); assert(warning_count == 4);
    ping_failures = 3; now += 1; owner_tick(); assert(warning_count == 5);
    for (unsigned mode = 0; mode < 3; ++mode) {
        reset(2); owner_tick();
        int64_t start = now;
        /* Short alternating holds must not reset the deadline and burst. */
        for (now = start + 1; now <= start + 25000; ++now) {
            bool held = (now - start) % 200 < 100;
            ota_active = mode == 1 && held;
            atomic_set(&ota_rx_head, mode == 2 && held);
            unsigned before = warning_count;
            (void)esb_channel_search_poll(mode == 0 && held);
            if (held) assert(warning_count == before);
        }
        assert(warning_count == 3);
        for (unsigned i = 1; i < warning_count; ++i) {
            int64_t spacing = warning_times[i] - warning_times[i - 1];
            assert(spacing >= 10000 && spacing <= 10100);
        }
        /* Long suppression: one release warning, never catch-up. */
        ota_active = mode == 1; atomic_set(&ota_rx_head, mode == 2);
        now += 30000;
        unsigned before = warning_count, old_probes = probes;
        (void)esb_channel_search_poll(mode == 0);
        assert(warning_count == before && probes == old_probes);
        ota_active = false; atomic_set(&ota_rx_head, 0);
        (void)esb_channel_search_poll(false);
        assert(warning_count == before + 1);
        ++now; (void)esb_channel_search_poll(false);
        assert(warning_count == before + 1);
    }
}

static void ping_timeout_races(void) {
    for (unsigned callback_first = 0; callback_first < 2; ++callback_first) {
        reset(84); channel_confirmed = true; ping_failures = TX_ERROR_THRESHOLD - 1;
        record_ping_admission(ping_counter);
        now += get_ping_interval_ms() - 99;
        pong_after_clock_read = true;
        if (callback_first) failed_tx(); else maintenance_timeout();
        assert(delivered_pongs == 1 && !ping_pending);
        assert(ping_failures == 0 && !connection_error_start_time && timeout_warnings == 0);

        reset(84); channel_confirmed = true; ping_failures = TX_ERROR_THRESHOLD - 1;
        record_ping_admission(ping_counter);
        uint32_t old_counter = ping_ctr_sent;
        now += get_ping_interval_ms() - 99;
        replace_after_clock_read = true;
        if (callback_first) failed_tx(); else maintenance_timeout();
        assert(ping_pending && ping_ctr_sent == old_counter + 1 && ping_send_time == now);
        assert(ping_failures == TX_ERROR_THRESHOLD - 1 && timeout_warnings == 0);

        reset(84); channel_confirmed = true; ping_failures = TX_ERROR_THRESHOLD - 1;
        record_ping_admission(ping_counter);
        now += get_ping_interval_ms() - 99;
        if (callback_first) {
            failed_tx();
            maintenance_timeout();
        } else {
            maintenance_timeout();
            failed_tx();
        }
        assert(!ping_pending && ping_failures == TX_ERROR_THRESHOLD);
        assert(connection_error_start_time == now && timeout_warnings == 1);
        normal_packet(0, 1);
        assert(!accept_pong() && ping_failures == TX_ERROR_THRESHOLD);
    }
    puts("channels: PONG and replacement beat stale timeouts, one claimant records a real timeout");
}

static void pong_age(void) {
    const int64_t samples[] = {10800000, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i) {
        reset(2);
        now = samples[i];
        ping_interval_ms = 997;
        ping_failures = 0;
        status_state = SYS_STATUS_USB_CONNECTED;
        own_pong_seen = server_time_synced = true;
        own_pong_time = (uint32_t)(now - 997);
        record_ping_admission(ping_counter);
        pong_after_clock_read = true;
        bool searching = esb_channel_search_poll(false);
        printf("pong-age sample=%lld delivered=%u deferred=%u failures=%u "
               "warnings=%u error=%d search=%d tdma-resets=%u flushes=%u\n",
               (long long)samples[i], delivered_pongs, deferred_pongs, ping_failures,
               warning_count, !!get_status(SYS_STATUS_CONNECTION_ERROR),
               searching, tdma_resets, tx_flushes + rx_flushes);
        fflush(stdout);
        assert(delivered_pongs == 1 && !pong_irq_pending && !pong_after_clock_read);
        assert(own_pong_time == (uint32_t)now);
        assert(!searching && !channel_search && !channel_wait_normal);
        assert(ping_failures == 0 && warning_count == 0);
        assert(!get_status(SYS_STATUS_CONNECTION_ERROR) && connection_error_start_time == 0);
        assert(esb_conn_state == ESB_ST_PAIRED && server_time_synced);
        assert(!tdma_resets && !tx_flushes && !rx_flushes && !probes && !changes);
        assert(deferred_pongs == 1);
    }
    /* Real loss still crosses the exact healthy boundary, including the
     * uint32 uptime rollover; the outage clock uses the full uptime. */
    const int64_t last_pongs[] = {100, (int64_t)UINT32_MAX - 1000};
    for (unsigned i = 0; i < sizeof(last_pongs) / sizeof(last_pongs[0]); ++i) {
        reset(2);
        ping_failures = 0; status_state = SYS_STATUS_USB_CONNECTED;
        own_pong_time = (uint32_t)last_pongs[i];
        now = last_pongs[i] + 4499;
        assert(!esb_channel_search_poll(false));
        assert(!ping_failures && !warning_count && !tdma_resets && !tx_flushes && !rx_flushes);
        ++now;
        assert(esb_channel_search_poll(false));
        assert(channel_search && ping_failures == 4500 / get_ping_interval_ms());
        assert(warning_count == 1 && tdma_resets == 1);
        assert(!get_status(SYS_STATUS_CONNECTION_ERROR) && !connection_error_start_time);
        idle = false;
        now = last_pongs[i] + (TX_ERROR_THRESHOLD - 1) * get_ping_interval_ms();
        (void)esb_channel_search_poll(false);
        assert(ping_failures == TX_ERROR_THRESHOLD - 1 && !connection_error_start_time);
        now = last_pongs[i] + TX_ERROR_THRESHOLD * get_ping_interval_ms();
        (void)esb_channel_search_poll(false);
        assert(ping_failures == TX_ERROR_THRESHOLD);
        assert(connection_error_start_time == now && get_status(SYS_STATUS_CONNECTION_ERROR));
        int64_t outage_start = connection_error_start_time;
        now += 10000;
        (void)esb_channel_search_poll(false);
        assert(connection_error_start_time == outage_start);
    }
    puts("channels: coherent PONG IRQ age, true outage boundary and uint32 wrap PASS");
}
static void visit(uint8_t target) {
    assert(esb_channel_search_poll(false));
    /* Home revisits (LINK_SEARCH_HOME_EVERY) stretch one candidate wrap. */
    for (unsigned i = 0; radio_channel != target && i < 2U * channel_candidate_count(search_home); ++i) {
        now = search_deadline; assert(esb_channel_search_poll(false));
    }
    assert(radio_channel == target && writes == 0);
}
static void confirm_channel(uint8_t target) {
    unsigned successes = led_test_events[LED_SUCCESS];
    record_ping_admission(ping_counter);
    dedicated_packet(target);
    assert(accept_pong());
    assert(!atomic_get(&channel_found) && !writes && !address_writes);
    assert(led_test_events[LED_SUCCESS] == successes);
    server_time_synced = true;
    record_ping_admission(ping_counter);
    normal_packet(0xff, 0); assert(accept_pong());
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(!atomic_get(&channel_found) && !writes && !address_writes);
    assert(led_test_events[LED_SUCCESS] == successes);
    server_time_synced = false;
    record_ping_admission(ping_counter);
    normal_packet(0, 1); assert(accept_pong());
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(!atomic_get(&channel_found) && !writes && !address_writes);
    assert(led_test_events[LED_SUCCESS] == successes);
    record_ping_admission(ping_counter);
    normal_packet(0, 1);
    assert(accept_pong());
    server_time_synced = true;
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(atomic_get(&channel_found));
    assert(!esb_channel_search_poll(false));
}

static void restart_same_epoch(void) {
    reset(84);
    const uint8_t previous_epoch = 77;
    epoch = previous_epoch;
    ping_failures = 0;
    channel_confirm_capable = channel_confirmed = true; atomic_set(&channel_found, true);
    server_time_synced = true;
    assert(host_receiver_restart() == 1);
    assert(channel_wait_normal && !atomic_get(&channel_found) && !channel_confirmed);
    assert(!server_time_synced && tdma_resets == 1);

    /* The old epoch must not authorize data or substitute for a fresh,
     * counter-matched channel confirmation after the receiver clock reset. */
    assert(esb_channel_search_poll(false));
    assert(last_probe[7] == ESB_PING_FLAG_CHANNEL_CONFIRM);
    esb_wake_pending = false;
    dedicated_packet(85); assert(!accept_pong() && atomic_get(&channel_redirect_pending));
    assert(esb_wake_pending && channel_wait_normal && !atomic_get(&channel_found) && !schedule_updates);

    reset(84);
    epoch = previous_epoch;
    ping_failures = 0;
    channel_confirm_capable = channel_confirmed = true;
    server_time_synced = true;
    assert(host_receiver_restart() == 1);
    assert(esb_channel_search_poll(false));
    dedicated_packet(84); assert(accept_pong() && channel_confirmed);
    record_ping_admission(ping_counter);
    normal_packet(0, 1); rx_payload.data[11] = previous_epoch; packet_crc();
    assert(accept_pong());
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(schedule_updates == 1 && epoch == previous_epoch);
    assert(channel_wait_normal && !atomic_get(&channel_found)); /* no modeled time sync */
    record_ping_admission(ping_counter);
    normal_packet(0, 1); rx_payload.data[11] = previous_epoch; packet_crc();
    assert(accept_pong());
    server_time_synced = true; /* Actual clock estimator is a modeled leaf. */
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(atomic_get(&channel_found) && !esb_channel_search_poll(false));
    assert(!channel_wait_normal);
}

static void advertised_channels(void) {
    /* Adjacent-channel decoding is not proof of the tuned physical channel. */
    const uint8_t targets[] = {84, 85, 0, 100};
    for (unsigned i = 0; i < sizeof(targets); ++i) {
        for (unsigned startup = 0; startup < 2; ++startup) {
            uint8_t from = startup ? 85 : 84;
            if (targets[i] == from) continue;
            reset(startup ? 85 : 84);
            if (!startup) storage.rf_channel = 0xff;
            if (startup) {
                ping_failures = 0; channel_wait_normal = true;
                assert(storage.rf_channel == 85);
            }
            visit(from);
            dedicated_packet(targets[i]);
            assert(!accept_pong());
            assert(atomic_get(&channel_redirect_pending) && !atomic_get(&channel_found));
            assert(!schedule_updates && !writes && !address_writes && radio_channel == from);
            unsigned before = changes;
            ota_active = true;
            assert(!esb_channel_search_poll(false));
            assert(changes == before && !writes && radio_channel == from);
            ota_active = false;
            record_ping_admission(ping_counter); dedicated_packet(targets[i]);
            assert(!accept_pong() && atomic_get(&channel_redirect_pending));
            idle = false;
            assert(esb_channel_search_poll(false));
            assert(changes == before && !writes);
            idle = true; channel_error = -EIO;
            assert(esb_channel_search_poll(false));
            assert(atomic_get(&channel_redirect_pending) && radio_channel == from && !writes);
            channel_error = 0;
            assert(esb_channel_search_poll(false));
            assert(radio_channel == targets[i] && !atomic_get(&channel_redirect_pending));
            assert(!atomic_get(&channel_found) && !server_time_synced && !writes && !schedule_updates);
            dedicated_packet(targets[i]);
            --rx_payload.data[2]; packet_crc();
            assert(!accept_pong() && !writes);
            confirm_channel(targets[i]);
            assert(storage.rf_channel == (targets[i] == 84 ? 0xff :
                targets[i] == 0 ? 128 : targets[i]));
            assert(writes == (unsigned)(startup || targets[i] != 84) && !address_writes);
        }
    }
    /* Version, reserved bytes, physical range, request and live counter matter. */
    for (unsigned invalid = 0; invalid < 37; ++invalid) {
        reset(85); visit(85); dedicated_packet(84);
        if (invalid < 27) rx_payload.data[8] = 101 + invalid;
        else if (invalid == 27) rx_payload.data[9] = 2;
        else if (invalid == 28) ++rx_payload.data[1];
        else if (invalid == 29) --rx_payload.data[2];
        else if (invalid == 30) ping_pending = false;
        else if (invalid == 31) rx_payload.length = 12;
        else if (invalid == 32) rx_payload.data[10] = 1;
        else if (invalid == 33) rx_payload.data[11] = 1;
        else if (invalid == 34) rx_payload.data[9] = 0;
        else if (invalid == 35) ping_channel_confirm_sent = false;
        packet_crc();
        if (invalid == 36) rx_payload.data[12] ^= 1;
        assert(!accept_pong());
        assert(!atomic_get(&channel_redirect_pending) && !atomic_get(&channel_found) && !atomic_get(&channel_heard));
        assert(!channel_legacy_peer && !channel_confirm_capable && !channel_confirmed);
        assert(radio_channel == 85 && !writes && !address_writes && !schedule_updates);
    }
    unsigned valid = 0;
    for (unsigned total = 1; total <= 16; ++total) {
        for (unsigned slot = 0; slot < total; ++slot) {
            reset(84); visit(84); dedicated_packet(84);
            assert(accept_pong());
            record_ping_admission(ping_counter); normal_packet(slot, total);
            assert(accept_pong()); server_time_synced = true;
            receive_schedule(ESB_PONG_FLAG_NORMAL);
            assert(atomic_get(&channel_found) && schedule_updates == 1);
            assert(scheduled_slot == slot && scheduled_total == total);
            ++valid;
        }
    }
    assert(valid == 136);
    reset(84); visit(84); dedicated_packet(84); assert(accept_pong());
    record_ping_admission(ping_counter); normal_packet(0xff, 0);
    assert(accept_pong()); server_time_synced = true;
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(!atomic_get(&channel_found) && !schedule_updates && !writes);
}

static void proof_during_channel_hold(void) {
    for (unsigned mode = 0; mode < 3; ++mode) {
        reset(84); storage.rf_channel = 0xff;
        ping_failures = 0; channel_wait_normal = true;
        ota_active = mode == 1; atomic_set(&ota_rx_head, mode == 2);
        record_ping_admission(ping_counter);
        assert(!esb_channel_search_poll(mode == 0));
        assert(ping_pending && channel_wait_normal);
        assert(!changes && !tx_flushes && !rx_flushes && !writes);
        dedicated_packet(84);
        assert(accept_pong() && channel_confirmed);
        record_ping_admission(ping_counter); normal_packet(0, 1);
        assert(accept_pong()); server_time_synced = true;
        receive_schedule(ESB_PONG_FLAG_NORMAL); assert(atomic_get(&channel_found));
        assert(!esb_channel_search_poll(mode == 0));
        assert(!channel_wait_normal && !channel_search && !atomic_get(&channel_found));
        assert(!changes && !tx_flushes && !rx_flushes && !writes);
        /* Once proof finishes, ordinary control PONGs are admitted despite
         * suppression; the owner can execute UNSUPPRESS or OTA ABORT. */
        record_ping_admission(ping_counter); normal_packet(0, 1);
        rx_payload.data[7] = ESB_PONG_FLAG_OTA_UNSUPPRESS;
        packet_crc();
        assert(accept_pong());

        reset(85); ping_failures = 0; channel_wait_normal = true;
        ota_active = mode == 1; atomic_set(&ota_rx_head, mode == 2);
        record_ping_admission(ping_counter); dedicated_packet(84);
        assert(!accept_pong() && atomic_get(&channel_redirect_pending));
        assert(!esb_channel_search_poll(mode == 0));
        assert(radio_channel == 85 && channel_wait_normal && !atomic_get(&channel_found));
        assert(!changes && !tx_flushes && !rx_flushes && !writes);
    }
    /* User-selected physical84 is not an automatic migration. */
    reset(84); ping_failures = 0; channel_wait_normal = true;
    assert(storage.rf_channel == 84);
    confirm_channel(84);
    assert(storage.rf_channel == 84 && !writes);
    /* Reconnect on that same custom channel keeps the explicit selection. */
    ping_failures = 3; visit(84); confirm_channel(84);
    assert(storage.rf_channel == 84 && !writes);
}

#if CONFIG_CONNECTION_OVER_HID
static void reset_pair_boot(void) {
    reset(84);
    memset(paired_addr, 0, sizeof(paired_addr));
    esb_conn_state = ESB_ST_PAIRING;
    esb_initialized = false;
    pair_target = 0xff;
    registered_at = -1;
    pair_probe_limit = 1;
}

static void radio_timeout(void) {
    reset_pair_boot();
    status_state = SYS_STATUS_PLUGGED;
    expire_discovery = true;
    pair_probe_limit = 2;
    poll_pair(now - 1000);
    assert(esb_conn_state == ESB_ST_SUSPENDED && !esb_initialized && !clock_status);
    assert(!pairing_search_active && !pair_ack_pending && !off_requests && !esb_radio_lock);
    assert(pair_payload_writes == 3 && disables == 1);
    for (int i = 0; i < 30; ++i) poll_pair(0);
    assert(pair_payload_writes == 3 && disables == 1 && !esb_initialized);
    set_status(SYS_STATUS_PLUGGED, false);
    poll_pair(0);
    assert(pair_payload_writes == 6 && !off_requests && !address_writes);

    enum { UNPLUG, DISABLE, ENABLE, REPAIR, BATTERY, LATE_PONG };
    for (int action = UNPLUG; action <= LATE_PONG; ++action) {
        reset(84);
        memcpy(paired_addr, storage.paired_addr, sizeof(paired_addr));
        status_state = SYS_STATUS_PLUGGED | SYS_STATUS_SENSOR_ERROR;
        esb_conn_state = ESB_ST_RECOVERING;
        connection_error_start_time = now;
        ping_failures = TX_ERROR_THRESHOLD;
        ping_pending = false;
        now += CONFIG_CONNECTION_TIMEOUT_DELAY;
        assert(esb_idle_wait_ms(0) == 1);
        ping_pending = clock_status = true;
        poll_loss();
        assert(esb_ready() && !off_requests);
        ++now;
        ping_pending = false;
        assert(esb_idle_wait_ms(0) > 0);
        ping_pending = true;
        const enum sys_status vetoes[] = {SYS_STATUS_SERIAL_ACTIVE, SYS_STATUS_USB_CONNECTED,
                                          SYS_STATUS_CALIBRATION_RUNNING};
        for (unsigned i = 0; i < sizeof(vetoes) / sizeof(vetoes[0]); ++i) {
            set_status(vetoes[i], true);
            poll_loss();
            assert(esb_ready() && !off_requests);
            set_status(vetoes[i], false);
        }
        bool *holds[] = {&ota_active, &suppress_ota, &collecting, &batch_active, &testing};
        for (unsigned i = 0; i < sizeof(holds) / sizeof(holds[0]); ++i) {
            *holds[i] = true;
            poll_loss();
            assert(esb_ready() && !off_requests);
            *holds[i] = false;
        }
        atomic_set(&ota_rx_head, 1);
        poll_loss();
        assert(esb_ready() && !off_requests);
        atomic_set(&ota_rx_tail, 1);
        if (action == LATE_PONG) {
            channel_confirmed = true;
            record_ping_admission(ping_counter);
            pong_after_clock_read = true;
            poll_loss();
            assert(delivered_pongs == 1 && esb_ready() && !off_requests && !disables);
            assert(!ping_failures && !connection_error_start_time);
            continue;
        }
        if (action == BATTERY) {
            set_status(SYS_STATUS_PLUGGED, false);
            relay_wakes = 0;
            poll_loss();
            poll_loss();
            assert(shutdown_requested && off_requests == 1 && !disables && relay_wakes == 1);
            continue;
        }
        poll_loss();
        assert(!esb_ready() && !esb_initialized && !clock_status && !ping_pending);
        assert(!ping_failures && !connection_error_start_time && !off_requests);
        assert(status_state == (SYS_STATUS_PLUGGED | SYS_STATUS_SENSOR_ERROR));
        struct led_connection_facts facts = {0};
        esb_led_connection_facts(&facts);
        assert(facts.paired && !facts.radio_required && !facts.pairing);
        assert(esb_reinitialize() == 0);
        for (int i = 0; i < 30; ++i) {
            poll_loss();
            poll_pair(0);
            assert(!esb_channel_search_poll(false));
        }
        assert(!esb_initialized && !probes && !pair_payload_writes && disables == 1);
        if (action == DISABLE) assert(!esb_user_set_enabled(false));
        if (action == ENABLE) assert(!esb_user_set_enabled(true));
        if (action == REPAIR) {
            assert(!esb_user_pair());
            pair_probe_limit = 1;
            poll_pair(0);
            assert(pair_payload_writes == 3 && !paired_addr[0]);
            continue;
        }
        if (action != ENABLE) set_status(SYS_STATUS_PLUGGED, false);
        poll_pair(0);
        if (action == DISABLE) {
            assert(!esb_initialized && radio_user_disabled && !off_requests);
            continue;
        }
        assert(esb_ready() && !pair_payload_writes && !off_requests && !address_writes);
        assert(!memcmp(paired_addr, storage.paired_addr, sizeof(paired_addr)));
        assert(!connection_error_start_time && !ping_failures && !esb_radio_lock);
    }
}

static void pairing_user_intent(void) {
    for (unsigned after_restore = 0; after_restore < 2; ++after_restore) {
        reset_pair_boot();
        if (after_restore) {
            restore_pair();
            radio_init_error = -EIO;
            poll_pair(now);
            assert(!esb_initialized && esb_conn_state == ESB_ST_PAIRING && paired_addr[0] == 0x5a);
            radio_init_error = 0;
            poll_pair(now);
            assert(esb_initialized && esb_conn_state == ESB_ST_PAIRED && !pair_payload_writes);
        }
        assert(esb_user_pair() == 0);
        uint32_t request = pairing_request;
        assert(request && !paired_addr[0] && !address_writes);
        assert(storage.paired_addr[0] == 0x5a);
        if (!after_restore) restore_pair();
        radio_user_disabled = true;
        poll_pair(now);
        assert(pairing_request == request && !paired_addr[0] && !pair_payload_writes);
        radio_user_disabled = false;
        poll_pair(now);
        assert(!pairing_request && pair_payload_writes == 3 && !address_writes);
        assert(storage.paired_addr[0] == 0x5a);
    }

    for (unsigned after_restore = 0; after_restore < 2; ++after_restore) {
        reset_pair_boot();
        if (after_restore) restore_pair();
        assert(esb_user_pair() == 0 && pairing_request);
        assert(esb_clear_pair() == 0);
        if (!after_restore) restore_pair();
        assert(!pairing_request && address_writes == 1);
        const uint8_t empty[8] = {0};
        assert(memcmp(storage.paired_addr, empty, sizeof(empty)) == 0);
        assert(memcmp(paired_addr, empty, sizeof(empty)) == 0);
        poll_pair(now - 1000);
        assert(!esb_initialized && !pair_payload_writes);
        set_status(SYS_STATUS_USB_CONNECTED, false);
        poll_pair(now - 750);
        assert(!pair_payload_writes);
        poll_pair(now - 751);
        assert(pair_payload_writes == 3);
    }

    reset_pair_boot();
    assert(esb_user_pair() == 0 && pairing_request);
    pair_payload_fail_step = 0;
    clear_at_pair_retry = true;
    poll_pair(now);
    assert(!clear_at_pair_retry && !pairing_search_active && !pair_ack_pending);
    assert(!esb_initialized && !pairing_request && address_writes == 1);
    poll_pair(now - 1000);
    assert(pair_payload_writes == 1 && !esb_radio_lock);

    reset_pair_boot();
    assert(esb_user_pair() == 0 && pairing_request);
    uint8_t checksum = crc8_ccitt(0x07, (const uint8_t *)NRF_FICR->DEVICEADDR, 6);
    uint64_t set_address = 0x123456789abc0700ULL | (checksum ? checksum : 8);
    assert(esb_set_pair(set_address ^ 1) == -EINVAL && pairing_request && !address_writes);
    assert(esb_set_pair(set_address) == 0 && !pairing_request && address_writes == 1);
    restore_pair();
    poll_pair(now);
    assert(esb_conn_state == ESB_ST_PAIRED && tracker_id == 7 && !pair_payload_writes);
    assert(memcmp(storage.paired_addr, &set_address, sizeof(set_address)) == 0);
    puts("pairing: retained restore order, USB admission, clear cancellation and manual set PASS");
}
#endif

static void pairing_clock_failure(void) {
    for (unsigned warm = 0; warm < 2; ++warm) {
        reset(84); memset(paired_addr, 0, sizeof(paired_addr));
        pair_ack_pending = false;
        pair_target = 0xff; registered_at = -1;
        clock_status = warm;
        /* The warm case models ownership changing before start acquires it. */
        clock_start_error = -EIO;
        unsigned failures = led_test_events[LED_FAILED];
        start_discovery();
        assert(clock_start_calls == 1);
        assert(pair_payload_writes == 0 && !pair_ack_pending);
        assert(!pairing_search_active && !pair_provisional && !paired_addr[0]);
        assert(!writes && !address_writes && esb_radio_lock == 0);
        assert(atomic_get(&tx_clock_users) == 0);
        assert(led_test_events[LED_FAILED] == failures + 1);
    }
    puts("pairing: clock-start failure stops before radio transmission");
}

static void pairing_clock_send_failure(void) {
    for (unsigned step = 0; step < 2; ++step) {
        reset(84); memset(paired_addr, 0, sizeof(paired_addr));
        pair_ack_pending = false;
        pair_target = 0xff; registered_at = -1; pair_probe_limit = step + 1;
        pair_payload_fail_step = step;
        interrupt_pair_retry = true;
        clock_status = false;
        start_discovery();
        assert(pair_retry_attempts == 1 && pair_retry_stops == 1);
        assert(pair_retry_ack_cleared == 1 && pair_payload_writes == step + 4);
        assert(pair_probe_count == step + 1 && clock_start_calls == 2 && clock_cold_starts == 2);
        assert(atomic_get(&tx_clock_users) == 0 && esb_radio_lock == 0);
        assert(!pairing_search_active && !pair_provisional && !paired_addr[0]);
        clocks_stop();
        assert(!clock_status);
    }
    puts("pairing: failed sends release clock before retry");
}

static void pairing_clock_interleavings(void) {
    reset(84); memset(paired_addr, 0, sizeof(paired_addr));
    pair_target = 0xff; registered_at = -1; pair_probe_limit = 1;
    clock_status = false;
    interrupt_pair_prepare = interrupt_pair_sleep = true;
    start_discovery();
    assert(pair_payload_writes == 3 && pair_probe_count == 1);
    assert(pair_stop_attempts == 3 && pair_guarded_stops == 3);
    assert(pair_sleep_attempts == 3 && pair_sleep_guarded == 3);
    assert(clock_start_calls == 1 && clock_cold_starts == 1);
    assert(atomic_get(&tx_clock_users) == 0 && esb_radio_lock == 0);
    assert(!pairing_search_active && !pair_provisional && !paired_addr[0]);
    clocks_stop();
    assert(!clock_status);
    puts("pairing: active burst retains clock across sends and waits");
}

static void provisional_pairing(void) {
    const uint8_t targets[] = {0, 84, 100};
    for (unsigned i = 0; i < sizeof(targets); ++i) {
        reset(85); memset(paired_addr, 0, sizeof(paired_addr));
        pair_target = 85; registered_at = -1;
        unsigned successes = led_test_events[LED_SUCCESS];
        start_discovery();
        assert(pair_ack_at >= 0 && now >= pair_ack_at && now - pair_ack_at < 200);
        assert(pair_provisional && pairing_search_active);
        assert(paired_addr[1] == 3 && esb_conn_state == ESB_ST_PAIRED);
        assert(!writes && !address_writes && led_test_events[LED_SUCCESS] == successes);
        struct led_connection_facts facts = {0};
        esb_led_connection_facts(&facts);
        assert(facts.pairing && !facts.paired);
        for (unsigned j = 2; j < 8; ++j) assert(paired_addr[j] == 0x77);
        for (unsigned j = 0; j < 8; ++j) assert(storage.paired_addr[j] == 0x5a);
        visit(85); dedicated_packet(targets[i]);
        assert(!accept_pong() && atomic_get(&channel_redirect_pending));
        assert(esb_channel_search_poll(false));
        assert(radio_channel == targets[i] && !writes && !address_writes);
        record_ping_admission(ping_counter); normal_packet(0, 1);
        assert(!accept_pong());
        assert(esb_channel_search_poll(false));
        assert(!writes && !address_writes && led_test_events[LED_SUCCESS] == successes);
        confirm_channel(targets[i]);
        assert(!pair_provisional && !pairing_search_active);
        assert(address_writes == 1 && writes == 1);
        assert(memcmp(storage.paired_addr, paired_addr, 8) == 0);
        assert(led_test_events[LED_SUCCESS] == successes + 1);
        esb_led_connection_facts(&facts);
        assert(facts.paired && !facts.pairing);
    }
    for (unsigned timeout = 0; timeout < 2; ++timeout) {
        reset(85); memset(paired_addr, 0, sizeof(paired_addr));
        pair_target = 85; registered_at = -1;
        unsigned successes = led_test_events[LED_SUCCESS];
        start_discovery(); assert(pair_provisional);
        if (timeout) {
            now = pair_confirm_deadline;
            (void)esb_channel_search_poll(false);
        } else {
            esb_deinitialize();
        }
        assert(!pair_provisional && !paired_addr[0] && !esb_initialized);
        assert(!writes && !address_writes && storage.rf_channel == 85);
        for (unsigned j = 0; j < 8; ++j) assert(storage.paired_addr[j] == 0x5a);
        assert(led_test_events[LED_SUCCESS] == successes);
    }
    reset(85); memset(paired_addr, 0, sizeof(paired_addr));
    pair_target = 85; registered_at = -1; cancel_pair_after_ack = true;
    unsigned prior_successes = led_test_events[LED_SUCCESS];
    start_discovery();
    assert(!cancel_pair_after_ack && !paired_addr[0] && !pair_provisional);
    assert(!esb_initialized && !writes && !address_writes && storage.rf_channel == 85);
    assert(led_test_events[LED_SUCCESS] == prior_successes);
    for (unsigned j = 0; j < 8; ++j) assert(storage.paired_addr[j] == 0x5a);
    reset(85); memset(paired_addr, 0, sizeof(paired_addr));
    pair_target = 85; registered_at = -1;
    unsigned successes = led_test_events[LED_SUCCESS], partials = led_test_events[LED_PARTIAL];
    start_discovery(); visit(85);
    persistence_error = -EIO; confirm_channel(85);
    assert(led_test_events[LED_PARTIAL] == partials + 1);
    assert(led_test_events[LED_SUCCESS] == successes);
    for (unsigned j = 0; j < 8; ++j) assert(storage.paired_addr[j] == 0x5a);
}

static void legacy_compatibility(void) {
    const uint8_t replies[] = {ESB_PONG_FLAG_NORMAL, ESB_PONG_FLAG_OTA_QUERY_INFO,
        ESB_PONG_FLAG_DATA_COLLECT_METADATA, ESB_PONG_FLAG_TEST_MODE_ON};
    for (unsigned i = 0; i < sizeof(replies); ++i) {
        reset(84); storage.rf_channel = 0xff; visit(86);
        assert(ping_channel_confirm_sent);
        normal_packet(0, 1); rx_payload.data[7] = replies[i]; packet_crc();
        assert(accept_pong() && channel_legacy_peer && !channel_confirmed);
        assert(!atomic_get(&channel_found) && !writes && !address_writes);
        assert(!(esb_get_ping_ack_flag() & ESB_PING_FLAG_CHANNEL_CONFIRM));
        record_ping_admission(ping_counter); normal_packet(0, 1);
        assert(accept_pong()); server_time_synced = true;
        receive_schedule(ESB_PONG_FLAG_NORMAL);
        assert(atomic_get(&channel_found) && !esb_channel_search_poll(false));
        assert(radio_channel == 86 && storage.rf_channel == 0xff && !writes);
        /* A later recovery probes again, so a receiver upgrade is discovered. */
        ping_failures = 3; visit(86);
        assert(ping_channel_confirm_sent && !channel_legacy_peer);
        dedicated_packet(84); assert(!accept_pong() && channel_confirm_capable);
        assert(esb_channel_search_poll(false) && radio_channel == 84);
        /* A known new receiver can never be silently downgraded by NORMAL. */
        normal_packet(0, 1);
        assert(!accept_pong() && !channel_legacy_peer && !atomic_get(&channel_found));
        confirm_channel(84);
        assert(storage.rf_channel == 0xff && !writes);
    }
    reset(84); visit(86);
    normal_packet(0, 1); ping_channel_confirm_sent = false;
    assert(!accept_pong() && !channel_legacy_peer);
    reset(84); visit(86);
    normal_packet(0, 1); rx_payload.data[7] = 0x7f; packet_crc();
    assert(!accept_pong() && !channel_legacy_peer);
    now += get_ping_interval_ms(); maintenance_timeout();
    assert(!channel_legacy_peer); /* Silence is never capability evidence. */
    reset(84); ping_failures = 0; channel_wait_normal = true;
    record_ping_admission(ping_counter); normal_packet(0, 1);
    assert(accept_pong()); server_time_synced = true;
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(!esb_channel_search_poll(false) && storage.rf_channel == 84 && !writes);
    /* Eight-byte legacy pairing identity commits only after valid NORMAL. */
    reset(84); memset(paired_addr, 0, sizeof(paired_addr));
    pair_target = 86; registered_at = -1;
    start_discovery(); assert(pair_provisional && !address_writes && !writes);
    visit(86);
    normal_packet(0, 1); rx_payload.data[7] = ESB_PONG_FLAG_OTA_QUERY_INFO; packet_crc();
    assert(accept_pong() && channel_legacy_peer);
    assert(!address_writes && !writes);
    record_ping_admission(ping_counter); normal_packet(0, 1);
    assert(accept_pong()); server_time_synced = true;
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    assert(!esb_channel_search_poll(false));
    assert(!pair_provisional && address_writes == 1 && !writes && storage.rf_channel == 84);
    assert(memcmp(storage.paired_addr, paired_addr, 8) == 0);
}

/* A running profile-0 member told of a staged 0->1 switch keeps sending on its
 * current layout until activation. Before this, every own PONG in the 3.5 s
 * announcement marked the layout stale and the fleet's uplink stopped. */
static void staged_profile_keeps_layout(void) {
    struct {
        uint8_t tuple_epoch, pending_epoch; bool stale_before, wait_normal, keep;
    } cases[] = {
        {41, 42, false, false, true},  /* staged 0->1: keep the current layout */
        {42, 42, false, false, false}, /* running-profile join announcement */
        {40, 42, false, false, false}, /* tuple names a layout we do not run */
        {41, 42, true, false, false},  /* already stale stays stale */
        {41, 42, false, true, false},  /* acquisition is unchanged */
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        reset(84); ping_failures = 0; server_time_synced = true;
        epoch = 41; layout_stale = cases[i].stale_before;
        channel_wait_normal = cases[i].wait_normal;
        layout_confirm_seen = false;
        normal_packet(2, 11); rx_payload.data[11] = cases[i].tuple_epoch; packet_crc();
        own_trailer = (struct relay_pong_trailer){.epoch = cases[i].tuple_epoch,
            .member_mask = 0x7ff, .pending = true,
            .pending_epoch = cases[i].pending_epoch,
            .pending_total = relay_geometry_code(11, 5), .pending_slot_ticks = 16,
            .pending_member_mask = 0x7ff, .activation_units = 100};
        own_trailer_valid = true;
        unsigned updates = schedule_updates;
        receive_schedule(ESB_PONG_FLAG_NORMAL);
        assert(layout_stale == !cases[i].keep);
        assert(layout_confirm_seen == cases[i].keep);
        assert(schedule_updates == updates && epoch == 41);
    }
    own_trailer_valid = false; layout_stale = false;
    puts("channels: staged 0->1 switch keeps the profile-0 layout until activation PASS");
}

static void join_running_private_profile(void) {
    reset(85);
    visit(84);
    dedicated_packet(84);
    assert(accept_pong() && channel_confirmed);
    assert(channel_wait_normal && !atomic_get(&channel_found));
    record_ping_admission(ping_counter);
    normal_packet(0xff, 0);
    relay_put_be32(&rx_payload.data[3], (uint32_t)now);
    packet_crc();
    struct relay_pong_trailer trailer = {
        .pending = true, .pending_epoch = 42,
        .pending_total = relay_geometry_code(11, 5), .pending_slot_ticks = 16,
        .pending_member_mask = 0x7ff, .activation_units = 1,
    };
    rx_payload.length += relay_trailer_encode(rx_payload.data + ESB_PONG_LEN, &trailer);
    assert(accept_pong());
    assert(relay_trailer_decode_len(rx_payload.data + ESB_PONG_LEN,
        rx_payload.length - ESB_PONG_LEN, &own_trailer));
    own_trailer_valid = true;
    server_time_synced = true; /* Successful PONG timing sample. */
    receive_schedule(ESB_PONG_FLAG_NORMAL);
    own_trailer_valid = false;
    assert(private_staged && atomic_get(&channel_found) && channel_wait_normal);
    now += RELAY_ACTIVATION_UNIT_TICKS; /* A different owner sees activation before search polls. */
    assert(tdma_profile_get() && epoch == 42);
    unsigned previous_probes = probes;
    assert(!esb_channel_search_poll(false));
    assert(!channel_wait_normal && !channel_search && !atomic_get(&channel_found));
    assert(!esb_channel_search_poll(false) && probes == previous_probes);
    assert(writes == 1 && storage.rf_channel == ESB_RF_CHANNEL_DEFAULT);

    /* Turning the radio off with another private layout queued must not
     * resurrect either schedule when a later session gets clock sync. */
    trailer.pending_epoch = 43;
    esb_stage_from_trailer(&trailer, (uint32_t)now);
    assert(tdma_profile_get() && private_staged);
    esb_deinitialize();
    assert(!esb_initialized && !control_seen && !layout_confirm_seen);
    assert(storage.rf_channel == ESB_RF_CHANNEL_DEFAULT);
    server_time_synced = true;
    now += RELAY_ACTIVATION_UNIT_TICKS;
    assert(!tdma_profile_get() && !private_staged);

    esb_initialize(true);
    channel_wait_normal = false;
    channel_confirmed = true;
    esb_stage_from_trailer(&trailer, (uint32_t)now);
    now += RELAY_ACTIVATION_UNIT_TICKS;
    assert(tdma_profile_get());

    /* A queued redirect is still owned by the idle connection producer. */
    channel_confirmed = false;
    record_ping_admission(ping_counter);
    dedicated_packet(86);
    assert(!accept_pong() && atomic_get(&channel_redirect_pending));
    idle = false;
    assert(esb_channel_search_poll(false) && radio_channel == 84 && tdma_profile_get());
    idle = true;
    assert(esb_channel_search_poll(false) && radio_channel == 86 && !tdma_profile_get());
    assert(!atomic_get(&channel_redirect_pending) && channel_wait_normal);
}

static void ota_status_abort(void) {
    for (unsigned pending = 0; pending < 2; ++pending) {
        for (unsigned invalid = 0; invalid < 5; ++invalid) {
            reset(85); channel_wait_normal = true; ota_active = true;
            ping_pending = pending; ping_ctr_sent = 91;
            ping_success_streak = 2; server_time_synced = true;
            normal_packet(0, 1); rx_payload.data[2] = 0;
            rx_payload.data[7] = ESB_PONG_FLAG_OTA_ABORT;
            if (invalid == 1) ++rx_payload.data[1];
            if (invalid == 2) rx_payload.length = 12;
            if (invalid == 3) rx_payload.data[0] = ESB_PING_TYPE;
            packet_crc();
            if (invalid == 4) rx_payload.data[12] ^= 1;
            uint32_t old_time = own_pong_time;
            int old_status = status_state;
            assert(!accept_pong());
            assert(abort_requests == (invalid == 0));
            assert(ping_pending == pending && ping_failures == 3);
            assert(ping_success_streak == 2 && own_pong_time == old_time && !own_pong_seen);
            assert(server_time_synced && status_state == old_status);
            assert(channel_wait_normal && !atomic_get(&channel_found) && !atomic_get(&channel_heard));
            assert(!channel_confirmed && !channel_confirm_capable && !channel_legacy_peer);
            assert(!writes && !address_writes && !schedule_updates);
        }
    }
    reset(84); record_ping_admission(ping_counter); normal_packet(0, 1);
    rx_payload.data[7] = ESB_PONG_FLAG_OTA_ABORT; packet_crc();
    assert(accept_pong() && !abort_requests && !ping_pending);
}

static void owner_command_arguments(void) {
    const uint8_t flags[] = {ESB_PONG_FLAG_TEST_MODE_ON,
        ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON, ESB_PONG_FLAG_DATA_COLLECT_METADATA};
    const uint8_t expected[][4] = {{0, 250, 0, 0}, {100, 0, 0, 0}, {7, 2, 0x12, 0x34}};
    for (unsigned legacy = 0; legacy < 2; ++legacy) {
        for (unsigned command = 0; command < sizeof(flags); ++command) {
            reset(84); visit(84);
            if (legacy) normal_packet(0, 1); else dedicated_packet(84);
            assert(accept_pong() && channel_wait_normal);
            acked_remote_command = received_remote_command = flags[command];
            metadata_echo_pending = command == 2;
            received_metadata_mask = 7; received_metadata_chunk = 2; received_metadata_token = 0x1234;
            unsigned old_probes = probes;
            now = search_probe_at;
            assert(esb_channel_search_poll(false));
            assert(probes == old_probes + 1 && channel_wait_normal && !atomic_get(&channel_found));
            assert(last_probe[7] == flags[command] && !ping_channel_confirm_sent);
            assert(memcmp(&last_probe[8], expected[command], 4) == 0);
            assert(acked_remote_command == flags[command]);
            assert(metadata_echo_pending == (command == 2));
        }
    }
    reset(84);
    acked_remote_command = received_remote_command = ESB_PONG_FLAG_TEST_MODE_ON;
    metadata_echo_pending = true;
    visit(84);
    const uint8_t zero[4] = {0};
    assert(last_probe[7] == ESB_PING_FLAG_CHANNEL_CONFIRM);
    assert(memcmp(&last_probe[8], zero, 4) == 0);
    dedicated_packet(84); assert(accept_pong());
    assert(acked_remote_command == ESB_PONG_FLAG_TEST_MODE_ON && metadata_echo_pending);
    assert(received_remote_command == ESB_PONG_FLAG_TEST_MODE_ON && !schedule_updates);
}

static void wom_channel_responses(void) {
    reset(84);
    wom_command.cached = wom_command.response_pending = true;
    wom_command.cached_token = 0x1234;
    wom_command.result = ESB_WOM_ENTER;
    wom_command.result_flag = ESB_PING_FLAG_WOM_RESULT;
    visit(84);
    assert(last_probe[7] == ESB_PING_FLAG_CHANNEL_CONFIRM);
    assert(wom_command.response_pending && !wom_command.sent_token);
    dedicated_packet(84);
    assert(accept_pong() && wom_command.response_pending);
    now = search_probe_at;
    assert(esb_channel_search_poll(false));
    assert(last_probe[7] == ESB_PING_FLAG_WOM_RESULT);
    assert(last_probe[8] == 0xff && last_probe[9] == 0xfe);
    assert(last_probe[10] == 0x12 && last_probe[11] == 0x34);
    assert(wom_command.sent_flag == ESB_PING_FLAG_WOM_RESULT);
    assert(wom_command.sent_token == 0x1234);
    /* Responses and the unused 0x2B are never legacy controls: even a valid
     * CRC/counter cannot turn an unproven receiver into a legacy peer. */
    const uint8_t invalid[] = {ESB_PING_FLAG_WOM_RESULT,
        ESB_PING_FLAG_WOM_ERROR, 0x2B};
    for (unsigned i = 0; i < sizeof(invalid); ++i) {
        reset(84); visit(84); normal_packet(0, 1);
        rx_payload.data[7] = invalid[i]; packet_crc();
        assert(!accept_pong() && !channel_legacy_peer && !channel_confirmed);
        assert(!atomic_get(&channel_found) && !own_pong_seen);
    }
    reset(84); visit(84); normal_packet(0, 1);
    assert(ESB_PONG_FLAG_WOM_CONTROL == 0x28);
    rx_payload.data[7] = ESB_PONG_FLAG_WOM_CONTROL;
    rx_payload.data[8] = 0xff;
    rx_payload.data[9] = 0xfe;
    rx_payload.data[10] = 0x12;
    rx_payload.data[11] = 0x34;
    packet_crc();
    assert(accept_pong() && channel_legacy_peer);
    wom_command.requested = wom_command.cached = wom_command.response_pending = true;
    esb_deinitialize();
    assert(!wom_command.requested && !wom_command.cached && !wom_command.response_pending);
}

static void scan_sequences(void) {
    /* Independent policy oracle: preserve preferred order, then remaining evens. */
    const uint8_t order[] = {
        0, 2, 52, 72, 74, 76, 78, 82, 84, 86, 88, 50, 24, 48,
        70, 68, 46, 44, 20, 54, 56, 28, 30,
        6, 8, 10, 12, 14, 16, 18, 32, 34,
        36, 38, 40, 42, 58, 60, 62, 64, 66,
        4, 22, 26, 80, 90, 92, 94, 96, 98, 100,
    };
    assert(sizeof(order) == 51);
    for (unsigned home = 0; home <= 100; ++home) {
        uint8_t expected[52] = {home};
        unsigned count = 1;
        bool seen[101] = {0};
        for (unsigned i = 0; i < sizeof(order); ++i)
            if (order[i] != home) expected[count++] = order[i];
        assert(count == 51 + (home & 1));
        assert(channel_candidate_count(home) == count);
        for (unsigned i = 0; i < count; ++i) {
            uint8_t ch = channel_candidate(home, i);
            assert(ch == expected[i] && ch <= 100 && !seen[ch]);
            assert(!(ch & 1) || (i == 0 && ch == home));
            seen[ch] = true;
        }
        for (unsigned ch = 0; ch <= 100; ++ch)
            assert(seen[ch] == (!(ch & 1) || ch == home));

        /* Observe actual owner PING submissions over two candidate wraps.
         * Every LINK_SEARCH_HOME_EVERY-th probe revisits home (a body over
         * the receiver looks exactly like a channel move); the others walk
         * the candidate list in order. */
        reset(home);
        for (unsigned i = 0; i <= count * 2; ++i) {
            if (i) now = search_deadline;
            unsigned before = probes;
            unsigned index = link_search_step_is_home(i) ? 0
                : link_search_step_candidate(i, count);
            assert(esb_channel_search_poll(false));
            assert(probes == before + 1 && last_probe_channel == expected[index]);
            assert(search_index == index);
        }
        assert(changes == count * 2 && !writes && !address_writes);
        /* OTA freezes the active sweep, including an explicit odd home. */
        ota_active = true; now = search_deadline;
        unsigned old_probes = probes, old_changes = changes;
        uint8_t frozen = radio_channel;
        assert(!esb_channel_search_poll(false));
        assert(probes == old_probes && changes == old_changes && radio_channel == frozen);

        /* Actual discovery sends three bursts per candidate; model no peer
         * and interrupt via the existing lifecycle generation after two wraps. */
        reset(home); memset(paired_addr, 0, sizeof(paired_addr));
        pair_target = 0xff; registered_at = -1;
        pair_probe_limit = (count * 2 + 1) * 3;
        start_discovery();
        assert(pair_probe_count == pair_probe_limit && !pairing_search_active);
        for (unsigned i = 0; i < pair_probe_count; ++i)
            assert(pair_probe_channels[i] == expected[(i / 3) % count]);
        assert(changes == count * 2 && !writes && !address_writes && !pair_provisional);
    }
    puts("channels: actual recovery and pairing, all homes, 51 evens, odd home, two wraps PASS");
}

int main(int argc, char **argv) {
#if CONFIG_CONNECTION_OVER_HID
    if (argc == 2 && strcmp(argv[1], "--pairing") == 0) {
        pairing_user_intent();
        radio_timeout();
        return 0;
    }
#endif
    reset(84); now = 0; ping_history_idx = 0;
    memset(ping_history, 0, sizeof(ping_history));
    record_ping_admission(0);
    assert(ping_history[0].valid && ping_history[0].ping_ticks == 0
        && ping_history[0].ping_ticks_kernel == 0);
    assert(host_ping_history(0) && !host_ping_history(1));
    ping_timeout_races();
    if (getenv("RADIO_EVEN_ONLY")) {
        scan_sequences();
        advertised_channels();
        proof_during_channel_hold();
        puts("channels: odd dedicated redirects and OTA holds PASS");
        return 0;
    }
    trace_warnings = getenv("RADIO_PING_TRACE") != NULL;
    pong_age();
    if (getenv("RADIO_PONG_AGE_ONLY")) return 0;
    cadence();
    warning_lifecycle();
    puts("channels: 120s production-path ping cadence, recovery and suppression PASS");
    if (getenv("RADIO_PING_ONLY")) return 0;
    advertised_channels();
    proof_during_channel_hold();
    legacy_compatibility();
    staged_profile_keeps_layout();
    join_running_private_profile();
    ota_status_abort();
    restart_same_epoch();
    owner_command_arguments();
    scan_sequences();
    const uint8_t destinations[] = {0, 4, 100};
    for (unsigned i = 0; i < sizeof(destinations); ++i) {
        reset(2); visit(destinations[i]);
        dedicated_packet(destinations[i]);
        rx_payload.data[1] = tracker_id + 7;
        rx_payload.data[2] = ping_ctr_sent;
        rx_payload.data[12] = crc8_ccitt(7, rx_payload.data, 12);
        assert(!accept_pong() && channel_search && !atomic_get(&channel_heard));
        rx_payload.data[1] = tracker_id;
        rx_payload.data[2] = ping_ctr_sent - 1;
        rx_payload.data[12] = crc8_ccitt(7, rx_payload.data, 12);
        assert(!accept_pong() && !atomic_get(&channel_heard));
        rx_payload.data[2] = ping_ctr_sent; ping_pending = false;
        rx_payload.data[12] = crc8_ccitt(7, rx_payload.data, 12);
        assert(!accept_pong()); ping_pending = true;
        rx_payload.data[12] ^= 1; assert(!accept_pong());
        rx_payload.data[12] ^= 1;
        rx_payload.length = 12; assert(!accept_pong()); rx_payload.length = 13;
        assert(accept_pong() && atomic_get(&channel_heard));
        record_ping_admission(ping_counter); normal_packet(0xff, 0);
        assert(accept_pong()); server_time_synced = true;
        receive_schedule(ESB_PONG_FLAG_NORMAL); assert(!atomic_get(&channel_found));
        normal_packet(0, 1);
        receive_schedule(ESB_PONG_FLAG_SET_CHANNEL); assert(!atomic_get(&channel_found));
        receive_schedule(ESB_PONG_FLAG_NORMAL); assert(atomic_get(&channel_found));
        assert(!esb_channel_search_poll(false));
        assert(!channel_search && !channel_wait_normal && writes == 1);
        assert(storage.rf_channel == esb_rf_channel_encode(destinations[i]));
        for (unsigned j = 0; j < sizeof(storage.paired_addr); ++j) assert(storage.paired_addr[j] == 0x5a);
        assert(status_state == SYS_STATUS_USB_CONNECTED);
    }
    reset(2); ping_failures = 0; own_pong_time = (uint32_t)now;
    now += 4499; assert(!esb_channel_search_poll(false));
    now += 1; assert(esb_channel_search_poll(false) && channel_search);
    reset(2); visit(2);
    now = search_deadline; inject_late_pong = true;
    assert(esb_channel_search_poll(false));
    assert(!inject_late_pong && !atomic_get(&channel_found) && writes == 0 && radio_channel != 2);
    now = own_pong_time + 301 * get_ping_interval_ms();
    assert(esb_channel_search_poll(false) && ping_failures >= 300);
    reset(2); ota_active = true;
    assert(!esb_channel_search_poll(false) && !channel_search && !probes);
    ota_active = false; assert(!esb_channel_search_poll(true) && !channel_search);
    atomic_set(&ota_rx_head, 1); assert(!esb_channel_search_poll(false) && !channel_search);
    atomic_set(&ota_rx_head, 0); idle = false;
    assert(!esb_channel_search_poll(false) && !channel_search);
    idle = true; visit(4); unsigned old_changes = changes, old_probes = probes;
    ota_active = true; now += 1000;
    assert(!esb_channel_search_poll(false) && changes == old_changes && probes == old_probes);
    ota_active = false; esb_deinitialize();
    assert(!esb_initialized && !channel_search && channel_wait_normal && !atomic_get(&channel_found));
    assert(storage.rf_channel == 2 && writes == 0 && disables == 1);
    pairing_clock_failure();
    pairing_clock_interleavings();
    pairing_clock_send_failure();
    provisional_pairing();
    struct led_connection_facts facts = {0};
    reset(2); memcpy(paired_addr, storage.paired_addr, sizeof(paired_addr));
    esb_conn_state = ESB_ST_PAIRED; ping_failures = 0; own_pong_seen = false;
    status_state = 0; /* Suppressed status alone is not a health witness. */
    esb_led_connection_facts(&facts); assert(!facts.healthy);
    own_pong_seen = true; own_pong_time = (uint32_t)now;
    esb_led_connection_facts(&facts); assert(facts.healthy);
    ota_active = true;
    esb_led_connection_facts(&facts); assert(!facts.healthy);
    ota_active = false;
    channel_wait_normal = true;
    esb_led_connection_facts(&facts); assert(!facts.healthy);
    channel_wait_normal = false; ping_failures = 3;
    esb_led_connection_facts(&facts); assert(!facts.healthy);
    ping_failures = 0; now += 4500;
    esb_led_connection_facts(&facts); assert(!facts.healthy);
    wom_channel_responses();
    puts("channels: exhaustive coverage, strict own probes, NORMAL gate, persistence, OTA and interruption PASS");
    return 0;
}
