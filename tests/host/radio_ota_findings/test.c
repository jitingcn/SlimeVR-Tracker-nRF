#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <setjmp.h>
#include "../led_feedback_stub.h"
#include "../harness/include/atomic.h"
static unsigned irq_depth;
static unsigned irq_lock(void) { return irq_depth++; }
static void irq_unlock(unsigned key) { assert(irq_depth == key + 1); irq_depth = key; }
#define ESB_ST_PAIRING 0
#define LOG_INF(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define LOG_ERR(...) ((void)0)
#define K_FOREVER -1
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ESB_DEFAULT_CONFIG {0}
#define ESB_PROTOCOL_ESB_DPL 1
#define ESB_BITRATE_2MBPS_BLE 4
#define ESB_TXMODE_MANUAL_START 3
#define ESB_MODE_PRX 4
#define CONFIG_RADIO_TX_POWER 0
#define RADIO_RETRANSMIT_DELAY 600
#define RADIO_RF_CHANNEL 80
#define ESB_RF_CHANNEL_DEFAULT 0xff
#define SYS_STATUS_CONNECTION_ERROR 1
struct esb_config {
    int protocol, bitrate, tx_output_power, retransmit_delay, retransmit_count, tx_mode, mode;
    bool selective_auto_ack, use_fast_ramp_up;
    void (*event_handler)(void), (*tx_capture_handler)(void);
};
static void event_handler(void) {}
#if defined(CONFIG_TDMA_DIAGNOSTICS) || defined(CONFIG_CONNECTION_RELAY)
static unsigned capture_live;
#ifdef CONFIG_TDMA_DIAGNOSTICS
static void radio_capture_record(void) {}
static int radio_capture_init(void) { capture_live = 1; return 0; }
#endif
static unsigned capture_teardowns;
static void radio_capture_deinit(void) { capture_live = 0; ++capture_teardowns; }
#ifdef CONFIG_CONNECTION_RELAY
static atomic_t capture_rx_acquired;
static void radio_capture_rx_release(void) { assert(irq_depth); capture_live = 0; }
#endif
#endif
static int esb_radio_lock, lock_depth;
static void k_mutex_lock(int *lock, int timeout) { lock_depth++; }
static void k_mutex_unlock(int *lock) { assert(lock_depth > 0); lock_depth--; }
static bool esb_initialized, own_pong_seen, channel_search, channel_wait_normal, layout_confirm_seen;
static bool receiver_heard_seen, control_seen, relayed_confirm_seen, layout_stale, own_trailer_valid;
static uint8_t control_member_history;
static atomic_t channel_found, channel_heard, channel_redirect_pending;
static bool ping_pending, pair_provisional, pair_ack_pending, pairing_search_active;
static bool channel_confirm_capable, channel_confirmed, channel_legacy_peer, ping_channel_confirm_sent;
static uint8_t paired_addr[8], ping_history[80];
static int esb_conn_state;
static struct led_token pair_feedback;
static uint32_t own_pong_time, radio_session_generation;
static uint32_t control_acquisition_backoff_ms;
static uint8_t radio_channel, base_addr_0[4], base_addr_1[4], addr_prefix[8];
static struct { uint8_t rf_channel; } storage, *const retained = &storage;
static uint8_t esb_rf_channel_decode(uint8_t channel) { return channel; }
static void retained_update(void) {}
static int fail_step, steps, disable_calls;
static bool driver_live, connection_error;
static int step(void) { return ++steps == fail_step ? -EIO : 0; }
static int esb_init(const struct esb_config *config) { int err = step(); driver_live = !err; return err; }
static int esb_set_rf_channel(uint8_t channel) { return step(); }
static int esb_set_base_address_0(uint8_t *address) { return step(); }
static int esb_set_base_address_1(uint8_t *address) { return step(); }
static int esb_set_prefixes(uint8_t *prefix, size_t count) { return step(); }
static void esb_disable(void) { assert(driver_live); driver_live = false; disable_calls++; }
static void set_status(int mask, bool value) { connection_error = value; }
static void esb_clear_time_sync_state(void) {}
static bool esb_wake_pending;
static void esb_signal_wake(void) { esb_wake_pending = true; }
/* Model the raw radio and TDMA leaves, retaining the production session reset. */
static int raw_rx_blocked_depth;
static bool raw_rx_active;
static int esb_raw_rx_quiesce(void) {
    if (raw_rx_active) return -ETIMEDOUT;
    raw_rx_blocked_depth++;
    return 0;
}
static void esb_raw_rx_resume(void) { assert(raw_rx_blocked_depth > 0); raw_rx_blocked_depth--; }
static bool private_profile, private_stage, private_grant;
static void tdma_session_reset(void) {
    assert(irq_depth && raw_rx_blocked_depth);
    private_profile = private_stage = false;
}
static void relay_reset(void) {
    assert(irq_depth && raw_rx_blocked_depth);
    private_grant = false;
}
static int64_t now_ms;
static int64_t k_uptime_get(void) { return now_ms; }
static atomic_t next_ping_deadline_ms;
static bool ready, guarded, test_enabled, test_wake_delay_valid;
static uint32_t window_delay, event_deadline;
static uint64_t test_wake_delay_us;
static bool esb_ready(void) { return ready; }
static bool tdma_ping_wake_delay_ms(uint32_t *delay) { *delay = window_delay; return guarded; }
static bool test_mode_get(void) { return test_enabled; }
static bool connection_get_data_collection(void) { return false; }
static bool connection_get_data_collection_batch(void) { return false; }
static uint64_t k_uptime_ticks(void) { return now_ms * 1000; }
static uint64_t k_ticks_to_us_near64(uint64_t ticks) { return ticks; }
static uint64_t test_rate_delay_us(uint64_t now) { return 1000000; }
static bool esb_ota_is_active(void) { return false; }
static int get_status(int mask) { return 0; }
static uint32_t tracker_events_deadline(uint32_t now) { return event_deadline; }
static int sensor_data_snapshot;
static bool sensor_data_snapshot_m_pending(int *snapshot) { return false; }
static bool sensor_ids_set;
#define ATOMIC_INIT(x) (x)
#define SYS_STATUS_CALIBRATION_RUNNING 32
static uint32_t battery_generation, status_generation, battery_accepted, status_accepted;
static bool sensor_rest_confirmed(void) { return false; }
static bool sensor_manual_mag_collecting(void) { return false; }
static bool connection_get_ota_suppressed(void) { return false; }
#include "../../../src/connection/link_supervision.h"
static enum link_state esb_link_state(void) { return LINK_HEALTHY; }
static int64_t last_mag_time, last_info_time, last_status_time, last_runtime_time;
#define K_NO_WAIT 0
#define K_USEC(us) (us)
#define K_MSEC(ms) ((ms) * 1000)
static int connection_wake_sem;
static int64_t waited_us;
static int k_sem_take(int *sem, int64_t timeout) { waited_us = timeout; return 0; }
#define OTA_FLASH_PAGE_SIZE 4096
#define BOOTLOADER_SETTINGS_ADDR 0xff000
#define BANK_VALID_APP 1
#define BANK_INVALID_APP 0xff
#define MIN(a,b) ((a) < (b) ? (a) : (b))
static int flash_dev;
static uint8_t image[8200];
static int reads, fail_read;
static int flash_read(int dev, uint32_t offset, uint8_t *buffer, size_t length)
{
    if (++reads == fail_read) return -EIO;
    assert(offset + length <= sizeof(image));
    memcpy(buffer, image + offset, length);
    return 0;
}
#if !LEGACY_CRC16
#define CONFIG_SOC_NRF52840 1
#define BUILD_ASSERT(condition, message) _Static_assert(condition, message)
static struct { unsigned CTRL; } mpu;
#define MPU (&mpu)
static bool irq_disabled;
static void __disable_irq(void) { irq_disabled = true; }
static void __DSB(void) {}
static void __ISB(void) {}
static void k_msleep(unsigned ms) { assert(ms == 500); }
#endif
#include "production.inc"
#if !LEGACY_CRC16
static unsigned copy_calls;
static jmp_buf copy_reset;
_Noreturn void ota_flash_copy_from_ram(const struct flash_copy_params *p)
{
    assert(irq_disabled && MPU->CTRL == 0);
    assert(p->src_addr == 0x80000 && p->dst_addr == 0x10000);
    assert(p->size == 4100 && p->page_size == OTA_FLASH_PAGE_SIZE);
    if (bl_settings_prepared) {
        assert(p->settings_addr == BOOTLOADER_SETTINGS_ADDR);
        assert(p->settings_words == sizeof(prepared_bl_settings) / 4);
        assert(memcmp(p->settings_data, &prepared_bl_settings, sizeof(prepared_bl_settings)) == 0);
    } else {
        assert(!p->settings_addr && !p->settings_words);
    }
    copy_calls++;
    longjmp(copy_reset, 1);
}
static void test_copy_launch(bool prepared)
{
    bl_settings_prepared = prepared;
    MPU->CTRL = 1; irq_disabled = false;
    if (setjmp(copy_reset) == 0) {
        esb_ota_flash_copy_and_reset(0x80000, 0x10000, 4100);
        assert(!"copier returned instead of resetting");
    }
}
#endif

static void test_initialization(void)
{
    for (unsigned retained_channel = 0; retained_channel < 2; retained_channel++) {
        storage.rf_channel = retained_channel ? 42 : ESB_RF_CHANNEL_DEFAULT;
        for (int failure = 1; failure <= 5; failure++) {
            fail_step = failure; steps = 0; disable_calls = 0;
            assert(esb_initialize(true) == -EIO);
            assert(!esb_initialized && !driver_live && lock_depth == 0);
            assert(connection_error);
            assert(steps == failure && disable_calls == (failure != 1));
#ifdef CONFIG_TDMA_DIAGNOSTICS
            assert(!capture_live);
#endif
            fail_step = 0; steps = 0;
            esb_wake_pending = false;
            assert(esb_initialize(false) == 0 && esb_wake_pending);
            assert(esb_initialized && driver_live && steps == 5 && lock_depth == 0);
            assert(radio_channel == (retained_channel ? 42 : RADIO_RF_CHANNEL));
            own_pong_seen = layout_confirm_seen = receiver_heard_seen = true;
            control_seen = relayed_confirm_seen = layout_stale = own_trailer_valid = true;
            control_member_history = 1;
            control_acquisition_backoff_ms = 5;
            private_profile = private_stage = private_grant = true;
#if defined(CONFIG_TDMA_DIAGNOSTICS) || defined(CONFIG_CONNECTION_RELAY)
            unsigned prior_teardowns = capture_teardowns;
#endif
#ifdef CONFIG_CONNECTION_RELAY
            capture_live = 1; /* Acquired by a private raw RX window. */
            atomic_set(&capture_rx_acquired, 1);
            raw_rx_active = true;
            esb_deinitialize();
            assert(capture_live && esb_initialized && driver_live && !raw_rx_blocked_depth);
            assert(atomic_get(&capture_rx_acquired));
            assert(capture_teardowns == prior_teardowns);
            assert(own_pong_seen && layout_confirm_seen && control_seen);
            assert(private_profile && private_stage && private_grant);
            raw_rx_active = false;
#endif
            esb_wake_pending = false;
            esb_deinitialize();
            assert(esb_wake_pending);
            assert(!esb_initialized && !driver_live && !lock_depth && !raw_rx_blocked_depth && !irq_depth);
            assert(!own_pong_seen && !layout_confirm_seen && !receiver_heard_seen && !control_seen);
            assert(!relayed_confirm_seen && !layout_stale && !own_trailer_valid && !control_member_history);
            assert(!control_acquisition_backoff_ms);
#ifdef CONFIG_CONNECTION_RELAY
            assert(!atomic_get(&capture_rx_acquired));
#endif
            assert(!private_profile && !private_stage && !private_grant);
            assert(storage.rf_channel == (retained_channel ? 42 : ESB_RF_CHANNEL_DEFAULT));
#if defined(CONFIG_TDMA_DIAGNOSTICS) || defined(CONFIG_CONNECTION_RELAY)
            assert(!capture_live && capture_teardowns == prior_teardowns + 1);
#endif
        }
    }
    steps = 0;
    assert(esb_initialize(true) == 0);
    steps = 0; fail_step = 3;
    assert(esb_initialize(true) == -EIO);
    assert(!driver_live && !esb_initialized && !lock_depth);
}

static void test_deadlines(void)
{
    const int64_t times[] = { 1000, INT64_C(0xffffffff) - 20,
        INT64_C(0x100000000) + 20, INT64_C(0x200000000) + 20 };
    ready = true;
    for (size_t i = 0; i < ARRAY_SIZE(times); i++) {
        now_ms = times[i]; last_status_time = last_runtime_time = now_ms;
        event_deadline = UINT32_MAX;
        next_ping_deadline_ms = (uint32_t)(now_ms + 50);
        assert(connection_next_deadline_ms(now_ms) == now_ms + 50);
        connection_idle_wait(now_ms); assert(waited_us == 50000);
        next_ping_deadline_ms = (uint32_t)(now_ms - 5);
        assert(connection_next_deadline_ms(now_ms) == now_ms - 5);
        connection_idle_wait(now_ms); assert(waited_us == 0);
        next_ping_deadline_ms = (uint32_t)now_ms;
        connection_idle_wait(now_ms); assert(waited_us == 0);
        next_ping_deadline_ms = (uint32_t)(now_ms + 2000);
        assert(connection_next_deadline_ms(now_ms) == now_ms + 1000);
        event_deadline = (uint32_t)(now_ms + 15);
        assert(connection_next_deadline_ms(now_ms) == now_ms + 15);
        event_deadline = UINT32_MAX;
        guarded = true; window_delay = 25;
        assert(connection_next_deadline_ms(now_ms) == now_ms + 25);
        guarded = false;
    }
    /* UINT32_MAX is an event sentinel, not a sentinel for periodic PING. */
    now_ms = INT64_C(0x100000000) - 10;
    last_status_time = last_runtime_time = now_ms;
    next_ping_deadline_ms = UINT32_MAX;
    assert(connection_next_deadline_ms(now_ms) == now_ms + 9);
    ready = false;
    assert(connection_next_deadline_ms(now_ms) == now_ms + 1000);
}

static void test_crc16(void)
{
    uint8_t scratch[OTA_FLASH_PAGE_SIZE];
    /* Find a genuine nonempty FFFF image using an independent bitwise CRC. */
    bool found = false;
    for (unsigned word = 0; word <= 0xffff; word++) {
        uint16_t crc = 0xffff;
        uint8_t bytes[2] = { word >> 8, word };
        for (unsigned b = 0; b < 2; b++) {
            crc ^= (uint16_t)bytes[b] << 8;
            for (unsigned bit = 0; bit < 8; bit++)
                crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
        }
        if (crc == 0xffff) { memcpy(image, bytes, 2); found = true; break; }
    }
    assert(found);
    reads = fail_read = 0;
    assert(esb_ota_flash_prepare_bootloader_settings(0, 2, scratch) == 0);
    assert(bl_settings_prepared && prepared_bl_settings.bank_0_crc == 0xffff);
    assert(prepared_bl_settings.bank_0 == BANK_VALID_APP && prepared_bl_settings.bank_0_size == 2);
    for (int failure = 1; failure <= 2; failure++) {
        reads = 0; fail_read = failure;
        assert(esb_ota_flash_prepare_bootloader_settings(0, 4100, scratch) == -EIO);
        assert(!bl_settings_prepared);
#if !LEGACY_CRC16
        uint16_t result = 0x1234;
        reads = 0;
        assert(esb_ota_flash_compute_crc16_nordic(0, 4100, scratch, &result) == -EIO);
        assert(result == 0x1234);
#endif
    }
    reads = fail_read = 0;
    image[0] = image[1] = 0xff;
    assert(esb_ota_flash_prepare_bootloader_settings(0, 2, scratch) == -EINVAL);
    assert(!bl_settings_prepared);
    memcpy(image, "123456789", 9);
    assert(esb_ota_flash_prepare_bootloader_settings(0, 9, scratch) == 0);
    assert(prepared_bl_settings.bank_0_crc == 0x29b1);
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "init")) test_initialization();
    else if (!strcmp(argv[1], "deadline")) test_deadlines();
    else if (!strcmp(argv[1], "crc16")) test_crc16();
    else {
#if !LEGACY_CRC16
        assert(!strcmp(argv[1], "copy"));
        test_copy_launch(true);
        test_copy_launch(false);
        assert(copy_calls == 2);
#else
        assert(!"unknown regression");
#endif
    }
    puts("radio/OTA regression passed");
    return 0;
}
