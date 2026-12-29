#!/usr/bin/env python3
"""Real snapshot, numerical encoders, transport and bounded connection iterations."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import (
    SourceBundle,
    connection_sources,
    extract_block as block,
    extract_declaration_from_files as declaration,
    extract_define_from_files as define,
    extract_from_files,
    extract_span,
    extract_typedef_from_files,
)
from connection_extract import composite_limit, connection_function, suppression, telemetry

ROOT = Path(os.environ.get("SOURCE_ROOT", Path(__file__).resolve().parents[3]))
HOST = Path(__file__).resolve().parents[1]


def function(source, name):
    return block(source, rf"^(?:static\s+)?(?:const struct sub_packet_desc \*|bool|void|int|uint8_t|uint16_t|uint32_t)\s*{re.escape(name)}\([^;{{]*\)\s*\{{")


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "connection/tracker_events.h"
#include "connection/relay_protocol.h"
#include "connection/tdma.h"
#include "system/test_mode.h"
static bool stream_enabled, stream_granted, stream_clock_held, stream_lost;
static uint32_t stream_target, stream_wait_target;
static uint8_t stream_slot;
static bool (*stream_next_hook)(uint32_t *, bool *);
static bool (*stream_control_hook)(uint32_t);
static void (*stream_wait_hook)(uint32_t), (*stream_send_hook)(size_t);
bool tdma_wait_network_tick(uint32_t t) {
    stream_wait_target=t;
    if (stream_wait_hook) stream_wait_hook(t);
    return true;
}
bool tdma_layout_get(struct tdma_layout *l) {
    *l=(struct tdma_layout){.profile=1,.slot_index=stream_slot,.slot_ticks=RELAY_SLOT_TICKS,.epoch=1};
    return true;
}
uint8_t tdma_profile_get(void) { return stream_enabled; }
bool tdma_is_enabled(void) { return stream_enabled; }
uint16_t tdma_frame_ticks_get(void) { return RELAY_DIRECT_SLOTS * RELAY_SLOT_TICKS; }
bool tdma_stream_next(uint32_t *target, bool *control) {
    if (stream_next_hook) return stream_next_hook(target,control);
    *target=stream_target; *control=false;
    return true;
}
static bool esb_layout_granted(void) { return stream_granted; }
static bool esb_relay_profile_lost(void) { return stream_lost; }
void tdma_profile_drop(void) { stream_enabled=stream_lost=false; }
static int esb_relay_clock(bool enable) { (void)enable; return 0; }
static bool esb_relay_control_window(uint32_t target) {
    assert(stream_control_hook);
    return stream_control_hook(target);
}
static uint32_t esb_relay_acquisition_sleep_ms(bool control_received) {
    (void)control_received;
    return 1U;
}
static bool relay_next_maintenance(uint32_t *t) { (void)t; return false; }
static bool relay_next_repair(uint32_t *t, uint8_t *s) { (void)t; (void)s; return false; }
static int esb_write_maintenance(uint8_t *p) { (void)p; assert(false); return -EINVAL; }
static int esb_write_relay(void) { assert(false); return -EINVAL; }
static void relay_control_serviced(void) {}
#if defined(CONFIG_CONNECTION_RELAY)
static bool relay_native_test_requested;
#endif
static uint32_t k_uptime_get_32(void);
#include "connection/sensor_data_snapshot.h"
#include "util.h"
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define BIT(x) (1U << (x))
#define CLAMP(x, lo, hi) ((x) < (lo) ? (lo) : (x) > (hi) ? (hi) : (x))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define SYS_STATUS_CALIBRATION_RUNNING 32
#define SYS_STATUS_SENSOR_ERROR 4
#define SYS_STATUS_SYSTEM_ERROR 8
#define SVR_STATUS_ERROR 1
#define SVR_STATUS_OK 0
#define CONFIG_CONNECTION_OVER_HID 1
#define SYS_STATUS_CONNECTION_ERROR 1
#define SYS_STATUS_USB_CONNECTED 2
#define LOG_WRN(...) ((void)0)
#define LOG_INF(...) do { if (0) printf(__VA_ARGS__); } while (0)
#define PING_QUEUE_RETRY_MS 10
#define FW_BOARD 7
#define FW_MCU 8
#define BUILD_YEAR 2026
#define BUILD_MONTH 10
#define BUILD_DAY 21
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 2
#define FW_VERSION_PATCH 3
static inline void sys_put_le16(uint16_t value, uint8_t dst[2]) {
    dst[0]=value; dst[1]=value>>8;
}
static inline void sys_put_le32(uint32_t value, uint8_t dst[4]) {
    sys_put_le16(value,dst); sys_put_le16(value>>16,&dst[2]);
}
static bool radio=true, usb=true, test_enabled, ota, error, event_due=true, raw, raw_pending;
static bool batch;
static bool rest, mag_cal, calibrating;
static bool sensor_rest_confirmed(void) { return rest; }
static bool sensor_manual_mag_collecting(void) { return mag_cal; }
#include "connection/link_supervision.h"
static enum link_state esb_link_state(void) { return error ? LINK_LOST : LINK_HEALTHY; }
static bool connection_get_ota_suppressed(void);
static uint32_t battery_generation, status_generation, battery_accepted, status_accepted;
static unsigned irq_depth;
static unsigned irq_lock(void) { return irq_depth++; }
static void irq_unlock(unsigned key) { assert(irq_depth==key+1); irq_depth=key; }
static bool sensor_ids_set;
static sensor_data_snapshot_t sensor_data_snapshot;
static float sensor_last_q[4];
static unsigned publication_wakes;
static void connection_signal_wake(void) { assert(!irq_depth); publication_wakes++; }
static uint8_t tracker_id=2, packet_sequence=19;
static uint8_t batt=60, batt_v=94, sensor_temp=133, imu_id=9, mag_id=10;
static uint8_t tracker_svr_status=11, tracker_status=12;
static bool no_ack=true;
static uint16_t target_tps=128;
static uint32_t now_ms=10000;
static uint64_t clock_us=10000000;
static int64_t last_mag_time=10000, last_info_time=10000, last_status_time=10000, last_runtime_time=10000;
static atomic_t last_mag_sent_ms32 = ATOMIC_INIT(-100);
static unsigned sends, mirrors, selects, completes, raw_calls, ping_calls, sleeps;
static unsigned radio_rotations, hid_rotations, captures;
static uint8_t radio_rotation_types[1024], hid_rotation_types[1024];
static bool completion_success, sent_noack;
static int send_error;
static uint8_t sent[CONFIG_ESB_MAX_PAYLOAD_LENGTH], mirrored[1024][16];
static uint8_t hid_accept_mask=63;
static size_t sent_len;
static void (*radio_hook)(void), (*hid_hook)(void), (*capture_hook)(void);
static void capture_with_hook(sensor_data_snapshot_t *state, sensor_data_capture_t *value) {
    captures++;
    if (capture_hook) { void (*hook)(void)=capture_hook; capture_hook=NULL; hook(); }
    sensor_data_snapshot_capture(state,value);
}
static uint32_t k_uptime_get_32(void) { return now_ms; }
static int64_t k_uptime_get(void) { return now_ms; }
static uint64_t k_uptime_ticks(void) { return clock_us; }
static uint64_t k_ticks_to_us_near64(uint64_t x) { return x; }
static uint64_t power_battery_runtime_us(void) { return UINT64_C(0x123456789abcdef0); }
static int last_sleep_ms, last_sleep_us;
static void k_msleep(int x) { last_sleep_ms=x; sleeps++; }
static void k_usleep(int x) { last_sleep_us=x; sleeps++; }
static bool esb_ready(void) { return radio; }
static bool esb_ota_is_active(void) { return ota; }
/* This fixture covers the direct producer; relay scheduling is exercised in
 * tests/host/relay using its real worker and TDMA admission. */
static size_t relay_diag_build(uint8_t *buf, size_t capacity, uint8_t id) { (void)buf; (void)capacity; (void)id; return 0; }
static bool get_status(int x) {
    return (x & SYS_STATUS_USB_CONNECTED && usb) || (x & SYS_STATUS_CONNECTION_ERROR && error)
        || (x & SYS_STATUS_CALIBRATION_RUNNING && calibrating);
}
bool test_mode_get(void) { return test_enabled; }
static bool rotation_type(uint8_t type) { return type==1 || type==2 || type==4; }
static unsigned wire_body_len(uint8_t type) {
    switch (type) {
    case 0: case 2: return 13;
    case 1: case 4: return 14;
    case 3: return 2;
    case 5: return 8;
    case TRACKER_EVENT_ESB_TYPE: return 15;
    default: assert(!"unknown consumer packet type"); return 0;
    }
}
static void record_radio_rotations(const uint8_t *p, size_t n) {
    if (p[0]==ESB_COMPOSITE_TYPE) {
        size_t pos=3;
        for (unsigned i=0; i<p[2]; ++i) {
            assert(pos<n-1); uint8_t type=p[pos++];
            if (rotation_type(type)) {
                assert(radio_rotations<ARRAY_SIZE(radio_rotation_types));
                radio_rotation_types[radio_rotations++]=type;
            }
            pos+=wire_body_len(type);
        }
        assert(pos==n-1);
    } else if (rotation_type(p[0])) {
        assert(n==17 && radio_rotations<ARRAY_SIZE(radio_rotation_types));
        radio_rotation_types[radio_rotations++]=p[0];
    }
}
static int esb_write(uint8_t *p, bool noack, size_t n) {
    assert(n<=sizeof(sent)); memcpy(sent,p,n); sent_len=n; sent_noack=noack; sends++;
    if (radio_hook) { void (*hook)(void)=radio_hook; radio_hook=NULL; hook(); }
    if (send_error==0) record_radio_rotations(p,n);
    return send_error;
}
struct esb_source_guard { unsigned key; bool active; };
static bool esb_source_begin(struct esb_source_guard *g, uint32_t target) {
 g->active=true;return tdma_wait_network_tick(target-4U);
}
static void esb_source_end(struct esb_source_guard *g) { g->active=false; }
static int esb_source_write(struct esb_source_guard *g,uint8_t *data,size_t len) {
 if (stream_send_hook) stream_send_hook(len);
 esb_source_end(g);return esb_write(data,true,len);
}

static bool hid_write_packet_n(const uint8_t *p) {
    assert(mirrors<ARRAY_SIZE(mirrored)); memcpy(mirrored[mirrors++],p,16);
    if (hid_hook) { void (*hook)(void)=hid_hook; hid_hook=NULL; hook(); }
    bool accepted=(hid_accept_mask & BIT(p[0]))!=0;
    if (accepted && rotation_type(p[0])) {
        assert(hid_rotations<ARRAY_SIZE(hid_rotation_types));
        hid_rotation_types[hid_rotations++]=p[0];
    }
    return accepted;
}
bool tracker_events_select(uint32_t now, uint8_t id, struct tracker_event_tx *out) {
    (void)now; selects++; if(!event_due) return false;
    struct tracker_event e={.nonce=0x12345678,.event_seq=42,.tracker_id=id,.kind=TRACKER_EVENT_KIND_TRACKER_REST,.event=CAL_EVENT_STATE,.phase=TRACKER_REST_REST};
    out->token=91; assert(tracker_event_encode(out->packet,&e)); return true;
}
void tracker_events_complete(uint32_t token, bool success, uint32_t now) {
    assert(token==91 && now==now_ms); completes++; completion_success=success;
}
static atomic_t next_ping_deadline_ms=20000, ping_resync_requested, ping_server_phase_aligned=1;
static uint32_t ping_aligned_interval_ms=1000;
static struct { atomic_t due, attempts, queue_ok, queue_fail, retry_deferred; } ping_sched_stats;
static void atomic_inc(atomic_t *v) { __atomic_fetch_add(v,1,__ATOMIC_SEQ_CST); }
static bool atomic_cas(atomic_t *v,int a,int b) { return __atomic_compare_exchange_n(v,&a,b,false,__ATOMIC_SEQ_CST,__ATOMIC_SEQ_CST); }
#define HOST_PING_PERIOD_MS 1000U
static uint32_t first_ping_window_ms, last_ping_attempt_ms;
static uint32_t get_ping_interval_ms(void) { return HOST_PING_PERIOD_MS; }
bool tdma_ping_wake_delay_ms(uint32_t *delay) {
    if (!first_ping_window_ms) return false;
    if (now_ms < first_ping_window_ms) {
        *delay=first_ping_window_ms-now_ms;
    } else {
        *delay=(HOST_PING_PERIOD_MS-(now_ms-first_ping_window_ms)%HOST_PING_PERIOD_MS)%HOST_PING_PERIOD_MS;
        if (!*delay && last_ping_attempt_ms==now_ms) *delay=HOST_PING_PERIOD_MS;
    }
    return true;
}
static bool tdma_stalled;
bool tdma_admission_stalled(void) { return tdma_stalled; }
static uint32_t ping_server_phase_delay_ms(uint32_t x) { (void)x; return 0; }
static uint8_t connection_get_id(void) { return tracker_id; }
static uint8_t esb_get_ping_ack_flag(void) { return 0; }
static void esb_get_ping_request_data(uint8_t p[4]) { memset(p,0,4); }
static int esb_write_ping(uint8_t *p,bool force) {
    (void)force;
    assert(p[0]==ESB_PING_TYPE && p[1]==tracker_id);
    last_ping_attempt_ms=now_ms; ping_calls++;
    return send_error;
}
static void ping_stats_attempt(uint32_t n) { (void)n; }
static uint32_t ping_next_periodic_deadline(uint32_t p,uint32_t n,uint32_t i) { (void)p;return n+i; }
static unsigned ota_polls;
static void esb_ota_periodic_status(void) { ota_polls++; }
static bool connection_get_data_collection(void) { return raw; }
static bool connection_get_data_collection_batch(void) { return batch; }
static bool connection_raw_collection_active(void) { return raw || batch; }
static bool connection_process_raw_data(void) { raw_calls++; return raw_pending; }
static bool searching;
static bool esb_channel_search_poll(bool blocked) { (void)blocked; return searching; }
uint16_t test_mode_get_target_tps(void) { return target_tps; }
static void connection_idle_wait(int64_t x) { (void)x; }
'''

TESTS = r'''
static void set_clock(uint64_t us) { clock_us=us; now_ms=us/1000; }
static void publish_a(void) {
    const float q[]={0.5f,0.5f,-0.5f,0.5f}, a[]={1.25f,-2.5f,0.125f};
    sensor_data_snapshot_publish_qa(&sensor_data_snapshot,q,a,true,k_uptime_get_32());
}
static void publish_zero(void) {
    const float q[]={1,0,0,0}, a[]={0,0,0};
    sensor_data_snapshot_publish_qa(&sensor_data_snapshot,q,a,true,k_uptime_get_32());
}
static void publish_m(void) {
    const float m[]={0.25f,-0.5f,1.5f};
    sensor_data_snapshot_publish_m(&sensor_data_snapshot,m);
}
static void publish_m_b(void) {
    const float m[]={2,3,4}; sensor_data_snapshot_publish_m(&sensor_data_snapshot,m);
}
static sensor_data_capture_t capture(void) {
    sensor_data_capture_t value; sensor_data_snapshot_capture(&sensor_data_snapshot,&value); return value;
}
static bool qa_pending(void) { return sensor_data_snapshot_qa_pending(&sensor_data_snapshot); }
static bool m_pending(void) { return sensor_data_snapshot_m_pending(&sensor_data_snapshot); }
static void reset(void) {
    radio=usb=event_due=true; test_enabled=ota=error=raw=batch=raw_pending=false;
    searching=false;
    stream_enabled=stream_clock_held=stream_lost=false; stream_granted=true;
    stream_slot=0; stream_target=stream_wait_target=0;
    stream_next_hook=NULL; stream_control_hook=NULL; stream_wait_hook=NULL; stream_send_hook=NULL;
#if defined(CONFIG_CONNECTION_RELAY)
    relay_native_test_requested=false;
#endif
    sensor_ids_set=tdma_stalled=false; connection_set_ota_suppressed(false);
    memset(&sensor_data_snapshot,0,sizeof(sensor_data_snapshot));
    publish_zero(); sensor_data_capture_t value=capture();
    sensor_data_snapshot_commit(&sensor_data_snapshot,&value,SENSOR_STREAM_QA);
    memset(&test_rate_schedule,0,sizeof(test_rate_schedule));
    memset(&ping_sched_stats,0,sizeof(ping_sched_stats));
    set_clock(10000000); target_tps=128;
    sends=mirrors=selects=completes=raw_calls=ping_calls=sleeps=0;
    first_ping_window_ms=last_ping_attempt_ms=ota_polls=0;
    radio_rotations=hid_rotations=captures=0; completion_success=sent_noack=false;
    send_error=last_sleep_ms=last_sleep_us=0; hid_accept_mask=63; radio_hook=hid_hook=capture_hook=NULL;
    packet_sequence=19; next_ping_deadline_ms=20000; ping_resync_requested=0;
    ping_server_phase_aligned=1; ping_aligned_interval_ms=1000;
    last_mag_time=last_info_time=last_status_time=last_runtime_time=now_ms;
    rest=mag_cal=calibrating=false;
    connection_update_battery(false,false,false,false,0,0);
    publication_wakes=battery_generation=status_generation=battery_accepted=status_accepted=0;
    last_mag_sent_ms32=now_ms;
    batt=60; batt_v=94; sensor_temp=133; tracker_svr_status=11; tracker_status=12;
    sent_len=0; memset(sent,0,sizeof(sent)); memset(mirrored,0,sizeof(mirrored));
}
static void test_sensor_update_generation(void) {
    reset();
    memset(sensor_last_q, 0, sizeof(sensor_last_q));
    publication_wakes = 0;
    sensor_data_capture_t before = capture();
    float q[4] = {1, 0, 0, 0}, a[3] = {1, 2, 3};
    connection_update_sensor_data(q, a);
    sensor_data_capture_t first = capture();
    assert(first.qa_generation == before.qa_generation + 1 && qa_pending());
    assert(!first.precise && !memcmp(first.q, q, sizeof(q)) && !memcmp(first.a, a, sizeof(a)));
    assert(publication_wakes == 1);
    connection_update_sensor_data(q, a);
    sensor_data_capture_t second = capture();
    assert(second.qa_generation == first.qa_generation + 1 && second.precise && publication_wakes == 2);
    sensor_data_snapshot_commit(&sensor_data_snapshot, &first, SENSOR_STREAM_QA);
    assert(qa_pending());
    float invalid[4] = {NAN, 0, 0, 0};
    connection_update_sensor_data(invalid, a);
    float inf_q[4] = {INFINITY, 0, 0, 0};
    connection_update_sensor_data(inf_q, a);
    sensor_data_capture_t after_invalid = capture();
    assert(after_invalid.qa_generation == second.qa_generation && publication_wakes == 2);
    assert(!memcmp(after_invalid.q, q, sizeof(q)));
    float nan_a[3] = {NAN, 1, 2}, inf_a[3] = {1, -INFINITY, 3}, zero_a[3] = {0, 0, 0};
    connection_update_sensor_data(q, nan_a);
    sensor_data_capture_t after_nan_a = capture();
    assert(after_nan_a.qa_generation == second.qa_generation + 1 && publication_wakes == 3);
    assert(!memcmp(after_nan_a.q, q, sizeof(q)) && !memcmp(after_nan_a.a, zero_a, sizeof(zero_a)));
    connection_update_sensor_data(q, inf_a);
    sensor_data_capture_t after_inf_a = capture();
    assert(after_inf_a.qa_generation == after_nan_a.qa_generation + 1 && publication_wakes == 4);
    assert(!memcmp(after_inf_a.a, zero_a, sizeof(zero_a)));
    sensor_data_snapshot_commit(&sensor_data_snapshot, &after_inf_a, SENSOR_STREAM_QA);
    assert(!qa_pending());
    float valid_m[3] = {0.25f, -0.5f, 0.75f}, nan_m[3] = {0, NAN, 0}, inf_m[3] = {0, 0, INFINITY};
    connection_update_sensor_mag(valid_m);
    sensor_data_capture_t mag_ok = capture();
    assert(mag_ok.m_generation == before.m_generation + 1 && !memcmp(mag_ok.m, valid_m, sizeof(valid_m)));
    connection_update_sensor_mag(nan_m);
    connection_update_sensor_mag(inf_m);
    sensor_data_capture_t mag_after = capture();
    assert(mag_after.m_generation == mag_ok.m_generation && !memcmp(mag_after.m, valid_m, sizeof(valid_m)));
}
static const uint8_t *body_for(uint8_t wanted) {
    if (sent[0]!=ESB_COMPOSITE_TYPE) return sent[0]==wanted ? sent+2 : NULL;
    size_t pos=3;
    for (unsigned i=0;i<sent[2];++i) {
        uint8_t type=sent[pos++]; const uint8_t *body=sent+pos;
        pos+=wire_body_len(type); assert(pos<sent_len);
        if (type==wanted) return body;
    }
    return NULL;
}
static void assert_a_bytes(void) {
    const uint8_t expected[]={0,64,0,192,0,64,0,64,160,0,192,254,16,0};
    const uint8_t *body=body_for(SUB_PACKET_QUAT_ACCEL);
    assert(body && memcmp(body,expected,sizeof(expected))==0);
}
static void assert_zero_bytes(void) {
    const uint8_t expected[]={0,0,0,0,0,0,255,127,0,0,0,0,0,0};
    const uint8_t *body=body_for(SUB_PACKET_QUAT_ACCEL);
    assert(body && memcmp(body,expected,sizeof(expected))==0);
}
static uint8_t send_builder(struct composite_builder *b) {
    sensor_data_capture_t value=capture(); return send_composite_or_single(b,&value,0,NULL,esb_ready());
}
static void test_runtime_packet(void) {
    struct composite_builder b;
    reset(); composite_builder_reset(&b);
    assert(composite_try_add(&b, SUB_PACKET_RUNTIME));
    assert(send_builder(&b));
    uint64_t runtime;
    const uint8_t *body = body_for(SUB_PACKET_RUNTIME);
    assert(body);
    memcpy(&runtime, body, sizeof(runtime));
    assert(runtime == power_battery_runtime_us());
}
static void test_protocol_events(void) {
    struct composite_builder b;
    reset(); composite_builder_reset(&b);
    b.has_event=tracker_events_select(now_ms,tracker_id,&b.event);
    assert(b.has_event && send_builder(&b)==0);
    assert(sends==0 && completes==0 && packet_sequence==19);
    reset(); composite_builder_reset(&b);
    assert(send_builder(&b)==0);
    assert(sends==0 && selects==0 && completes==0 && packet_sequence==19);
    assert(!composite_try_add(&b,TRACKER_EVENT_ESB_TYPE));
    b.n=1; b.types[0]=255;
    assert(send_builder(&b)==0 && selects==0 && completes==0 && sends==0);
    composite_builder_reset(&b);
    publish_a();
    assert(composite_try_add(&b,SUB_PACKET_QUAT_ACCEL));
    assert(composite_try_add(&b,SUB_PACKET_INFO));
    assert(send_builder(&b)==(BIT(SUB_PACKET_QUAT_ACCEL)|BIT(SUB_PACKET_INFO)));
    assert(sent_len==49 && sent[0]==ESB_COMPOSITE_TYPE && sent[2]==3 && sent_noack);
    assert(sent[3]==SUB_PACKET_QUAT_ACCEL && sent[18]==SUB_PACKET_INFO && sent[32]==TRACKER_EVENT_ESB_TYPE);
    assert_a_bytes();
    struct tracker_event decoded;
    assert(tracker_event_decode_body(tracker_id,sent+33,15,&decoded));
    assert(decoded.event_seq==42 && sent[48]==19 && packet_sequence==20);
    assert(completes==1 && completion_success && mirrors==2);
    assert(mirrored[0][0]==SUB_PACKET_QUAT_ACCEL && mirrored[1][0]==SUB_PACKET_INFO);
#ifdef HAVE_LEGACY_PARSER
    legacy_count=0; legacy_parse(); assert(legacy_count==2);
    assert(memcmp(legacy_packets[0],mirrored[0],16)==0);
    assert(memcmp(legacy_packets[1],mirrored[1],16)==0);
#endif
    reset(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,0) && composite_try_add(&b,4));
    assert(b.used==44 && send_builder(&b)==(BIT(1)|BIT(0)|BIT(4)));
    assert(sent_len==64 && sent[47]==TRACKER_EVENT_ESB_TYPE && sent[63]==19);
    reset(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,0) && composite_try_add(&b,4) && composite_try_add(&b,3));
    assert(send_builder(&b)==(BIT(1)|BIT(0)|BIT(4)|BIT(3)));
    if (CONFIG_ESB_MAX_PAYLOAD_LENGTH==64) {
        assert(selects==0 && completes==0 && sent[2]==4 && sent_len==51);
    } else {
        assert(selects==1 && completes==1 && completion_success && sent[2]==5 && sent_len==67);
        assert(body_for(TRACKER_EVENT_ESB_TYPE) && sent[sent_len-1]==19);
    }
    reset(); publish_a(); composite_builder_reset(&b); assert(composite_try_add(&b,1));
    send_error=-EAGAIN; assert(send_builder(&b)==0);
    assert(packet_sequence==19 && mirrors==0 && completes==1 && !completion_success && qa_pending());
    reset(); assert(connection_send_tracker_event());
    assert(sent_len==17 && sent[0]==TRACKER_EVENT_ESB_TYPE && sent_noack);
    assert(packet_sequence==19 && mirrors==0 && completion_success && radio_rotations==0);
    reset(); send_error=-EAGAIN; assert(connection_send_tracker_event());
    assert(packet_sequence==19 && !completion_success && sleeps==1);
    reset(); test_enabled=true; assert(!connection_send_tracker_event()); assert(sends==0 && selects==0);
    reset(); ota=true; assert(!connection_send_tracker_event()); assert(selects==0);
    reset(); error=true; assert(!connection_send_tracker_event()); assert(selects==0);
}
static void test_numerical_encoders(void) {
    reset(); event_due=false; publish_a(); publish_m();
    struct composite_builder b; composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4));
    assert(send_builder(&b)==(BIT(1)|BIT(4))); assert_a_bytes();
    const uint8_t mag[]={0,64,0,192,0,64,0,64,0,1,0,254,0,6};
    assert(memcmp(body_for(4),mag,sizeof(mag))==0);
    reset(); event_due=false; const float q[]={1,0,0,0}, a[]={1.25f,-2.5f,0.125f};
    sensor_data_snapshot_publish_qa(&sensor_data_snapshot,q,a,false,k_uptime_get_32());
    sensor_ids_set=true; last_info_time=0; radio_hook=publish_zero; iteration();
    const uint8_t compact[]={60,94,133,0,2,16,128,160,0,192,254,16,0};
    assert(body_for(2) && memcmp(body_for(2),compact,sizeof(compact))==0);
    assert(body_for(0) && last_info_time==now_ms && qa_pending());
    iteration(); assert_zero_bytes(); assert(!qa_pending());
}
static void test_capture_after_readiness_hint(void) {
    reset(); event_due=false; iteration(); assert(captures==0 && radio_rotations==0);
    last_status_time=0; capture_hook=publish_a;
    iteration(); assert_a_bytes();
    assert(radio_rotations==1 && radio_rotation_types[0]==1 && body_for(3));
    assert(!qa_pending() && last_status_time==now_ms && captures==1);
}
static void test_refusal_retry_and_newer_publication(void) {
    reset(); event_due=false; publish_zero(); send_error=-EAGAIN;
    iteration(); assert_zero_bytes();
    assert(qa_pending() && radio_rotations==0 && packet_sequence==19);
    send_error=0; iteration(); assert_zero_bytes();
    assert(!qa_pending() && radio_rotations==1 && packet_sequence==20);
    for (unsigned failed=0;failed<2;++failed) {
        reset(); event_due=false; publish_a(); radio_hook=publish_zero;
        send_error=failed ? -EAGAIN : 0; iteration(); assert_a_bytes();
        assert(qa_pending() && packet_sequence==(failed ? 19 : 20));
        send_error=0; iteration(); assert_zero_bytes(); assert(!qa_pending());
        assert(radio_rotations==(failed ? 1 : 2));
    }
}
static void test_independent_streams(void) {
    struct composite_builder b;
    reset(); event_due=false; publish_a(); publish_m();
    composite_builder_reset(&b); assert(composite_try_add(&b,4));
    assert(send_builder(&b)==BIT(4)); assert(qa_pending() && !m_pending());
    composite_builder_reset(&b); assert(composite_try_add(&b,3));
    publish_m(); assert(send_builder(&b)==BIT(3)); assert(qa_pending() && m_pending());
    composite_builder_reset(&b); assert(composite_try_add(&b,1));
    radio_hook=publish_m; assert(send_builder(&b)==BIT(1)); assert(!qa_pending() && m_pending());
    reset(); event_due=false; publish_m(); composite_builder_reset(&b); assert(composite_try_add(&b,4));
    radio_hook=publish_a; assert(send_builder(&b)==BIT(4)); assert(qa_pending() && !m_pending());
    for (unsigned failed=0;failed<2;++failed) {
        reset(); event_due=false; publish_m(); composite_builder_reset(&b);
        assert(composite_try_add(&b,4)); radio_hook=publish_m_b; send_error=failed ? -EAGAIN : 0;
        assert(send_builder(&b)==(failed ? 0 : BIT(4)));
        const uint8_t old_m[]={0,1,0,254,0,6};
        assert(memcmp(body_for(4)+8,old_m,sizeof(old_m))==0 && m_pending());
        send_error=0; assert(send_builder(&b)==BIT(4));
        const uint8_t new_m[]={0,8,0,12,0,16};
        assert(memcmp(body_for(4)+8,new_m,sizeof(new_m))==0 && !m_pending());
    }
    for (unsigned qa_success=0;qa_success<2;++qa_success) {
        reset(); radio=false; event_due=false; publish_a(); publish_m(); last_mag_time=0;
        hid_accept_mask=BIT(qa_success ? 1 : 4); iteration();
        assert(qa_pending()==!qa_success && m_pending()==!!qa_success);
        assert(last_mag_time==(qa_success ? 0 : (int64_t)now_ms));
        assert(hid_rotations==1 && hid_rotation_types[0]==(qa_success ? 1 : 4));
        assert(packet_sequence==19 && sleeps==1 && last_sleep_ms==SEND_RETRY_MS);
    }
    reset(); radio=usb=event_due=false; publish_a(); publish_m(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4));
    assert(send_builder(&b)==0 && qa_pending() && m_pending());
    assert(sends==0 && mirrors==0 && packet_sequence==19);
}
static void mutate_publications_and_metadata(void) {
    publish_zero(); publish_m_b();
    batt=1; sensor_temp=2; tracker_status=3;
}
static void remove_radio(void) { radio=false; }
static void add_radio(void) { radio=true; }
static void disconnect_usb(void) { usb=false; }
static void test_immutable_bytes_and_radio_authority(void) {
    struct composite_builder b;
    reset(); publish_a(); publish_m(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4) && composite_try_add(&b,0));
    radio_hook=mutate_publications_and_metadata;
    assert(send_builder(&b)==(BIT(1)|BIT(4)|BIT(0))); assert_a_bytes();
    for (unsigned i=0;i<3;++i) {
        uint8_t type=mirrored[i][0]; unsigned len=wire_body_len(type);
        assert(type==b.types[i] && mirrored[i][1]==tracker_id);
        assert(memcmp(mirrored[i]+2,body_for(type),len)==0);
        if (len==13) assert(mirrored[i][15]==0);
    }
    assert(body_for(0)[0]==60 && body_for(0)[2]==133 && qa_pending() && m_pending());
    reset(); radio=false; event_due=false; publish_a(); publish_m(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4) && composite_try_add(&b,0));
    hid_hook=mutate_publications_and_metadata;
    assert(send_builder(&b)==(BIT(1)|BIT(4)|BIT(0)));
    const uint8_t qa[]={0,64,0,192,0,64,0,64,160,0,192,254,16,0};
    const uint8_t qm[]={0,64,0,192,0,64,0,64,0,1,0,254,0,6};
    assert(memcmp(mirrored[0]+2,qa,sizeof(qa))==0 && memcmp(mirrored[1]+2,qm,sizeof(qm))==0);
    assert(mirrored[2][2]==60 && mirrored[2][4]==133 && qa_pending() && m_pending());
    assert(sends==0 && selects==0 && completes==0 && packet_sequence==19);
    reset(); event_due=false; publish_a(); hid_accept_mask=0; iteration();
    assert(radio_rotations==1 && hid_rotations==0 && !qa_pending() && packet_sequence==20 && sleeps==0);
    reset(); event_due=false; publish_a(); send_error=-EAGAIN; iteration();
    assert(radio_rotations==0 && hid_rotations==0 && mirrors==0 && qa_pending() && packet_sequence==19);
    reset(); event_due=false; publish_a(); publish_m(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4)); radio_hook=remove_radio;
    assert(send_builder(&b)==(BIT(1)|BIT(4)));
    assert(!qa_pending() && !m_pending() && packet_sequence==20 && radio_rotations==2);
    reset(); radio=false; publish_a(); publish_m(); composite_builder_reset(&b);
    assert(composite_try_add(&b,1) && composite_try_add(&b,4)); hid_hook=add_radio;
    assert(send_builder(&b)==(BIT(1)|BIT(4)));
    assert(!qa_pending() && !m_pending() && sends==0 && packet_sequence==19 && hid_rotations==2);
}
static void test_hid_disconnect_after_first_acceptance(void) {
    struct composite_builder b;
    reset(); radio=false; publish_a(); publish_m(); last_mag_time=last_status_time=0;
    composite_builder_reset(&b); assert(composite_try_add(&b,1));
    assert(composite_try_add_due(&b,4,true,&last_mag_time,now_ms));
    assert(composite_try_add_due(&b,3,true,&last_status_time,now_ms));
    hid_hook=disconnect_usb; assert(send_builder(&b)==BIT(1));
    assert(hid_rotations==1 && hid_rotation_types[0]==1 && mirrors==1);
    assert(!qa_pending() && m_pending() && last_mag_time==0 && last_status_time==0);
    assert(sends==0 && selects==0 && completes==0 && packet_sequence==19);

    reset(); radio=false; test_enabled=true; target_tps=1;
    publish_a(); last_status_time=last_runtime_time=0; hid_hook=disconnect_usb;
    iteration();
    assert(hid_rotations==1 && hid_rotation_types[0]==1 && mirrors==1 && !qa_pending());
    assert(last_status_time==0 && last_runtime_time==0 && test_rate_schedule.next_due_us==11000000);
    assert(sleeps==1 && last_sleep_ms==SEND_RETRY_MS);
    usb=true; iteration(); assert(hid_rotations==1 && mirrors==1);
}
static void test_normal_service_and_bounds(void) {
    reset(); publish_a(); publish_m(); sensor_ids_set=true;
    last_mag_time=last_info_time=last_status_time=last_runtime_time=0; iteration();
    assert_a_bytes(); assert(body_for(4) && body_for(0) && body_for(3) && body_for(5));
    assert(radio_rotations==2 && radio_rotation_types[0]==1 && radio_rotation_types[1]==4);
    assert(sent_len==60 && sent_len<=CONFIG_ESB_MAX_PAYLOAD_LENGTH && sent[2]==5);
    assert(selects==0 && completes==0 && !qa_pending() && !m_pending());
    assert(last_mag_time==now_ms && last_info_time==now_ms && last_status_time==now_ms && last_runtime_time==now_ms);
    reset(); event_due=false;
    for (unsigned i=0;i<4;++i) {
        set_clock(10000000ULL+100000ULL*i); publish_a(); publish_m(); last_mag_time=0;
        iteration(); assert_a_bytes(); assert(body_for(4));
        assert(radio_rotations==2*(i+1) && !qa_pending() && !m_pending());
    }
}
static void test_hid_partial_test_slot(void) {
    reset(); radio=false; event_due=false; test_enabled=true; target_tps=1;
    publish_a(); publish_m(); last_mag_time=last_status_time=0;
    hid_accept_mask=BIT(1); iteration();
    assert(hid_rotations==1 && hid_rotation_types[0]==1 && !qa_pending() && m_pending());
    assert(last_status_time==0 && last_mag_time==0 && test_rate_schedule.next_due_us==11000000);
    assert(sleeps==1 && last_sleep_ms==SEND_RETRY_MS && packet_sequence==19);
    unsigned attempts=mirrors; iteration(); assert(mirrors==attempts && hid_rotations==1);
    set_clock(11000000); publish_a(); publish_m(); hid_accept_mask=BIT(4)|BIT(3); iteration();
    assert(hid_rotations==2 && hid_rotation_types[1]==4 && qa_pending() && !m_pending());
    assert(last_status_time==11000 && last_mag_time==11000 && test_rate_schedule.next_due_us==12000000);
    reset(); radio=false; event_due=false; test_enabled=true; target_tps=1;
    publish_a(); publish_m(); last_mag_time=last_status_time=0;
    hid_accept_mask=BIT(3); iteration();
    assert(hid_rotations==0 && qa_pending() && m_pending() && last_status_time==10000);
    assert(test_rate_schedule.next_due_us==10000000 && sleeps==1);
    hid_accept_mask=BIT(1)|BIT(3); iteration();
    assert(hid_rotations==1 && hid_rotation_types[0]==1 && !qa_pending());
    assert(test_rate_schedule.next_due_us==11000000);
    set_clock(11000000); publish_a(); publish_m(); hid_accept_mask=63; iteration();
    assert(hid_rotations==2 && hid_rotation_types[1]==4);
}
static void test_low_rate_fair_sharing(void) {
    const unsigned rates[]={1,3};
    for (unsigned r=0;r<ARRAY_SIZE(rates);++r) {
        reset(); test_enabled=true; target_tps=rates[r]; sensor_ids_set=true; next_ping_deadline_ms=1000000;
        last_mag_time=last_info_time=last_status_time=last_runtime_time=0;
        for (unsigned i=0;i<6;++i) {
            uint64_t due=10000000ULL+(uint64_t)i*1000000/rates[r];
            if (i) {
                set_clock(due-1); publish_a(); publish_m(); unsigned attempts=sends; iteration();
                assert(sends==attempts && radio_rotations==i);
            }
            set_clock(due); publish_a(); publish_m();
            if (i==1) {
                unsigned remainder=test_rate_schedule.remainder;
                send_error=-EAGAIN; iteration();
                assert(radio_rotations==i && qa_pending() && m_pending());
                assert(test_rate_schedule.next_due_us==due && test_rate_schedule.remainder==remainder);
                assert(body_for(4) && !body_for(1) && !body_for(2));
                send_error=0;
            }
            iteration();
            assert(radio_rotations==i+1 && radio_rotation_types[i]==(i%2 ? 4 : 1));
            assert(test_rate_schedule.next_due_us==10000000ULL+(uint64_t)(i+1)*1000000/rates[r]);
            assert(!!body_for(1)+!!body_for(2)+!!body_for(4)==1);
            assert(sent_len<=CONFIG_ESB_MAX_PAYLOAD_LENGTH);
            if (i==0) assert(sent_len==61 && body_for(0) && body_for(3) && body_for(5) && body_for(TRACKER_EVENT_ESB_TYPE));
        }
    }
}
static void delay_acceptance(void) { set_clock(clock_us+25000); }
static void test_exact_rates(void) {
    const unsigned rates[]={3,120,128,130};
    for (unsigned r=0;r<ARRAY_SIZE(rates);++r) {
        reset(); test_enabled=true; target_tps=rates[r]; next_ping_deadline_ms=1000000; event_due=false;
        publish_a(); test_rate_schedule_sync(clock_us);
        for (unsigned i=0;i<rates[r]+1;++i) {
            uint64_t due=10000000ULL+(uint64_t)i*1000000/rates[r];
            if (i) {
                set_clock(due-1); unsigned attempts=sends; iteration();
                assert(sends==attempts && radio_rotations==i);
            }
            set_clock(due); iteration();
            assert(radio_rotations==i+1 && radio_rotation_types[i]==1);
            assert(test_rate_schedule.next_due_us==10000000ULL+(uint64_t)(i+1)*1000000/rates[r]);
            assert(test_rate_schedule.remainder==((uint64_t)(i+1)*1000000)%rates[r]);
        }
    }
    reset(); test_enabled=true; event_due=false; publish_a(); radio_hook=delay_acceptance; iteration();
    assert(clock_us==10025000 && radio_rotations==1);
    assert(test_rate_schedule.next_due_us==10031250 && test_rate_schedule.remainder==0);
}
static void test_in_mode_reanchors_and_mode_reset(void) {
    for (unsigned late=0;late<2;++late) {
        reset(); test_enabled=true; target_tps=1; event_due=false; next_ping_deadline_ms=1000000;
        publish_a(); publish_m(); last_mag_time=0; iteration();
        assert(radio_rotations==1 && radio_rotation_types[0]==1);
        if (late) set_clock(13000001); else target_tps=3;
        publish_a(); publish_m(); last_mag_time=0; iteration();
        assert(radio_rotations==2 && radio_rotation_types[1]==4 && qa_pending());
        assert(!!body_for(1)+!!body_for(2)+!!body_for(4)==1);
        assert(test_rate_schedule.next_due_us==(late ? 14000001ULL : 10333333ULL));
    }
    reset(); test_enabled=true; target_tps=1; event_due=false;
    publish_a(); publish_m(); last_mag_time=0; iteration();
    test_enabled=false; iteration();
    test_enabled=true; publish_a(); publish_m(); last_mag_time=0;
    unsigned rotations=radio_rotations; iteration();
    assert(radio_rotations==rotations+1 && radio_rotation_types[rotations]==1);
}
static void test_backoff_and_control_priority(void) {
    reset(); publish_a(); event_due=false; send_error=-EAGAIN; tdma_stalled=true;
    iteration(); assert(sends==1 && sleeps==1 && last_sleep_ms==SEND_RETRY_STALLED_MS && qa_pending());
    tdma_stalled=false; iteration(); assert(sends==2 && sleeps==2 && last_sleep_ms==SEND_RETRY_MS);
    reset(); last_status_time=0; event_due=false; send_error=-EAGAIN; tdma_stalled=true;
    iteration(); assert(sends==1 && sleeps==1 && last_sleep_ms==SEND_RETRY_STALLED_MS && last_status_time==0);
    tdma_stalled=false; iteration(); assert(sends==2 && sleeps==2 && last_sleep_ms==SEND_RETRY_MS);
    reset(); raw=raw_pending=true; iteration(); assert(sends==0 && raw_calls==1 && packet_sequence==19);
    reset(); raw=raw_pending=true; next_ping_deadline_ms=now_ms; iteration();
    assert(ping_calls==1 && sends==0 && selects==0 && raw_calls==0 && radio_rotations==0);
    assert(ping_sched_stats.due==1 && ping_sched_stats.attempts==1 && ping_sched_stats.queue_ok==1);
    reset(); raw=raw_pending=true; next_ping_deadline_ms=now_ms; send_error=-EAGAIN; iteration();
    assert(ping_calls==1 && sends==0 && selects==0 && raw_calls==0 && radio_rotations==0);
    assert(ping_sched_stats.due==0 && ping_sched_stats.attempts==0 && next_ping_deadline_ms==now_ms);
    reset(); event_due=false; test_enabled=true; publish_a(); send_error=-EAGAIN; iteration();
    assert(test_rate_schedule.next_due_us==clock_us && radio_rotations==0 && packet_sequence==19);
    send_error=0; iteration(); assert(test_rate_schedule.next_due_us==10007812 && radio_rotations==1 && packet_sequence==20);
}

static void test_suppressed_data_preserves_ping(void) {
    for (unsigned guarded=0; guarded<2; guarded++) {
        reset(); event_due=false;
        const uint32_t start=10000+4000*guarded, first_ping=start+6;
        set_clock((uint64_t)start*1000);
        connection_set_ota_suppressed(true);
        if (guarded) first_ping_window_ms=first_ping;
        else next_ping_deadline_ms=first_ping;

        uint32_t last_data_ms=0;
        for (unsigned i=0; now_ms<start+3000; i++) {
            assert(i<128);
            publish_a();
            unsigned before_sends=sends, before_pings=ping_calls, before_sleeps=sleeps;
            iteration();
            if (now_ms==start) assert(sends==1 && !qa_pending());
            if (now_ms==start+1) {
                assert(sleeps==before_sleeps+1 && last_sleep_ms==5);
                assert(sends==before_sends && qa_pending());
            }
            if (ping_calls!=before_pings) {
                assert(ping_calls==before_pings+1);
                assert(last_ping_attempt_ms==first_ping+before_pings*HOST_PING_PERIOD_MS);
                assert(sends==before_sends && qa_pending());
            }
            if (sends!=before_sends) {
                assert(sends==before_sends+1 && (!last_data_ms || now_ms-last_data_ms>=100));
                last_data_ms=now_ms;
            }
            if (sleeps==before_sleeps) {
                set_clock(clock_us+1000);
            } else {
                assert(sleeps==before_sleeps+1 && last_sleep_ms>0 && last_sleep_ms<=100);
                set_clock(clock_us+(uint64_t)last_sleep_ms*1000);
            }
        }
        assert(ping_calls==3 && ping_sched_stats.queue_ok==3);
        assert(sends>=28 && sends<=30 && radio_rotations==sends);
    }
}

static void test_ota_control_bypasses_data_cap(void) {
    reset(); event_due=false;
    set_clock(18000000);
    connection_set_ota_suppressed(true);
    publish_a(); iteration();
    assert(sends==1 && !qa_pending());

    set_clock(18001000);
    publish_a(); iteration();
    assert(sends==1 && qa_pending());
    connection_set_ota_suppressed(false);
    iteration();
    assert(sends==2 && radio_rotations==2 && !qa_pending());

    reset(); event_due=false;
    set_clock(19000000);
    connection_set_ota_suppressed(true);
    publish_a(); iteration();
    assert(sends==1 && !qa_pending());
    set_clock(19001000);
    publish_a(); ota=true;
    for (unsigned i=0; i<3; i++) {
        unsigned before_sleeps=sleeps;
        iteration();
        assert(ota_polls==i+1 && sends==1 && qa_pending());
        assert(sleeps==before_sleeps+1 && last_sleep_us>=1250 && last_sleep_us<=1761);
        set_clock(clock_us+last_sleep_us);
    }
}
static void test_raw_pose_pacing(void) {
    reset(); batch=true; target_tps=3; publish_a(); iteration();
    assert(!test_enabled && target_tps==3 && radio_rotations==1);
    assert(test_rate_schedule.tps==10 && test_rate_schedule.next_due_us==10100000);
    set_clock(10050000); test_enabled=true; publish_a(); iteration();
    assert(radio_rotations==1 && test_rate_schedule.tps==10);
    batch=false; iteration();
    assert(test_enabled && target_tps==3 && radio_rotations==2 && test_rate_schedule.tps==3);
    reset(); set_clock(11000000); raw=true; target_tps=3; publish_a(); iteration();
    assert(!test_enabled && target_tps==3 && test_rate_schedule.tps==100);
}

static void steady_rest(void) {
    reset();
    rest=sensor_ids_set=true;
    info_burst_remaining=0;
    event_due=false;
}
static void test_rest_lookahead(void) {
    for (unsigned early=499;early<=501;early++) {
        steady_rest();
        last_mag_time=now_ms-1000+early;
        last_info_time=last_status_time=last_runtime_time=now_ms-5000+early;
        publish_m(); iteration();
        assert(!sends);
        publish_a(); iteration();
        assert(sends==1); assert_a_bytes();
        assert(!!body_for(4)==(early<=500) && !!body_for(0)==(early<=500));
        assert(!!body_for(3)==(early<=500) && !!body_for(5)==(early<=500));
    }
    steady_rest();
    last_info_time=now_ms-5000;
    last_mag_time=now_ms-500;
    last_status_time=last_runtime_time=now_ms-4500;
    publish_m(); iteration();
    assert(sent[0]==SUB_PACKET_INFO && m_pending());
    for (unsigned early=9;early<=10;early++) {
        steady_rest(); rest=false;
        last_info_time=last_status_time=last_runtime_time=now_ms-1000+early;
        last_mag_time=now_ms-100+early;
        publish_a(); publish_m(); iteration();
        assert(!!body_for(0)==(early==9) && !!body_for(4)==(early==9));
        assert(!!body_for(3)==(early==9) && !!body_for(5)==(early==9));
    }
    steady_rest(); connection_request_info_burst();
    connection_update_battery(true,false,false,false,5000,3820);
    for (unsigned i=0;i<INFO_BURST_COUNT;i++) {
        set_clock((last_info_time+140)*1000); publish_a(); iteration();
        assert(!body_for(0));
        set_clock(clock_us+1000); publish_a(); iteration();
        assert(body_for(0) && last_info_time==now_ms);
    }
    set_clock(clock_us+150000); publish_a(); iteration();
    assert(!body_for(0));

    steady_rest(); stream_enabled=true;
    last_mag_time=now_ms-500;
    last_info_time=last_status_time=last_runtime_time=now_ms-4500;
    publish_m(); publish_a(); iteration();
    assert(sent_len-4==56 && sent_len==RELAY_RECORD_MAX_LEN);
    assert(body_for(1) && body_for(4) && body_for(0) && body_for(3) && body_for(5));
    assert(last_info_time==now_ms && last_mag_time==now_ms);
    steady_rest(); stream_enabled=true; stream_slot=RELAY_DIRECT_SLOTS-1;
    connection_request_info_burst(); last_info_time=now_ms-150;
    last_status_time=last_runtime_time=now_ms-4500;
    publish_a(); iteration();
    assert(sent_len==32 && body_for(0) && body_for(2));
    iteration(); assert(body_for(3) && body_for(5));
}
static void test_rest_mag_wake(void) {
    steady_rest(); publish_m();
    set_clock(10999000); connection_notify_mag_if_due();
    assert(!publication_wakes);
    set_clock(11000000); connection_notify_mag_if_due();
    assert(publication_wakes==1);
    iteration(); assert(sent[0]==SUB_PACKET_QUAT_MAG && !m_pending());
    for (unsigned mode=0;mode<3;mode++) {
        steady_rest(); publish_m();
        rest=mode!=0; calibrating=mode==1; mag_cal=mode==2;
        set_clock(10099000); connection_notify_mag_if_due(); assert(!publication_wakes);
        set_clock(10100000); connection_notify_mag_if_due(); assert(publication_wakes==1);
        iteration(); assert(sent[0]==SUB_PACKET_QUAT_MAG && !m_pending());
    }
}
static void newer_metadata(void) {
    connection_update_status(SYS_STATUS_SENSOR_ERROR);
    connection_update_battery(true,true,false,true,9000,4200);
}
static void test_rest_metadata_receipts(void) {
    steady_rest();
    connection_update_battery(true,false,false,false,9000,4310);
    assert(publication_wakes==1);
    iteration(); assert(sends==1 && sent[0]==0 && sent[3]==186);
    connection_update_battery(true,false,false,false,9000,4319);
    connection_update_status(tracker_status);
    iteration(); assert(sends==1 && publication_wakes==1);
    connection_update_battery(true,true,false,false,9000,4310);
    iteration(); assert(sends==2 && sent[0]==0 && sent[3]==186 && publication_wakes==2);
    connection_update_battery(true,true,false,false,9000,4320);
    iteration(); assert(sends==3 && sent[3]==187 && publication_wakes==3);
    connection_update_battery(false,false,false,false,0,0);
    iteration(); assert(sends==4 && sent[2]==0 && sent[3]==0);
    connection_update_battery(false,false,false,true,0,0);
    iteration(); assert(sends==5 && sent[2]==0 && sent[3]==0);
    connection_update_battery(true,false,false,false,0,2450);
    iteration(); assert(sends==6 && sent[2]==128 && sent[3]==0);
    connection_update_status(0);
    iteration(); assert(sends==7 && sent[0]==3 && sent[3]==0);

    steady_rest();
    connection_update_battery(true,true,true,false,9000,4200);
    iteration(); assert(sends==1 && sent[3]==186);
    connection_update_battery(true,true,false,false,9000,4200);
    iteration(); assert(sends==2 && sent[3]==186 && publication_wakes==2);
    iteration(); assert(sends==2);

    steady_rest(); connection_update_status(0);
    connection_update_battery(true,true,true,false,9000,4200);
    send_error=-EAGAIN; iteration();
    assert(sends==1 && body_for(0) && body_for(3));
    send_error=0; radio_hook=newer_metadata; iteration();
    assert(sends==2 && body_for(0)[0]==(128|90) && body_for(3)[1]==0);
    iteration();
    assert(sends==3 && body_for(0)[0]==255 && body_for(3)[1]==SYS_STATUS_SENSOR_ERROR);
    iteration(); assert(sends==3);
    for (unsigned accepted=0;accepted<=3;accepted+=3) {
        steady_rest(); newer_metadata();
        struct composite_builder b; composite_builder_reset(&b);
        assert(composite_try_add(&b,0) && composite_try_add(&b,3));
        radio=false; hid_accept_mask=BIT(accepted);
        assert(send_builder(&b)==BIT(accepted));
        radio=true; iteration();
        assert(sends==1 && sent[0]==3-accepted);
        iteration(); assert(sends==1);
    }
}

static void test_hid_during_radio_search(void) {
    reset(); searching=true; publish_a(); iteration();
    assert(hid_rotations==1 && !sends && !qa_pending() && packet_sequence==19);
    searching=false; publish_a(); iteration();
    assert(hid_rotations==2 && sends==1 && packet_sequence==20);
}

int main(void) {
    test_sensor_update_generation();
    test_runtime_packet();
    test_protocol_events(); test_numerical_encoders(); test_refusal_retry_and_newer_publication();
    test_capture_after_readiness_hint();
    test_independent_streams(); test_immutable_bytes_and_radio_authority(); test_normal_service_and_bounds();
    test_hid_disconnect_after_first_acceptance();
    test_hid_partial_test_slot(); test_low_rate_fair_sharing(); test_exact_rates();
    test_in_mode_reanchors_and_mode_reset(); test_backoff_and_control_priority();
    test_suppressed_data_preserves_ping(); test_ota_control_bypasses_data_cap();
    test_raw_pose_pacing();
    test_hid_during_radio_search();
    test_rest_lookahead();
    test_rest_mag_wake();
    test_rest_metadata_receipts();
    puts("PASS real snapshot/encoders, latest-state ownership, immutable mirrors, partial receipts, actual consumer pose pacing and fair sharing");
    return 0;
}
'''


def build_source(source=None):
    """Assemble production bodies without compiling or adding a test entrypoint."""
    sources = connection_sources(ROOT) if source is None else SourceBundle.from_texts({"connection.c": source})
    header = (ROOT / "src/connection/esb.h").read_text()
    constants = "\n".join(re.findall(r"^#define (?:ESB_|SUB_PACKET_)[^\n]*", header, re.MULTILINE))
    utility = (ROOT / "src/util.c").read_text()
    test_mode = (ROOT / "src/system/test_mode.c").read_text()
    parts = [constants]
    parts.extend(define(sources, name) for name in (
        "SEND_RETRY_MS", "SEND_RETRY_STALLED_MS", "DC_BATCH_FUSION_TPS"))
    parts.extend((PREFIX, function(utility, "v_finite"), function(utility, "q_fem"),
                  function(utility, "q_epsilon")))
    parts.extend(connection_function(sources, name) for name in (
        "connection_update_sensor_data", "connection_update_sensor_mag",
        "get_server_constant_tracker_status", "connection_update_status", "connection_update_battery"))
    parts.append(extract_from_files(sources, r"^enum\s+sub_packet_type\s*\{", True))
    parts.extend(define(sources, name) for name in (
        "SUB_DATA_LEN_INFO", "SUB_DATA_LEN_QUAT", "SUB_DATA_LEN_COMPACT",
        "SUB_DATA_LEN_STATUS", "SUB_DATA_LEN_MAG", "SUB_DATA_LEN_RUNTIME"))
    parts.extend(connection_function(sources, name) for name in (
        "fill_battery", "fill_sub_info", "fill_sub_quat_accel", "fill_sub_compact_quat",
        "fill_sub_status", "fill_sub_runtime"))
    parts.extend(("#if CONFIG_SENSOR_USE_MAGNETOMETER", connection_function(sources, "fill_sub_mag"), "#endif"))
    parts.append(extract_from_files(sources, r"^struct\s+composite_builder\s*\{", True))
    parts.append(extract_typedef_from_files(sources, "sub_fill_fn"))
    parts.append(extract_from_files(sources, r"^struct\s+sub_packet_desc\s*\{", True))
    parts.append(declaration(sources, "sub_packet_table"))
    parts.extend(connection_function(sources, name) for name in (
        "sub_packet_get", "sub_data_len", "connection_hid_output_ready", "fill_normal_packet"))
    parts.extend(("#if CONFIG_CONNECTION_OVER_HID", connection_function(sources, "connection_hid_write_normal"),
                  connection_function(sources, "write_hid_composite_as_normal_packets"), "#endif"))
    parts.append(re.search(r"^#define TEST_MODE_RATE_QUANTUM_TPS [^\n]*", test_mode, re.MULTILINE)[0])
    parts.append(function(test_mode, "test_mode_clamp_tps"))
    parts.append(function(test_mode, "test_mode_effective_tps"))
    parts.append(declaration(sources, "test_rate_schedule"))
    parts.extend(connection_function(sources, name) for name in (
        "connection_pose_rate_tps", "connection_pose_paced", "test_rate_select_transport",
        "test_rate_schedule_sync", "test_rate_due", "test_rate_step", "test_rate_advance",
        "test_rate_stream_due", "test_rate_stream_advance"))
    parts.append(telemetry(sources))
    parts.extend(("#if defined(CONFIG_CONNECTION_RELAY)",
                  connection_function(sources, "connection_update_native_test_request"), "#endif"))
    parts.append(connection_function(sources, "connection_notify_mag_if_due"))
    parts.append(composite_limit(sources))
    parts.extend(connection_function(sources, name) for name in (
        "composite_builder_reset", "composite_try_add", "composite_try_add_due",
        "composite_type_mask", "composite_commit_timestamps", "composite_pose_type",
        "composite_prepare_event", "send_composite_or_single", "connection_relay_wake",
        "connection_send_retry_ms", "connection_send_tracker_event"))
    parts.append(suppression(sources))
    parts.append(connection_function(sources, "ping_build"))
    parts.append(connection_function(sources, "connection_service_ping"))
    thread = connection_function(sources, "connection_thread")
    loop = block(thread, r"^\s*while\s*\(\s*1\s*\)\s*\{")
    iteration = extract_span(loop, r"^[ \t]*bool\s+channel_searching\s*=", r"\}\Z")
    parts.append("#define sensor_data_snapshot_capture capture_with_hook\n"
                 + "static void iteration(void) { int64_t now=now_ms; bool radio_ready=esb_ready(), hid_ready=connection_hid_output_ready(); bool prev_profile=stream_enabled; do {\n"
                 + iteration + "\n} while (0); }\n#undef sensor_data_snapshot_capture")
    return "\n\n".join(parts)


def legacy_parser_source():
    legacy = Path(__file__).with_name("legacy_composite.inc").read_text()
    return r'''
#define HAVE_LEGACY_PARSER 1
#define LOG_ERR(...) ((void)0)
static unsigned legacy_count;
static uint8_t legacy_packets[3][16];
static struct packet_stats { uint8_t status_received, status_lost; } tracker_stats[16];
static void legacy_hid(const uint8_t *p,int rssi) {
    (void)rssi; assert(legacy_count<3); memcpy(legacy_packets[legacy_count++],p,16);
}
#define hid_write_packet_n legacy_hid
static void legacy_parse(void) {
    struct { uint8_t data[CONFIG_ESB_MAX_PAYLOAD_LENGTH]; int length, rssi; } rx_payload;
    memcpy(rx_payload.data,sent,sent_len); rx_payload.length=sent_len; rx_payload.rssi=-40;
    uint8_t tracker_id=sent[1], sub_count=sent[2];
''' + legacy + "\n}\n#undef hid_write_packet_n\n"


def run():
    generated = build_source() + legacy_parser_source() + TESTS
    with tempfile.TemporaryDirectory(prefix="tracker-event-transport-") as directory:
        c = Path(directory) / "transport.c"
        c.write_text(generated)
        for payload_length in (64, 72):
            binary = Path(directory) / f"transport-{payload_length}"
            subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
                "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare", "-g", "-O1",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
                f"-DCONFIG_ESB_MAX_PAYLOAD_LENGTH={payload_length}",
                "-DCONFIG_CONNECTION_TDMA=1",
                "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
                "-I", str(HOST / "concurrency"),
                "-I", str(ROOT / "src"), str(c), "-lm", "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
    env = dict(os.environ, RADIO_CASE="payload")
    env.pop("RADIO_SCENARIO", None)
    subprocess.run(["python3", str(ROOT / "tests/host/radio_sessions/run.py")], env=env, check=True)


if __name__ == "__main__":
    run()
