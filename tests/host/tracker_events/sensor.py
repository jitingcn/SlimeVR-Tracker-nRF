#!/usr/bin/env python3
"""Production motion/feed/publish/lifecycle bodies and real event scheduler."""
import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import (
    extract_block, extract_declaration_from_files, extract_define_from_files,
    extract_from_files, extract_match, extract_match_from_files, extract_span,
    extract_typedef_from_files, sensor_function, sensor_sources,
)

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get('SOURCE_ROOT', HERE.parents[2]))
spec = importlib.util.spec_from_file_location('event_leaves', HERE / 'run.py')
leaves = importlib.util.module_from_spec(spec)
spec.loader.exec_module(leaves)
sources = sensor_sources(ROOT, primary=os.environ.get('SENSOR_SOURCE'))
split_temperature = sources.has(r'^float sensor_last_imu_temperature\(void\)\s*\{')
power = (ROOT / 'src/system/power.c').read_text()


def function(name, source=None):
    if source is None:
        return sensor_function(sources, name)
    return extract_block(source, r'^(?:static )?(?:void|int|int64_t|bool|float|uint8_t|uint32_t) ' + re.escape(name) + r'\([^;]*?\)\s*\{')


def default_define(name):
    return f'#ifndef {name}\n{extract_define_from_files(sources, name)}\n#endif\n'


acquire = extract_span(
    function('sensor_loop'),
    r'^[ \t]*sensor_apply_calibration_frame\s*\(\s*\)\s*;',
    r'^[ \t]*if\s*\(\s*sensor_startup_discard_until_ms\s*>')
publish = function('sensor_loop_publish')
publish_policy = extract_span(
    publish, r'^[ \t]*float\s+q6\s*\[\s*4\s*\]\s*;',
    r'^[ \t]*sensor_diagnostics_output\s*\(')
transmit_policy = extract_span(
    publish, r'^[ \t]*bool\s+send_quat_data\s*=',
    r'^[ \t]*if\s*\(\s*now\s*-\s*last_retained_save_time\s*>=')
loop_tail = extract_match(function('sensor_loop'), r'^wait:\s*sensor_loop_apply_mode\(&frame\);\s*'
                          r'sensor_loop_wait\([^;]+\);\s*sensor_loop_leave\(\);')
watermark_init = extract_match(function('sensor_init'), r'^\s*uint8_t pin_config = sensor_fifo_start\(\);')
fifo_read = extract_span(function('sensor_loop_acquire'), r'^[ \t]*uint8_t \*rawData = sensor_fifo_raw_buffer;',
                         r'^[ \t]*sensor_loop_read_temperature\(')
packet_check = extract_span(function('sensor_loop_check_packets'), r'\bint64_t now_ms = k_uptime_get\(\);',
                            r'\bsensor_int_during_loop = false;', include_last=True)
fixture = r'''
#include <errno.h>
#include <math.h>
#include "util.h"
#include "sensor/motion_state.h"
#include "sensor/sensors_enum.h"
#define CONFIG_DYNAMIC_ACTIVE_TIMEOUT 1
#define CONFIG_SENSOR_ACCEL_OVERSAMPLING 1
#define CONFIG_USE_ACTIVE_TIMEOUT 1
#define CONFIG_SLEEP_ON_ACTIVE_TIMEOUT 1
#define CONFIG_USE_IMU_WAKE_UP 1
#define CONFIG_ACTIVE_TIMEOUT_DELAY 600000
#define CONFIG_ACTIVE_TIMEOUT_THRESHOLD 15000
#define CONFIG_ACTIVE_TIMEOUT_REPEAT_WAKE_COUNT 3
#define CONFIG_ACTIVE_TIMEOUT_REPEAT_WAKE_DELAY 15000
#define CONFIG_ACTIVE_TIMEOUT_IDLE_WAKE_DELAY 15000
#define CONFIG_SENSOR_LP_TIMEOUT 500
#define CONFIG_DELAY_SLEEP_ON_STATUS 1
#define IMU_INT_EXISTS 1
#define ARG_UNUSED(x) ((void)(x))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define K_NO_WAIT 0
#define STATUS_INTERVAL_MS 10000
#define K_FOREVER (-1)
struct host_mutex { int held; };
#define K_MUTEX_DEFINE(name) struct host_mutex name
static int host_mutex_lock(struct host_mutex *p, int timeout) {(void)timeout; p->held++; return 0;}
#define k_mutex_lock(p,t) host_mutex_lock((p),(t))
#define k_mutex_unlock(p) do {assert((p)->held>0);(p)->held--;} while(0)
struct k_sem {unsigned count, limit;};
#define K_SEM_DEFINE(name,initial,limit) struct k_sem name={initial,limit}
static void k_sem_give(struct k_sem *p) {if(p->count<p->limit) p->count++;}
#include "system/power_request.h"
#include "system/status.h"
static int status_state;
int get_status(enum sys_status mask) {return (status_state&mask)!=0;}
static bool test_mode, ota_active, ota_suppressed, raw_batch, mag_enabled;
static bool sampling, auto_cal, boot_cal, heated, imu_ready=true;
static uint8_t relay;
static bool test_mode_get(void) {return test_mode;}
static bool esb_ota_is_active(void) {return ota_active;}
static bool connection_get_ota_suppressed(void) {return ota_suppressed;}
static bool esb_ready(void) {return true;}
static uint8_t tdma_profile_get(void) {return relay;}
static bool sensor_calibration_sampling_pending(void) {return sampling;}
static bool sensor_tcal_boot_calibration_pending(void) {return boot_cal;}
static bool sensor_tcal_heated_busy(void) {return heated;}
static bool sensor_calibration_imu_ready(void) {return imu_ready;}
void set_sensor_fault(enum sys_sensor_fault fault) {
    assert(fault==SYS_SENSOR_FAULT_OTHER);
    status_state |= SYS_STATUS_SENSOR_ERROR;
}
#ifndef MAX
#define MAX(a,b) ((a)>(b)?(a):(b))
#endif
#define SENSOR_ACTIVITY_STARTUP_GUARD_MS 5000
#define CONFIG_ACTIVE_TIMEOUT_MEANINGFUL_MOTION_MS 3000
#define WDT_CHANNEL_SENSOR 0
#define SENSOR_LIFECYCLE_LOCK_TIMEOUT_MS 10000
#define SENSOR_ACTIVITY_TIMEOUT_MS 5000
#define K_MSEC(x) (x)
typedef int atomic_t;
#define atomic_set(p,v) (*(p)=(v))
#define atomic_get(p) (*(p))
#define atomic_clear(p) atomic_set(p,0)
#define FUSION_VQF 1
#define FUSION_EQF 2
static bool main_suspended, main_running=true, main_ok=true;
static int64_t last_mag_fusion_ticks;
static int output_ready;
static int sensor_thread_id, caller_thread;
typedef int *k_tid_t;
static k_tid_t sensor_suspend_owner;
static k_tid_t k_current_get(void) {return &caller_thread;}
enum sensor_thread_role { SENSOR_THREAD_NONE, SENSOR_THREAD_SCAN, SENSOR_THREAD_LOOP };
static enum sensor_thread_role sensor_thread_role = SENSOR_THREAD_LOOP;
static K_MUTEX_DEFINE(sensor_lifecycle_lock);
static K_MUTEX_DEFINE(sensor_activity_lock);
static K_SEM_DEFINE(sensor_loop_gate, 0, 1);
static unsigned suspended, resumed;
static bool detector_pending, detector_rest=true;
static float pose[4]={1},pose6[4]={1},q[4],sensor_loop_avg_a[3]={0,0,1};
static bool independent_heading, invalid_6d;
static float last_q[4]={1},last_lin_a[3],transmitted_q[4],transmitted_lin_a[3];
static int64_t last_sensor_send_time,last_suspend_attempt_time;
static float sensor_window_fused_angle_rad;
static unsigned sensor_window_publishes,transmissions;
static unsigned motion_wakes;
static void connection_signal_wake(void) {assert(!lock_depth); motion_wakes++;}
static uint16_t connection_pose_rate_tps(void) {return 0;}
static bool raw_collection_active;
static bool connection_get_data_collection(void) { return raw_collection_active; }
static bool connection_get_data_collection_batch(void) { return raw_batch; }
static void sensor_compute_device_and_reported_quat(float *src,float *device,float *reported) {
    memcpy(device,src,4*sizeof(float));memcpy(reported,src,4*sizeof(float));
}
static void sensor_rotate_sensor_vector_to_device_frame(float *src,float *out) {(void)src;(void)out;}
static void connection_update_sensor_data(float *pose,float *lin) {
    memcpy(transmitted_q,pose,sizeof(transmitted_q));
    memcpy(transmitted_lin_a,lin,sizeof(transmitted_lin_a));
    transmissions++;
}
static bool local_rest;
static unsigned auto_calibrations, tcal_motion_resets;
static float temp=20;
static int64_t last_data_time;
static float gyro_actual_time=.006f,accel_actual_time=.01f;
static float gyro_effective_time=.006f;
static bool sensor_session_woke_from_wom=true,sensor_session_meaningful_motion;
static struct sensor_activity_score sensor_session_activity_score={.last_update_ms=-1};
static struct {unsigned wom_idle_wake_streak;} retained_data;
static typeof(retained_data) *const retained=&retained_data;
static void retained_update(void) {}
static bool take_observation(bool *out) {
    bool available=detector_pending; detector_pending=false;
    if(available && out) *out=detector_rest;
    return available;
}
static void get_quat(float *out) {memcpy(out,pose,sizeof(pose));}
static void get_quat6(float *out) {
    memcpy(out,pose6,sizeof(pose6));
    if(invalid_6d) out[0]=NAN;
}
static void update_gyro(float *g,float dt) {(void)g;(void)dt;}
static void get_bias(float *out) {memset(out,0,3*sizeof(float));}
static void fusion_init(float g,float a,float m) {assert(g>0 && a>0 && (m>0)==mag_enabled);}
static struct {bool (*take_rest_observation)(bool*); void (*get_quat)(float*); void (*update_gyro)(float*,float); void (*get_quat6)(float*); bool (*get_quats)(float*,float*); void (*get_gyro_bias)(float*); void (*init)(float,float,float);}
    backend={take_observation,get_quat,update_gyro,get_quat6,NULL,get_bias,fusion_init};
static const typeof(backend) *sensor_fusion=&backend;
static int fusion_id=FUSION_VQF;
static void sensor_diagnostics_on_cal_gyro(float *g) {(void)g;}
static void sensor_calibration_set_consumer_ready(bool x) {(void)x;}
static void sensor_calibration_set_tcal_resting(bool x) {(void)x;}
static void connection_notify_mag_if_due(void) {}
static void watchdog_pause(int x) {(void)x; suspended++;}
static void watchdog_resume(int x) {(void)x; resumed++;}
static int64_t k_uptime_ticks(void) {return now_ms;}
static void sensor_update_sensor_state(enum sensor_rest_state rest);
static void sensor_tcal_continuous_motion_detected(void) {tcal_motion_resets++;}
static void sensor_tcal_boot_calibration_check(void) {}
static void sensor_tcal_check_auto_calibration(float t) {(void)t;auto_calibrations++;}
static bool sensor_tcal_get_auto_calibration(void) {return auto_cal;}
''' + extract_typedef_from_files(sources, 'sensor_loop_frame_t') + r'''
static void sensor_apply_calibration_frame(void) {}
static bool collection_failure, acquisition_failure;
static unsigned frame_waits, frame_acquires, frame_publishes;
static void sensor_loop_handle_data_collection(bool *active) {
    (void)active;
    if(collection_failure) main_ok=false;
}
static unsigned timed_waits, yields, idle_calls;
static int last_wait_ms;
static int k_sem_take(struct k_sem *p, int timeout) {
    if (timeout) {timed_waits++; last_wait_ms=timeout;}
    if (!p->count) return -EAGAIN;
    p->count--;
    return 0;
}
static void k_yield(void) {yields++;}
static void watchdog_feed(int channel) {assert(channel==WDT_CHANNEL_SENSOR); frame_waits++;}
static void sensor_life_mark_idle(void) {}
static void sensor_life_mark_busy(void) {}
static bool sensor_debug_is_active(void) {return false;}
static void sys_interface_idle(void) {idle_calls++;}
static float mag_feed_hz, processing_work_time_ema_ms;
static uint32_t mag_vqf_updates_since_status;
static int64_t last_status_time, max_loop_time;
static void sensor_loop_leave(void) {}
'''
fixture += '''
struct device;
struct gpio_callback;
static struct k_sem sensor_int_sem = {0, 1};
static uint32_t sensor_window_ints;
''' + function('sensor_interrupt_handler').replace(
    '{', '{\n    (void)dev; (void)cb; (void)pins;', 1) + '\n'
fixture += function('status_ready', (ROOT / 'src/system/status.c').read_text()) + '\n'
for pattern in (r'^static struct power_request_mailbox power_requests;',
                r'^static K_SEM_DEFINE\(power_wake_sem,.*?;',
                r'^static K_MUTEX_DEFINE\(power_plan_lock\);',
                r'^static (?:bool|int64_t) wom_[^;]+;',
                r'^#define WOM_ELIGIBILITY_LEASE_MS .*$'):
    fixture += '\n'.join(re.findall(pattern, power, re.MULTILINE)) + '\n'
for name in ('sys_cancel_WOM_locked', 'sys_cancel_WOM', 'sys_power_policy_lock',
             'sys_power_policy_unlock', 'sys_WOM_manual_pending', 'sys_wom_ready', 'sys_plan_WOM'):
    fixture += function(name, power) + '\n'
for name in ('sensor_sensor_mode', 'sensor_sensor_timeout'):
    fixture += extract_from_files(sources, rf'^enum\s+{name}\s*\{{', semicolon=True) + '\n'
fixture += extract_match_from_files(sources, r'^#if CONFIG_SENSOR_USE_LOW_POWER_2\s+'
                                     r'#define SENSOR_FIFO_RAW_BUFFER_SIZE [\s\S]*?^#endif') + '\n'
fixture += extract_match_from_files(sources, r'^static uint8_t sensor_fifo_raw_buffer\[[^;]+;') + '\n'
fixture += extract_define_from_files(sources, 'NO_PACKETS_TIMEOUT_MS') + '\n'
for name in ('sensor_mode', 'last_sensor_mode', 'sensor_timeout', 'was_ota_suppressed', 'sensor_actual_time',
             'sensor_fifo_threshold', 'sensor_fast_first_update_pending', 'sensor_update_time_ms',
             'sensor_fifo_max_interval', 'sensor_fifo_rest', 'sensor_fifo_drain_pending',
             'sensor_startup_discard_until_ms', 'sensor_int_timeouts', 'sensor_int_during_loop', 'packet_errors',
             'sensor_progress', 'sensor_recovery_pending', 'no_packets_since_ms', 'no_packets_timeout_logged'):
    fixture += extract_declaration_from_files(sources, name) + '\n'
fixture += r'''
enum { SENSOR_INTERFACE_DEV_IMU, SENSOR_INTERFACE_SPEC_SPI, SENSOR_INTERFACE_SPEC_I2C };
static int bus = SENSOR_INTERFACE_SPEC_SPI;
static int sensor_interface_get_spec(int dev) {assert(dev==SENSOR_INTERFACE_DEV_IMU); return bus;}
static uint16_t watermarks[16], fifo_records;
static unsigned watermark_writes, records_read;
static bool write_error, irq_during_write;
static uint8_t fake_setup_drdy(uint16_t threshold) {
    assert(watermark_writes < sizeof(watermarks)/sizeof(watermarks[0]));
    watermarks[watermark_writes++] = threshold;
    if (irq_during_write) sensor_interrupt_handler(NULL,NULL,0);
    return write_error ? 0 : 3;
}
static uint16_t fifo_read(uint8_t *data,uint16_t bytes) {
    assert(data==sensor_fifo_raw_buffer && bytes==sizeof(sensor_fifo_raw_buffer));
    uint16_t count=fifo_records;
    assert(count*20<=bytes);
    fifo_records=0;
    records_read+=count;
    return count;
}
static const struct { uint8_t (*setup_DRDY)(uint16_t); uint16_t (*fifo_read)(uint8_t*,uint16_t); }
    imu = {fake_setup_drdy, fifo_read};
static struct { typeof(imu) *imu; int imu_id; bool mag_available; } binding = {&imu,IMU_ICM45686,true};
'''
if split_temperature:
    fixture += function('sensor_last_imu_temperature') + '\n'
for name in ('sensor_fifo_rest_reset', 'sensor_fifo_watermark', 'sensor_fifo_fits', 'sensor_fifo_start',
             'set_update_time_ms', 'sensor_fifo_observe_gyro', 'sensor_loop_wait'):
    fixture += function(name) + '\n'
fixture += 'static uint8_t init_watermark(void) {\n' + extract_match(
    function('sensor_init'), r'^\s*sensor_fifo_rest_reset\(\);') + watermark_init + '\nreturn pin_config;\n}\n'
fixture += 'static void read_fifo(sensor_loop_frame_t *frame) {\n' + fifo_read + '\n}\n'
fixture += 'static void check_packets(sensor_loop_frame_t *frame) {\n' + packet_check + '\n}\n'
fixture += r'''
static void sensor_loop_apply_mode(const sensor_loop_frame_t *frame);
static void watermark_contracts(void) {
    sensor_actual_time = .002f;
    assert(sensor_update_time_ms == 13);
    assert(init_watermark() == 3 && watermark_writes == 1 && watermarks[0] == 1);
    sensor_loop_frame_t frame = {0};
    read_fifo(&frame);
    assert(watermark_writes == 1);
    fifo_records = 1;
    read_fifo(&frame);
    read_fifo(&frame);
    assert(watermark_writes == 2 && watermarks[1] == 6);
    sensor_mode = SENSOR_SENSOR_MODE_LOW_POWER;
    sensor_loop_apply_mode(&frame);
    assert(sensor_update_time_ms == 33 && watermark_writes == 3 && watermarks[2] == 16);
    sensor_mode = SENSOR_SENSOR_MODE_LOW_NOISE;
    sensor_loop_apply_mode(&frame);
    assert(sensor_update_time_ms == 13 && watermark_writes == 4 && watermarks[3] == 6);
    write_error = true;
    sensor_mode = SENSOR_SENSOR_MODE_LOW_POWER;
    sensor_loop_apply_mode(&frame);
    assert(!main_ok && sensor_recovery_pending && last_sensor_mode == SENSOR_SENSOR_MODE_LOW_NOISE);
    assert(sensor_update_time_ms == 13 && sensor_fifo_threshold == 6);
    main_ok = true; write_error = false; sensor_recovery_pending = 0; status_state = 0;
    sensor_mode = SENSOR_SENSOR_MODE_LOW_NOISE;
    watermark_writes = 0;
}
'''
fixture += function('connection_pose_min_send_interval_ms', (ROOT / 'src/connection/connection.c').read_text()) + '\n'
fixture += 'static int64_t wom_timeout_get_delay_ms(void) { return CONFIG_ACTIVE_TIMEOUT_DELAY; }\n'
fixture += function('sensor_uses_normal_timeout') + '\n'
fixture += function('sensor_get_active_timeout_delay') + '\n' + function('sensor_update_sensor_state') + '\n'
fixture += default_define('SENSOR_REST_ENTER_STABLE_MS') + default_define('SENSOR_REST_EXIT_MOTION_MS')
for name in ('rest_detector', 'sensor_motion_discontinuity_pending', 'sensor_rest_epoch', 'sensor_motion_state'):
    fixture += extract_declaration_from_files(sources, name) + '\n'
fixture += extract_from_files(sources, r'^struct\s+sensor_motion_freshness_cache\s*\{', semicolon=True) + '\n'
for name in ('sensor_motion_take_discontinuity', 'sensor_motion_reset', 'sensor_motion_frame_current',
             'sensor_rest_confirmed', 'sensor_motion_freshness_ms', 'sensor_motion_freshness_cached',
             'sensor_motion_gyro_freshness_ms', 'sensor_motion_accel_freshness_ms',
             'sensor_motion_channel_expired', 'sensor_motion_prepare', 'sensor_motion_quat_delta_sq',
             'sensor_motion_quat_angle', 'sensor_motion_observe', 'feed_calibrated_gyro',
             'sensor_update_session_motion'):
    fixture += function(name) + '\n'
fixture += function('sensor_lifecycle_lock_take') + '\n' + function('sensor_activity_quiesce') + '\n'
fixture += function('main_imu_suspend') + '\n' + function('main_imu_resume') + '\n'
fixture += r'''
#define CONFIG_SENSOR_MAG_ODR 50
static float mag_actual_time=.02f;
static int gyro_oversample_n=CONFIG_SENSOR_GYRO_OVERSAMPLING;
static void sensor_discard_partial_samples(void) {}
static void sensor_calibration_reset_gyro_reference(void) {}
static void sensor_mag_timing_reset(void) {}
static bool sensor_fusion_get_mag_ref(float *norm,float *dip) {(void)norm;(void)dip;return false;}
static void sensor_fusion_set_mag_ref(float norm,float dip) {(void)norm;(void)dip;}
static void sensor_finish_mag_fusion_restart(bool restart) {assert(restart);}
'''
fixture += extract_from_files(sources, r'^struct fusion_periods\s*\{', semicolon=True) + '\n'
fixture += function('sensor_fusion_periods') + '\n' + function('main_imu_restart') + '\n'
fixture += '#if CONFIG_SENSOR_REST_FIFO_MAX_MS\n#define CONFIG_SENSOR_TCAL_HEATED 1\n'
fixture += function('sensor_fifo_veto') + '\n#undef CONFIG_SENSOR_TCAL_HEATED\n'
fixture += function('sensor_fifo_rest_interval') + '\n#endif\n' + function('sensor_loop_apply_mode') + '\n'
fixture += r'''
static uint64_t sensor_window_acq_us, sensor_window_acq_max_us;
#define k_ticks_to_us_near64(x) (x)
static bool interrupt_acquire;
static void sensor_loop_acquire(sensor_loop_frame_t *frame) {
    frame_acquires++;
    if(acquisition_failure) {main_ok=false;return;}
    if(interrupt_acquire) {
        detector_pending=true;
        assert(main_imu_suspend()==0); assert(!detector_pending);
        now_ms+=2000; main_imu_resume();
    }
    frame->g_count=frame->a_count=1; detector_pending=true;
}
static void publish_observation(sensor_loop_frame_t *frame) {
    frame_publishes++;
    local_rest=false;
'''
fixture += publish_policy + 'local_rest=resting;\n' + transmit_policy + '\n}\n'
fixture += 'static void frame_once(void) { int64_t time_begin=now_ms; int acquisition_ms=sensor_update_time_ms; sensor_loop_frame_t frame={0};\n' + acquire
fixture += r'''
    sensor_motion_prepare(frame.sensor_epoch,now_ms);
    sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,accel_actual_time);
    publish_observation(&frame);
''' + loop_tail + r'''
}
static unsigned known,unknown,unavailable;
static void drain(unsigned duration) {
    uint32_t until=now_ms+duration;
    for(;now_ms<until;now_ms+=100) {
        struct tracker_event_tx tx;
        if(!tracker_events_select(now_ms,2,&tx)) continue;
        struct tracker_event event;
        assert(tracker_event_decode(tx.packet,sizeof(tx.packet),&event));
        assert(event.event==CAL_EVENT_STATE);
        if(event.phase<2) known++;
        else if(event.phase==2) unknown++;
        else unavailable++;
        tracker_events_complete(tx.token,true,now_ms);
    }
}
static void reset_motion(void) {
    atomic_clear(&sensor_motion_discontinuity_pending);
    raw_collection_active=false;
    sensor_motion_reset(); main_suspended=false;
    sys_cancel_WOM();status_state=0;
    sensor_mode=SENSOR_SENSOR_MODE_LOW_NOISE;sensor_timeout=SENSOR_SENSOR_TIMEOUT_IMU;
    last_data_time=last_sensor_send_time=0;
    independent_heading=invalid_6d=false;backend.get_quat6=get_quat6;
    sensor_session_woke_from_wom=true;
    sensor_session_meaningful_motion=false;
    gyro_actual_time=.006f; accel_actual_time=.01f; sensor_update_time_ms=6;
    now_ms=0; pose[0]=1;pose[1]=pose[2]=pose[3]=0;
    sensor_loop_avg_a[0]=sensor_loop_avg_a[1]=0;sensor_loop_avg_a[2]=1;
    memcpy(pose6,pose,sizeof(pose6));memcpy(last_q,pose,sizeof(last_q));
    memset(last_lin_a,0,sizeof(last_lin_a));
    local_rest=false;
}
static void yaw(float degrees) {
    float half=degrees*(3.14159265358979323846f/360.0f);
    pose[0]=cosf(half);pose[1]=pose[2]=0;pose[3]=sinf(half);
    if(!independent_heading) memcpy(pose6,pose,sizeof(pose6));
}
static bool sample(uint32_t at,int gyro,int accel,float degrees) {
    now_ms=at; yaw(degrees);
    sensor_loop_frame_t frame={.sensor_epoch=tracker_events_sensor_epoch(),.a_count=accel};
    sensor_motion_prepare(frame.sensor_epoch,now_ms);
    /* Actual feed glue: a large noisy/bias-laden gyro is irrelevant when
     * fused orientation is stable. Fusion payload itself is tested in gyro_feed. */
    if(gyro) {float g[3]={at%2 ? 100 : -100,55,-23};feed_calibrated_gyro(g,gyro_actual_time,&frame.g_count);}
    if(accel) sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,accel_actual_time);
    detector_pending=gyro||accel;
    publish_observation(&frame);
#if CONFIG_SENSOR_REST_FIFO_MAX_MS
    sensor_loop_apply_mode(&frame);
#endif
    return local_rest;
}
static float active_yaw_fixture(void) {
    struct sensor_rest_evidence evidence={.accel_valid=true};
    const float rad=3.14159265358979323846f/180.0f;
    for(float degrees=.001f;degrees<180;degrees+=.001f)
        if(sensor_motion_is_active(0,degrees*rad,&evidence)) return degrees;
    assert(!"no active orientation within physical range");
    return 0;
}
static void rest_motion_contracts(void) {
    const float exit_yaw=active_yaw_fixture();
    reset_motion();
    for(unsigned t=0;t<1000;t+=10) assert(!sample(t,1,1,0));
    assert(!sensor_rest_confirmed());
    assert(sample(1000,1,1,0) && sensor_rest_confirmed());
    unsigned wakes_before=motion_wakes;
    for(unsigned t=1010;t<1260;t+=10) assert(sample(t,1,1,exit_yaw+.05f));
    assert(motion_wakes==wakes_before);
    assert(!sample(1260,1,1,exit_yaw+.05f));
    assert(!sensor_rest_confirmed() && motion_wakes==wakes_before+1);
    reset_motion();
    assert(!sample(0,1,1,0));
    for(unsigned t=10;t<1000;t+=10) assert(!sample(t,1,1,.10f));
    assert(sample(1000,1,1,.10f));
    /* Anchor confirmed entry at .10deg, not the candidate's0deg. Choose a
     * pose above the policy's exit gate from0 but below it from .10deg. */
    for(unsigned t=1010;t<=1310;t+=10) assert(sample(t,1,1,exit_yaw+.05f));
    for(unsigned t=1320;t<1570;t+=10) assert(sample(t,1,1,exit_yaw+.15f));
    assert(!sample(1570,1,1,exit_yaw+.15f)); /* exit dwell from confirmed ref */
    reset_motion();
    for(unsigned t=0;t<=1500;t+=10)sample(t,1,1,0);
    sensor_loop_avg_a[0]=.30f/CONST_EARTH_GRAVITY;
    for(unsigned t=1510;t<=2510;t+=10)assert(sample(t,1,1,0));
    /* A short residual excursion cannot bypass250ms exit dwell. */
    reset_motion();
    /* A slow continuous rate must still cross the .6deg entry gate before the
     * 1000ms dwell: .25dps is now quiet long enough to legitimately enter. */
    for(unsigned t=0;t<8000;t+=6) assert(!sample(t,1,1,.75f*t/1000));
    reset_motion();
    for(unsigned t=0;t<=8000;t+=6) sample(t,1,1,(t/6)%2 ? .05f : -.05f);
    assert(local_rest && !sensor_session_meaningful_motion);
    assert(sensor_session_activity_score.value_ms==0);
    /* q/-q is the same orientation at both the rest and scoring layer. */
    sensor_loop_frame_t frame={.sensor_epoch=tracker_events_sensor_epoch(),.g_count=1,.a_count=1};
    for(unsigned i=0;i<40;i++) {
        now_ms+=6;sensor_motion_prepare(frame.sensor_epoch,now_ms);
        sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,accel_actual_time);
        for(unsigned j=0;j<4;j++)pose[j]=-pose[j];
        for(unsigned j=0;j<4;j++)pose6[j]=-pose6[j];
        publish_observation(&frame);assert(local_rest);
    }
    assert(!sensor_session_meaningful_motion);
    reset_motion();
    for(unsigned t=0;t<=10000;t+=6)sample(t,1,1,.003f*t);
    assert(sensor_session_meaningful_motion);
    tracker_events_sensor_invalidate(TRACKER_REST_RESET);
    sample(11000,1,1,180);
    assert(sensor_session_meaningful_motion); /* one-way session latch */
}
static void freshness_contracts(void) {
    reset_motion();
    for(unsigned t=0;t<=2000;t+=10) assert(!sample(t,1,0,0));
    reset_motion();
    for(unsigned t=0;t<=1500;t+=10) sample(t,1,1,0);
    unsigned before=auto_calibrations, resets_before=tcal_motion_resets;
    int64_t data_before=last_data_time;
    /* Fresh empty poll before sleep deadline: no new plan, no T-Cal reset. */
    assert(!sample(1510,0,0,0) && sensor_rest_confirmed());
    assert(auto_calibrations==before && tcal_motion_resets==resets_before);
    assert(!wom_planned && last_data_time==data_before);
    assert(sample(1520,1,1,0)); /* short hold does not erase established rest */
    assert(!sample(1560,1,0,0)); /* accel expired (>30ms), gyro alone cannot renew */
    assert(!sensor_rest_confirmed());
    assert((tcal_motion_resets>resets_before)==CONFIG_SENSOR_USE_TCAL);

    /* Fresh empty poll coinciding with forced pose TX and active WoM plan:
     * must preserve wom_planned and last_data_time without renewing lease. */
    reset_motion();
    for(unsigned t=0;t<=16990;t+=10) sample(t,1,1,0);
    assert(local_rest && wom_planned);
    unsigned tx_before=transmissions;
    int64_t eligible_before=wom_last_eligible;
    resets_before=tcal_motion_resets;
    data_before=last_data_time;
    before=auto_calibrations;
    assert(17000 - last_sensor_send_time == 500);
    assert(!sample(17000,0,0,0));
    assert(transmissions==tx_before+1);
    assert(last_data_time==data_before);
    assert(wom_planned && wom_last_eligible==eligible_before);
    assert(tcal_motion_resets==resets_before && auto_calibrations==before);
    /* Active veto on a fresh empty poll must still cancel WoM immediately. */
    raw_collection_active=true;
    assert(!sample(17005,0,0,0));
    assert(!wom_planned);
    raw_collection_active=false;

    /* FIFO discontinuity before an empty poll must NOT hold rest or WoM. */
    reset_motion();
    for(unsigned t=0;t<=17000;t+=10) sample(t,1,1,0);
    assert(local_rest && wom_planned);
    resets_before=tcal_motion_resets;
    atomic_set(&sensor_motion_discontinuity_pending, 1);
    assert(!sample(17010,0,0,0));
    assert(!wom_planned && !sensor_rest_confirmed());
    assert((tcal_motion_resets>resets_before)==CONFIG_SENSOR_USE_TCAL);
    /* Re-entering rest requires a full fresh 1000ms dwell after discontinuity. */
    assert(!sample(17020,1,1,0));
    reset_motion();
    for(unsigned t=0;t<=1500;t+=10) sample(t,1,1,0);
    assert(!sample(1530,0,1,0)); /* gyro expired (>22ms), accel alone cannot renew */
    reset_motion();
    for(unsigned t=0;t<=1400;t+=10) sample(t,1,1,0);
    for(unsigned t=1410;t<=4000;t+=10) assert(!sample(t,0,0,0));
    assert(!sample(4010,1,1,90));
    for(unsigned t=4020;t<5010;t+=10) assert(!sample(t,1,1,90));
    assert(sample(5010,1,1,90)); /* fresh1000ms dwell from the4010 resume. */
    assert(sensor_rest_confirmed());
    tracker_events_sensor_invalidate(TRACKER_REST_RESET);
    assert(!sensor_rest_confirmed());
    /* Healthy slower accel and33/100ms configured batches remain useful. */
    reset_motion();accel_actual_time=.05f;
    for(unsigned t=0;t<=1600;t+=10) sample(t,1,t%50==0,0);
    assert(local_rest);
    for(unsigned period=33;period<=100;period+=67) {
        reset_motion();sensor_update_time_ms=period;
        for(unsigned t=0;t<2000;t+=period)sample(t,1,1,0);
        assert(local_rest);
    }
}
static void angular_window_contracts(void) {
    reset_motion();
    float identity[4]={1,0,0,0};
    yaw(.015f); /*2.5dps over6ms, scalar rounds too close to1 for acos.*/
    assert(fabsf(sensor_motion_quat_angle(identity,pose)*180.0f/(float)M_PI/.006f-2.5f)<.0001f);
    bool rest;float rate,linear,lin[3]={0};
    for(unsigned t=0;t<=102;t+=6) {
        now_ms=t;yaw(.0025f*t);
        sensor_motion_prepare(tracker_events_sensor_epoch(),t);
        sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,.01f);
        assert(sensor_motion_observe(tracker_events_sensor_epoch(),1,1,pose,lin,t,&rest,&rate,&linear));
        if(t<102)assert(rate<0);else assert(fabsf(rate-2.5f)<.0001f);
    }
    sensor_session_activity_score.value_ms=500;
    tracker_events_sensor_invalidate(TRACKER_REST_RESET);
    now_ms=108;yaw(90);sensor_motion_prepare(tracker_events_sensor_epoch(),now_ms);
    sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,.01f);
    assert(sensor_motion_observe(tracker_events_sensor_epoch(),1,1,pose,lin,now_ms,&rest,&rate,&linear));
    assert(!rest && rate<0 && sensor_session_activity_score.value_ms==0);
    now_ms=1000;yaw(180);sensor_motion_prepare(tracker_events_sensor_epoch(),now_ms);
    sensor_rest_detector_update_accel(&rest_detector,sensor_loop_avg_a,.01f);
    assert(sensor_motion_observe(tracker_events_sensor_epoch(),1,1,pose,lin,now_ms,&rest,&rate,&linear));
    assert(!rest && rate<0);
}
static void magnetic_heading_sleep_contracts(void) {
    /* Keep 6D stationary while magnetic correction moves 9D beyond the
     * rest entry gate. Exercise the actual publisher and power planner. */
    reset_motion();independent_heading=true;
    sensor_session_woke_from_wom=false; /* full normal 10-minute policy */
    status_state=SYS_STATUS_USB_CONNECTED|SYS_STATUS_SERIAL_ACTIVE;
    assert(!status_ready());
    pose6[0]=2; /* publisher normalizes non-unit finite IMU attitude */
    unsigned before=transmissions;
    for(unsigned t=0;t<=602000;t+=10) {
        bool resting=sample(t,1,1,.75f*t/1000);
        if(t>=1000) assert(resting);
    }
    assert(wom_planned && wom_announced && wom_force);
    assert(power_requests.request==SYS_POWER_REQ_WOM_FORCE);
    assert(sensor_timeout==SENSOR_SENSOR_TIMEOUT_ACTIVITY_ELAPSED);
    assert(wom_deadline==last_data_time+600000 && now_ms>wom_deadline);
    assert(transmissions>before+600);
    assert(sensor_motion_quat_angle(transmitted_q,pose)<.01f);
    assert(sensor_motion_quat_angle(transmitted_q,pose6)>1);
    assert(fabsf(q[0]*q[0]+q[3]*q[3]-1)<.00001f);
    assert(!sensor_session_meaningful_motion && sensor_session_activity_score.value_ms==0);

    /* Heading correction must not promote an idle wake to real activity. */
    reset_motion();independent_heading=true;
    for(unsigned t=0;t<=17000;t+=10) sample(t,1,1,3.0f*t/1000);
    assert(local_rest && wom_planned && wom_force);
    assert(!sensor_session_meaningful_motion && sensor_session_activity_score.value_ms==0);

    reset_motion();sensor_session_woke_from_wom=false;
    for(unsigned t=0;t<=602000;t+=10) {
        assert(!sample(t,1,1,.75f*t/1000));
        assert(!wom_planned);
    }
    /* NULL is the EqF contract, not fabricated 6D: preserve legacy policy. */
    reset_motion();backend.get_quat6=NULL;
    for(unsigned t=0;t<=17000;t+=10) sample(t,1,1,0);
    assert(local_rest && wom_planned);
    reset_motion();backend.get_quat6=NULL;
    for(unsigned t=0;t<=17000;t+=10) assert(!sample(t,1,1,.75f*t/1000));
    assert(!wom_planned);

    /* Invalid available 6D and stale channels cannot earn sleep even with
     * valid corrected output continuing to transmit. */
    for(unsigned fault=0;fault<5;fault++) {
        reset_motion();independent_heading=true;sensor_session_woke_from_wom=false;
        for(unsigned t=0;t<=602000;t+=10) {
            if(t==2000) {
                if(fault==0) invalid_6d=true;
                if(fault==1) memset(pose6,0,sizeof(pose6));
                if(fault==2) pose6[0]=INFINITY;
            }
            sample(t,!(t>=2000 && fault==3),!(t>=2000 && fault==4),.75f*t/1000);
            if(t>=2100) assert(!local_rest && !wom_planned);
        }
        assert(output_ready && !wom_planned);
    }

    /* Non-finite linear acceleration must clear output_ready without poisoning
     * last_lin_a or publishing non-finite acceleration over transport. */
    reset_motion();
    sensor_loop_avg_a[0] = NAN;
    last_sensor_send_time = -2000;
    unsigned tx_before = transmissions;
    sample(10, 1, 1, 0);
    assert(!output_ready && transmissions == tx_before + 1);
    assert(v_finite(last_lin_a, 3) && v_finite(transmitted_lin_a, 3));
    assert(transmitted_lin_a[0] == 0.0f && transmitted_lin_a[1] == 0.0f && transmitted_lin_a[2] == 0.0f);
    sensor_loop_avg_a[0] = 0.0f;
}
static void pm_frame_failure_contracts(void) {
    unsigned waits=frame_waits, acquires=frame_acquires, publishes=frame_publishes;
    collection_failure=true;
    frame_once();
    assert(!main_ok && frame_waits==waits+1 && frame_acquires==acquires && frame_publishes==publishes);
    collection_failure=false; main_ok=true; acquisition_failure=true;
    frame_once();
    assert(!main_ok && frame_waits==waits+2 && frame_acquires==acquires+1 && frame_publishes==publishes);
    acquisition_failure=false; main_ok=true;
    frame_once();
    assert(frame_waits==waits+3 && frame_acquires==acquires+2 && frame_publishes==publishes+1);
}
#if CONFIG_SENSOR_REST_FIFO_MAX_MS
#include "test_fifo.c"
#else
int main(void) {
    assert(host_init()==0);
    watermark_contracts();
    sensor_interrupt_handler(NULL, NULL, 0);
    sensor_interrupt_handler(NULL, NULL, 0);
    assert(sensor_window_ints==2 && sensor_int_sem.count==1);
    interrupt_acquire=true;frame_once();
    assert(suspended==1 && resumed==1);
    assert(!detector_pending && !local_rest);
    drain(700);assert(known==0 && unknown>0);
    interrupt_acquire=false;frame_once();drain(300);assert(known>=2);
    unsigned before=known;
    assert(main_imu_suspend()==0);
    sensor_loop_frame_t stale={.sensor_epoch=tracker_events_sensor_epoch(),.g_count=1,.a_count=1};
    detector_pending=true;publish_observation(&stale);
    assert(!detector_pending && !local_rest);
    drain(700);assert(known==before);
    main_imu_resume();detector_pending=true;publish_observation(&stale);
    drain(700);assert(known==before && !local_rest);
    backend.take_rest_observation=NULL;frame_once();drain(300);
    assert(unavailable>0 && known>before);
    backend.take_rest_observation=take_observation;
    rest_motion_contracts();freshness_contracts();angular_window_contracts();
    pm_frame_failure_contracts();
    magnetic_heading_sleep_contracts();
    puts("PASS actual sensor rest/activity/freshness/local eligibility and epoch publication contracts");
}
#endif
'''
with tempfile.TemporaryDirectory(prefix='sensor-events-') as tmp:
    tmp = Path(tmp)
    (tmp / 'leaves.h').write_text(leaves.LEAVES)
    for name in ('kernel.h', 'spinlock.h', 'init.h', 'random/random.h', 'logging/log.h'):
        header = tmp / 'zephyr' / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text('#include "leaves.h"\n')
    c = tmp / 'sensor.c'
    c.write_text('#include "leaves.h"\n#include "' + str(ROOT / 'src/connection/tracker_events.c') + '"\n' + fixture + '\n#include "' + str(ROOT / 'src/util.c') + '"\n')
    binary = tmp / 'sensor'
    for tcal, maximum, low, oversampling in ((0, 0, 13, 1), (1, 0, 13, 1), (1, 24, 6, 1),
                                             (1, 24, 6, 4), (1, 16, 6, 1), (0, 24, 20, 1)):
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=gnu11', '-O0', '-g', '-DCONFIG_CONNECTION_RAW_COLLECTION=1', '-I', str(HERE),
            f'-DCONFIG_SENSOR_REST_FIFO_MAX_MS={maximum}', f'-DCONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS={low}',
            f'-DCONFIG_SENSOR_GYRO_OVERSAMPLING={oversampling}',
            '-DCONFIG_SENSOR_USE_MAGNETOMETER=1', f'-DCONFIG_SENSOR_USE_TCAL={tcal}',
            '-Wall', '-Wextra', '-Wno-unused-function', '-Wno-unused-variable',
            '-I', str(tmp), '-I', str(ROOT / 'src'), str(c),
            str(ROOT / 'src/sensor/motion_state.c'), '-lm', '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)

# The heater consumes a different, coherent temperature observation contract.
# Exercise production publication/getter/lifecycle bodies independently of the
# fusion event fixture; physical reads and the core gate are hardware leaves.
temperature_header = (ROOT / 'src/sensor/sensor.h').read_text()
observation = extract_block(temperature_header, r'struct sensor_temperature_observation \{', semicolon=True)
temperature_fixture = r'''
#include "util.h"
#define K_FOREVER (-1)
#define K_MUTEX_DEFINE(name) struct { bool held; } name
#define k_mutex_lock(lock, timeout) do { (void)(timeout); assert(!(lock)->held); (lock)->held=true; } while(0)
#define k_mutex_unlock(lock) do { assert((lock)->held); (lock)->held=false; } while(0)
#define atomic_get(ptr) (*(ptr))
#define CONFIG_SENSOR_TCAL_HEATED_MAX_TEMP_C 50
typedef struct { float raw_collect_temp_c; } sensor_loop_frame_t;
static unsigned reads, safety_checks;
static float next_temp=25;
static float read_temp(void) {reads++; return next_temp++;}
typedef struct { bool temp_reg_read; float (*temp_read)(void); } sensor_imu_t;
static sensor_imu_t imu={true,read_temp};
static float reported_temp;
static void connection_update_sensor_temp(float value) {reported_temp=value;}
static bool curve_ready;
static bool sensor_tcal_curve_apply_ready(void) {return curve_ready;}
#if CONFIG_SENSOR_TCAL_HEATED
static bool busy;
static bool sensor_tcal_heated_busy(void) {return busy;}
static void sensor_tcal_heated_check_safety(void) {safety_checks++;}
#endif
'''
temperature_fixture += extract_define_from_files(sources, 'SENSOR_TEMP_REG_READ_INTERVAL_MS') + '\n'
for name in ('temp', 'next_temp_read_ms', 'last_temp_time'):
    temperature_fixture += extract_declaration_from_files(sources, name) + '\n'
temperature_fixture += default_define('SENSOR_TCAL_TEMP_FILTER_TAU_MS')
temperature_fixture += default_define('SENSOR_TCAL_TEMP_CURVE_TAU_MS')
for name in ('sensor_tcal_temp', 'sensor_tcal_temp_raw', 'sensor_tcal_temp_filter_initialized',
             'sensor_tcal_temp_filter_last_ms'):
    temperature_fixture += extract_declaration_from_files(sources, name) + '\n'
temperature_fixture += '\n#if CONFIG_SENSOR_TCAL_HEATED\n'
temperature_fixture += extract_block((ROOT / 'src/sensor/calibration/tcal_heated.h').read_text(),
                                     r'enum tcal_heated_stop_reason \{', semicolon=True) + '\n'
temperature_fixture += r'''
static bool main_ok=true, main_suspended, power_ready=true, ota_active, suppressed, core_ready;
static int off_error;
static bool heater_power_ready(void) {return power_ready;}
static bool esb_ota_is_active(void) {return ota_active;}
static bool connection_get_ota_suppressed(void) {return suppressed;}
static void sensor_tcal_heated_set_ready(bool ready) {core_ready=ready;}
static enum tcal_heated_stop_reason abort_reason;
static int sensor_tcal_heated_abort(enum tcal_heated_stop_reason reason) {
    abort_reason=reason; core_ready=false; return off_error;
}
'''
if split_temperature:
    temperature_fixture += function('sensor_is_running') + '\n'
temperature_fixture += observation + '\n'
for name in ('temperature_observation_lock', 'temperature_lifecycle_lock', 'temperature_observation',
             'temperature_observation_valid', 'temperature_observation_enabled',
             'temperature_filter_epoch', 'temperature_epoch'):
    temperature_fixture += extract_declaration_from_files(sources, name) + '\n'
for name in ('sensor_get_imu_temperature_observation', 'sensor_temperature_invalidate',
             'sensor_temperature_resume', 'sensor_temperature_read_epoch', 'sensor_temperature_publish'):
    temperature_fixture += function(name) + '\n'
temperature_fixture += '#endif\n'
if not split_temperature:
    temperature_fixture += 'static const sensor_imu_t *sensor_imu=&imu;\n'
temperature_fixture += function('sensor_loop_read_temperature') + '\n'
temperature_fixture += r'''
static sensor_loop_frame_t frame;
static void poll_temp(uint32_t at) {
    now_ms=at;
#if CONFIG_SENSOR_TCAL_HEATED
    uint32_t epoch=sensor_temperature_read_epoch();
#endif
'''
temperature_fixture += '    sensor_loop_read_temperature(' + (
    '&imu, &frame.raw_collect_temp_c' if split_temperature else '&frame')
temperature_fixture += r'''
#if CONFIG_SENSOR_TCAL_HEATED
        , epoch, at-2
#endif
    );
}
int main(void) {
#if CONFIG_SENSOR_TCAL_HEATED
    struct sensor_temperature_observation sample={0};
    assert(sensor_get_imu_temperature_observation(NULL,2000)==-EINVAL);
    assert(sensor_get_imu_temperature_observation(&sample,-1)==-EINVAL);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    now_ms=100; sensor_tcal_temp_raw=25; sensor_tcal_temp=24.5f;
    sensor_temperature_resume();
    uint32_t epoch=sensor_temperature_read_epoch();
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==0);
    assert(sample.raw_c==25 && sample.filtered_c==24.5f && sample.sequence==1 && sample.sampled_at_ms==100);
    now_ms=2100;
    assert(sensor_get_imu_temperature_observation(&sample,2000)==0);
    now_ms++;
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    now_ms=99;
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    now_ms=2200;
    sensor_temperature_publish(epoch,now_ms); /* Equal numeric value, new read. */
    assert(sensor_get_imu_temperature_observation(&sample,2000)==0);
    assert(sample.sequence==2 && sample.sampled_at_ms==2200);
    assert(sensor_temperature_invalidate()==0);
    sensor_temperature_resume();
    sensor_temperature_publish(epoch,now_ms); /* In-flight read crossing stop. */
    assert(!core_ready && sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    epoch=sensor_temperature_read_epoch();
    main_suspended=true;
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    main_suspended=false; main_ok=false;
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    main_ok=true; sensor_tcal_temp_raw=NAN;
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    sensor_tcal_temp_raw=25; sensor_tcal_temp=INFINITY;
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    sensor_tcal_temp=24.5f;
    sensor_temperature_publish(epoch,now_ms);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==0 && sample.sequence==3);
    off_error=-ETIMEDOUT;
    assert(sensor_temperature_invalidate()==-ETIMEDOUT);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    puts("PASS actual temperature observation freshness, sequence, lifecycle and off-error contracts");
    off_error=0;
    sensor_temperature_resume();
#endif
    poll_temp(3000);
    assert(reads==1 && reported_temp==25);
    poll_temp(3039);
    assert(reads==1 && last_temp_time==3000 && frame.raw_collect_temp_c==25);
#if CONFIG_SENSOR_USE_TCAL
    assert(sensor_tcal_temp_filter_last_ms==3000);
#endif
#if CONFIG_SENSOR_TCAL_HEATED
    assert(safety_checks==2 && sensor_get_imu_temperature_observation(&sample,2000)==0);
    assert(sample.sequence==4 && sample.sampled_at_ms==2998);
#endif
    poll_temp(3040);
    assert(reads==2 && last_temp_time==3040);
#if CONFIG_SENSOR_USE_TCAL
    assert(sensor_tcal_temp_filter_last_ms==3040);
#endif
#if CONFIG_SENSOR_TCAL_HEATED
    busy=true;
    poll_temp(3046);
    assert(reads==3 && sensor_get_imu_temperature_observation(&sample,2000)==0);
    assert(sample.sequence==6 && sample.sampled_at_ms==3044 && sample.raw_c==27);
    busy=false;
    assert(sensor_temperature_invalidate()==0);
    sensor_temperature_resume();
    poll_temp(3052);
    assert(reads==4 && sensor_get_imu_temperature_observation(&sample,2000)==0);
    assert(sample.sequence==7 && sample.sampled_at_ms==3050 && sample.filtered_c==28);
#endif
    imu.temp_reg_read=false;
    unsigned before=reads;
    poll_temp(3058);
    poll_temp(3064);
    assert(reads==before+2 && last_temp_time==3064);
#if CONFIG_SENSOR_USE_TCAL
    next_temp=20; poll_temp(3063);
    assert(reported_temp==20);
    next_temp=30; poll_temp(3563);
    assert(fabsf(reported_temp-25)<1e-5f);
    curve_ready=true;
    next_temp=35; poll_temp(3663);
    assert(fabsf(reported_temp-30)<1e-5f);
    next_temp=40; poll_temp(3663);
    assert(fabsf(reported_temp-(30+10.0f/101))<1e-5f);
    next_temp=20; poll_temp(13663);
    assert(fabsf(reported_temp-(20+(10+10.0f/101)/101))<1e-5f);
    next_temp=40; poll_temp(23664);
    assert(reported_temp==40);
#endif
#if CONFIG_SENSOR_TCAL_HEATED
    assert(core_ready && sensor_get_imu_temperature_observation(&sample,2000)==0);
    next_temp=NAN; poll_temp(23665);
    assert(!core_ready && abort_reason==TCAL_HEATED_STOP_STALE_TEMP);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
    next_temp=35; poll_temp(23666);
    assert(core_ready && sensor_get_imu_temperature_observation(&sample,2000)==0);
    next_temp=60; poll_temp(23667);
    assert(!core_ready && abort_reason==TCAL_HEATED_STOP_OVERTEMP);
    assert(sensor_get_imu_temperature_observation(&sample,2000)==-EAGAIN);
#endif
    printf("PASS register temperature cadence and FIFO sampling (tcal=%d heated=%d)\n",
           CONFIG_SENSOR_USE_TCAL, CONFIG_SENSOR_TCAL_HEATED);
}
'''
with tempfile.TemporaryDirectory(prefix='sensor-temperature-') as tmp:
    tmp = Path(tmp)
    (tmp / 'leaves.h').write_text(leaves.LEAVES)
    c = tmp / 'temperature.c'
    # v_finite needs only the standard bool/size/int/memcpy declarations
    # already supplied by leaves.h, not util.c's unrelated Zephyr helpers.
    c.write_text('#include <math.h>\n#include "leaves.h"\n' + temperature_fixture +
                 '\n' + function('v_finite', (ROOT / 'src/util.c').read_text()) + '\n')
    binary = tmp / 'temperature'
    for tcal, heated in ((0, 0), (1, 0), (1, 1)):
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=gnu11', '-O2', '-ffast-math', '-g', '-Wall', '-Wextra',
            '-DCONFIG_CONNECTION_RAW_COLLECTION=1', '-DCONFIG_SENSOR_USE_MAGNETOMETER=1',
            f'-DCONFIG_SENSOR_USE_TCAL={tcal}', f'-DCONFIG_SENSOR_TCAL_HEATED={heated}',
            '-Wno-unused-function', '-Wno-unused-variable', '-I', str(tmp),
            '-I', str(ROOT / 'src'), str(c), '-lm', '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
