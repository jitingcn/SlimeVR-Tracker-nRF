#!/usr/bin/env python3
"""Compile current OTA/power bodies with hardware leaves stubbed, not copied logic."""

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import (SourceBundle, connection_sources, esb_sources, extract_block as block,
                       extract_declaration_from_files, extract_define_from_files, extract_from_files,
                       extract_match, extract_span, sensor_function, sensor_sources)
from connection_extract import connection_function, raw_scratch

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("TRACKER_SOURCE_ROOT", HERE.parents[2] / "src"))

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--ota-paths", action="store_true",
                    help="exercise staging, MCUboot and the RAM engine without sweeping sensor policies")
args = parser.parse_args()


def function(source, name):
    return block(source, rf"^(?:static )?(?:bool|int|int64_t|void|uint8_t) {re.escape(name)}\([^;\n]*\)[^\n]*\n\{{")


def radio_function(name):
    return extract_from_files(radio, rf"^(?:static )?(?:bool|int|int64_t|void|uint8_t) {re.escape(name)}\([^;{{]*\)\s*\{{")


power = (SRC / "system/power.c").read_text()
system = (SRC / "system/system.c").read_text()
ota = (SRC / "system/esb_ota.c").read_text()
ota_internal = (SRC / "system/esb_ota_internal.h").read_text()
sensor = sensor_sources(primary=SRC / "sensor/sensor.c")
ota_header = (SRC / "system/esb_ota.h").read_text()
tcal = (SRC / "sensor/calibration/tcal_runtime.c").read_text()
radio = esb_sources(primary=SRC / "connection/esb.c")
constants = "\n".join(re.findall(r"^#define OTA_.*$", ota_header, re.MULTILINE))
constants += "\n" + "\n".join(re.findall(r"^#define BOOTLOADER_SETTINGS_ADDR_.*$", ota_header, re.MULTILINE))
radio_header = SourceBundle([SRC / "connection/esb.h"])
constants += "\n" + "\n".join(extract_define_from_files(radio_header, name) for name in (
    "ESB_OTA_DATA_TYPE", "ESB_OTA_STATUS_TYPE", "ESB_OTA_FW_INFO_TYPE", "ESB_OTA_BEGIN_TYPE",
    "ESB_OTA_VERIFY_TYPE", "ESB_OTA_ACTIVATE_TYPE", "ESB_OTA_DATA_CRC32_TYPE"))
parts = [constants, block(ota, r"^enum ota_state \{", True),
         block(ota, r"^struct ota_context \{", True), "static struct ota_context ota;"]
parts.extend(re.findall(r"^static atomic_t ota_(?:reboot_pending|abort_requested);", ota, re.MULTILINE))
parts.extend(re.findall(r"^static (?:struct led_token ota_feedback|uint32_t ota_feedback_revision|bool ota_feedback_terminal|enum led_semantic ota_feedback_state);", ota, re.MULTILINE))
calibration_header = (SRC / "sensor/calibration/calibration.h").read_text()
parts.append(block(calibration_header, r"^static inline int sensor_operation_result\([^;{]*\)\s*\{", False))
for pattern in (r"^static struct power_request_mailbox power_requests;",
                r"^static K_SEM_DEFINE\(power_wake_sem,.*?;",
                r"^static K_MUTEX_DEFINE\(power_plan_lock\);",
                r"^static (?:bool|int64_t) wom_[^;]+;",
                r"^#define WOM_ELIGIBILITY_LEASE_MS .*$"):
    parts.extend(re.findall(pattern, power, re.MULTILINE))
parts.append("#if CONFIG_SENSOR_TCAL_HEATED\n" +
             re.search(r"^static atomic_t heater_power_terminal;", power, re.MULTILINE).group() +
             "\n" + function(power, "heater_power_ready") + "\n#endif")
parts.append(sensor_function(sensor, "main_imu_is_suspended"))
parts.append("#if CONFIG_SENSOR_USE_TCAL\n" +
             re.search(r"^static (?:bool|atomic_t) tcal_auto_calibration_enabled[^;]*;", tcal, re.MULTILINE).group() +
             "\n" + re.search(r"^static bool tcal_compensation_enabled[^;]*;", tcal, re.MULTILINE).group() +
             "\n" + function(tcal, "sensor_tcal_get_enabled") +
             "\n" + function(tcal, "sensor_tcal_get_auto_calibration") +
             "\n" + function(tcal, "sensor_tcal_set_auto_calibration") + "\n#endif")
parts.append(function(system, "sys_enter_poweroff"))
parts.append(function(power, "configure_system_off").replace(
    "configure_system_off(", "configure_system_off_body(", 1))
for name in ("sys_cancel_WOM_locked", "sys_cancel_WOM", "sys_power_policy_lock",
             "sys_power_policy_unlock", "sys_wom_timeout_change_begin",
             "sys_wom_timeout_change_end", "sys_WOM_manual_pending", "sys_wom_vetoed",
             "sys_request_WOM_now", "sys_wom_ready", "sys_plan_WOM",
             "sys_power_state_request", "sys_request_system_off", "sys_request_system_reboot",
             "sys_ota_reboot_reserve", "sys_ota_reboot_resolve", "sys_power_notice",
             "sys_WOM", "sys_system_off", "sys_system_reboot", "sys_reboot_prepared", "sys_battery_dock_system_off"):
    parts.append(function(power, name))
for name in ("sensor_sensor_mode", "sensor_sensor_timeout"):
    parts.append(extract_from_files(sensor, rf"^enum\s+{name}\s*\{{", semicolon=True))
for name in ("sensor_mode", "sensor_timeout", "was_ota_suppressed"):
    parts.append(extract_declaration_from_files(sensor, name))
# The sensor policy reads the dedicated WOM timeout storage leaf; the fixture
# only needs its legacy runtime default, not NVS persistence.
parts.append("static int64_t wom_timeout_get_delay_ms(void) { return CONFIG_ACTIVE_TIMEOUT_DELAY; }")
parts.append("#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP\n" +
             sensor_function(sensor, "sensor_uses_normal_timeout") + "\n#endif")
parts.append('#include "sensor/motion_state.h"')
parts.append(sensor_function(sensor, "sensor_get_active_timeout_delay"))
parts.append(sensor_function(sensor, "sensor_update_sensor_state").replace(
    "sensor_update_sensor_state", "sensor_update_sensor_state_enum", 1))
parts.append("static void sensor_update_sensor_state(bool resting) { sensor_update_sensor_state_enum(resting ? SENSOR_REST_OBSERVED : SENSOR_REST_INACTIVE); }")
flash = (SRC / "system/esb_ota_flash.c").read_text()
parts.append(function(flash, "esb_ota_flash_flush_page_buf"))
parts.append("#if OTA_USES_STAGING\n" + block(ota, r"^static struct esb_ota_page_buf ota_page_buf_view\(void\)\n\{") + "\n#endif")
# Firmware-info scheduling has its own host regression in relay/run_review3.py.
parts.append("static void ota_service_fw_info(void) {}")
for name in ("esb_ota_is_active", "esb_ota_get_status", "ota_update_led", "esb_ota_handle_data",
             "ota_abort_reserved",
             "esb_ota_handle_verify", "ota_activate_impl", "esb_ota_handle_activate",
             "esb_ota_request_abort", "ota_abort", "esb_ota_service", "esb_ota_periodic_status",
             "ota_begin_impl", "esb_ota_handle_begin", "esb_ota_process_rx_packet"):
    fn = function(ota, name)
    if name == "ota_activate_impl":
        fn = "#if OTA_USES_STAGING\n" + fn + "\n#endif"
    parts.append(fn)
parts.append("#if OTA_USE_RAM_ENGINE\n" + function(ota, "ota_launch_ram_engine") + "\n#endif")
# One bounded iteration through the actual no-transport early-continue path.
# Transport-ready paths are exercised by radio_sessions' full connection loop.
connection = connection_sources(primary=SRC / "connection/connection.c")
parts.extend(connection_function(connection, name) for name in (
    "connection_get_data_collection", "connection_get_data_collection_batch"))
parts.append("#if CONFIG_CONNECTION_RAW_COLLECTION")
parts.append(raw_scratch(connection))
parts.append(extract_declaration_from_files(connection, "raw_collection_lock"))
parts.extend(connection_function(connection, name) for name in (
    "connection_raw_collection_active", "connection_reset_raw_collection",
    "connection_set_data_collection", "connection_set_data_collection_batch",
    "connection_stop_raw_collection", "connection_raw_check_timeout"))
parts.append("#else")
parts.append(extract_match(ota, r"^union\s+raw_ota_scratch\s+raw_ota_scratch\s*;"))
parts.append("uint8_t raw_ota_scratch_owner;\n#endif")

thread = connection_function(connection, "connection_thread")
locals_source = "\n".join(extract_match(thread, rf"\b{kind}\s+{name}\b[^;{{}}]*;") for kind, name in (
    ("bool", "stream_clock_held"), ("int64_t", "last_led_publish_ms"),
    ("bool", "prev_led_radio"), ("bool", "prev_radio_ready")))
loop_head = r"\bwhile\s*\(\s*1\s*\)\s*\{"
no_transport = r"\bif\s*\(\s*!radio_ready\s*&&\s*!hid_ready\s*\)\s*\{"
loop = block(thread, loop_head)
prefix = extract_span(loop, loop_head, no_transport)
parts.append("static void connection_no_transport_iteration(void) {\n" + locals_source + "\n(void)prev_profile;\n" +
             re.sub(loop_head, "for (int step = 0; step < 1; step++) {", prefix, count=1) +
             block(loop, no_transport) +
             "\n(void)now;\nassert(!\"no-transport fixture unexpectedly admitted transport\");\n}\n}")
# Exercise the actual power-loop dispatch, including its completion semantics.
parts.append(function(power, "power_service_requests"))
parts.append("static void power_iteration(void) { power_service_requests(); }")
for name in ("esb_remote_cmd_tcal_auto_on", "esb_remote_cmd_tcal_auto_off"):
    parts.append(radio_function(name))
for name in ("esb_remote_cmd_ota_suppress", "esb_remote_cmd_ota_unsuppress"):
    parts.append("#if CONFIG_CONNECTION_RAW_COLLECTION\n" + radio_function(name) + "\n#endif")
parts.append(radio_function("esb_timeout_locked"))

with tempfile.TemporaryDirectory(prefix="tracker-ota-power-") as directory:
    temporary = Path(directory)
    (temporary / "zephyr").mkdir()
    (temporary / "zephyr/sys").mkdir()
    (temporary / "zephyr/sys/atomic.h").write_text("""
#pragma once
#include <stdatomic.h>
typedef atomic_int atomic_t;
#define atomic_get(value) atomic_load(value)
#define atomic_set(value, new_value) atomic_exchange(value, new_value)
#define atomic_inc(value) atomic_fetch_add(value, 1)
static inline bool atomic_cas(atomic_t *value, int expected, int desired) {
    return atomic_compare_exchange_strong(value, &expected, desired);
}
""")
    (temporary / "production.inc").write_text("\n\n".join(parts))
    config_start = ota_internal.index("/* ── Flash configuration")
    (temporary / "flash_config.inc").write_text(ota_internal[config_start:ota_internal.rindex("#endif")])
    (temporary / "zephyr/kernel.h").write_text("""
#pragma once
#include <stdint.h>
#include <assert.h>
#include <stddef.h>
typedef struct k_thread *k_tid_t;
/* Zephyr k_mutex is recursive; the sensor policy holds the plan lock while the
 * ordinary plan/cancel helpers re-enter it, so model a lock depth. */
struct k_mutex { int locked; };
#define K_MUTEX_DEFINE(name) struct k_mutex name
#define K_FOREVER (-1)
static void (*before_mutex_lock)(void);
static inline void k_mutex_lock(struct k_mutex *mutex, int timeout) {
    (void)timeout;
    if (mutex->locked == 0 && before_mutex_lock) {
        void (*callback)(void) = before_mutex_lock;
        before_mutex_lock = NULL;
        callback();
    }
    mutex->locked++;
}
static inline void k_mutex_unlock(struct k_mutex *mutex) {
    assert(mutex->locked > 0); mutex->locked--;
}
struct k_sem { unsigned count; };
#define K_SEM_DEFINE(name, initial, maximum) struct k_sem name = { initial }
static inline void k_sem_give(struct k_sem *sem) { sem->count = 1; }
static int64_t now_ms;
static inline int64_t k_uptime_get(void) { return now_ms; }
static void (*sleep_observer)(int);
static inline void k_msleep(int ms) {
    if (sleep_observer) { sleep_observer(ms); }
    now_ms += ms;
}
""")
    (temporary / "zephyr/spinlock.h").write_text("""
#pragma once
#include <assert.h>
struct k_spinlock { bool locked; };
typedef int k_spinlock_key_t;
static inline int k_spin_lock(struct k_spinlock *lock) {
    assert(!lock->locked); lock->locked = true; return 0;
}
static inline void k_spin_unlock(struct k_spinlock *lock, int key) {
    (void)key; assert(lock->locked); lock->locked = false;
}
""")
    configurations = [(variant, "uf2") for variant in ((1, 3, 33) if args.ota_paths else range(130))]
    configurations += [(1, "xiao"), (33, "xiao"), (1, "bare"), (1, "nrf52833")]
    if args.ota_paths:
        configurations += [(1, "no-raw"), (1, "no-ota")]
    layouts = {
        # Code partition offset, size, storage offset and expected OTA limit.
        "uf2": (0x1000, 0xed000, 0xee000, 0xee000),
        "xiao": (0x27000, 0xbf000, 0xe6000, 0xe6000),
        "bare": (0, 0xfa000, 0xfa000, 0xee000),
        "nrf52833": (0x1000, 0x6d000, 0x6e000, 0x6e000),
        "no-raw": (0x1000, 0xed000, 0xee000, 0xee000),
        "no-ota": (0x1000, 0xed000, 0xee000, 0),
    }
    for variant, layout in configurations:
        mcuboot, imu_int = (variant // 2) % 2, variant % 2 if variant < 128 else 1
        low_power_2 = (variant // 4) % 2
        active_delay = 5000 if (variant // 8) % 2 else 90000
        heated = (variant // 16) % 2
        forced_ram = (variant // 32) % 2
        tcal_enabled = (variant // 64) % 2
        if forced_ram and mcuboot:
            continue
        binary = temporary / f"ota-power-{layout}-{variant}"
        offset, size, storage, limit = layouts[layout]
        command = shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-Wno-unused-function",
            "-Wno-pointer-to-int-cast", "-g", "-O1",
            *(["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
              if os.environ.get("HOST_SANITIZERS", "1") != "0" else []),
            "-fno-pie", "-no-pie",
            "-Wl,--defsym,_flash_used=0x40000",
            f"-Wl,--defsym,__rom_region_start={offset:#x}",
            f"-DHOST_CODE_OFFSET={offset:#x}", f"-DHOST_CODE_SIZE={size:#x}",
            f"-DHOST_OFFSET_storage_partition={storage:#x}", f"-DHOST_EXPECTED_APP_END={limit:#x}",
            f"-DHOST_HAS_slot1_partition={mcuboot}",
            f"-DADAFRUIT_BOOTLOADER={1 - mcuboot}",
            *([ "-DCONFIG_BOOTLOADER_MCUBOOT=1" ] if mcuboot else []),
            f"-DIMU_INT_EXISTS={imu_int}",
            f"-DCONFIG_SENSOR_USE_LOW_POWER_2={low_power_2}",
            f"-DCONFIG_ACTIVE_TIMEOUT_DELAY={active_delay}",
            f"-DCONFIG_SENSOR_TCAL_HEATED={heated}",
            f"-DCONFIG_SENSOR_USE_TCAL={tcal_enabled}",
            f"-DCONFIG_USE_IMU_WAKE_UP={int(variant != 128)}",
            f"-DCONFIG_SLEEP_ON_ACTIVE_TIMEOUT={int(variant < 128)}",
            f"-DHOST_MANUAL_ONLY={int(variant >= 128)}",
            *([f"-DCONFIG_SOC_NRF{52833 if layout == 'nrf52833' else 52840}=1"]
              if layout != "no-ota" else []),
            f"-DOTA_BL_SUPPORTED={int(layout != 'no-ota' and not mcuboot)}",
            f"-DCONFIG_ESB_OTA_FORCE_RAM_ENGINE={forced_ram}",
            f"-DCONFIG_CONNECTION_RAW_COLLECTION={int(layout != 'no-raw')}", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
            "-I", str(temporary), "-I", str(SRC), str(HERE / "test_ota_power.c"),
            "-o", str(binary),
        ]
        subprocess.run(command, check=True)
        subprocess.run([str(binary)], check=True)
