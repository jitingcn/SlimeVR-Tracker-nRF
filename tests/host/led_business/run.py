#!/usr/bin/env python3
"""Exercise actual button feedback, OTA ownership and heated durability boundaries."""
import argparse
from pathlib import Path
import os
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import (
    extract_block, extract_define_from_files, extract_from_files, extract_match, extract_span,
    sensor_function, sensor_sources,
)

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / "src"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--fixture", help="Run only the named C fixture (all its production variants)")
args = parser.parse_args()
system = (SRC / "system/system.c").read_text()
status = (SRC / "system/status.c").read_text()
sensor = sensor_sources(SRC.parent)
power = (SRC / "system/power.c").read_text()
main = (SRC / "main.c").read_text()
heated = (SRC / "sensor/calibration/tcal_heated.c").read_text()
calibration = (SRC / "sensor/calibration/calibration.h").read_text()
ota = (SRC / "system/esb_ota.c").read_text()
ota_header = (SRC / "system/esb_ota.h").read_text()
ota_flash_header = (SRC / "system/esb_ota_flash.h").read_text()


def function(source, name):
    return extract_block(source, rf"^[a-zA-Z_][^;\n]*\b{re.escape(name)}\([^;\n]*\)[^\n]*\n\{{")


def declaration(source, name):
    return extract_block(source, rf"^(?:enum|struct) {re.escape(name)} \{{", semicolon=True)


start = system.index("/* Deferred NVS slots for warm-durable IDs")
end = system.index("\nvoid sys_read(", start)
production = system[start:end]
production += "\n" + function(calibration, "sensor_calibration_result")
production += "\n" + function(heated, "heat_feedback_finish_locked")
production += "\n" + function(heated, "sensor_tcal_feedback_persisted")
ota_production = "\n".join(re.findall(r"^#define OTA_(?:STATUS_[A-Z_]+|BEGIN_PACKET_SIZE|BOARD_TARGET_MAX|TIMEOUT_MS) +.*$", ota_header, re.MULTILINE))
ota_production += "\n" + re.search(r"^#define OTA_FLASH_PAGE_SIZE +.*$", ota_flash_header, re.MULTILINE).group()
ota_production += "\n" + declaration(ota, "ota_state") + "\n" + declaration(ota, "ota_context")
ota_production += "\nstatic struct ota_context ota;\nstatic atomic_t ota_reboot_pending;\nstatic atomic_t ota_abort_requested;\n"
ota_production += "\n".join(re.findall(r"^static (?:struct led_token ota_feedback|uint32_t ota_feedback_revision|bool ota_feedback_terminal|enum led_semantic ota_feedback_state);", ota, re.MULTILINE))
# Firmware-info scheduling is covered by relay/run_review3.py.
ota_production += "\nstatic void ota_service_fw_info(void) {}\n"
for name in ("esb_ota_is_active", "ota_update_led", "ota_abort_reserved", "ota_activate_impl",
             "esb_ota_handle_activate", "esb_ota_request_abort", "ota_abort", "esb_ota_service"):
    ota_production += "\n" + function(ota, name)
begin = function(ota, "ota_begin_impl")
ota_production += "\n" + begin[:begin.index("\t/* Validate CRC-8 */")] + "\treturn 0;\n}"
ota_production += "\n" + function(ota, "esb_ota_handle_begin")
control = system[system.index("#define CONTROL_BUTTON "):system.index("static void control_thread(void);")]
control += "\n".join(function(system, name) for name in (
    "button_interrupt_handler", "button_release_consume", "button_press_cancel", "button_status_clear_if_idle",
))
control += "\n" + system[system.index("struct button_exit {"):system.index("static int sys_gpio_init(void)")]
button_production = function(status, "status_ready") + "\n" + control
manual_production = function(system, "sys_enter_poweroff") + "\n"
manual_production += "\n".join(function(power, name) for name in (
    "sys_power_state_request", "sys_request_system_off", "sys_request_system_reboot", "sys_user_reboot",
    "sys_exit_feedback_allowed", "sys_power_notice", "sys_system_off", "sys_reboot_prepared", "sys_system_reboot",
))
manual_production += "\n" + control + function(system, "sys_user_shutdown")
manual_production += "\n" + function(system, "sys_command_shutdown_request")
status_fault_production = status[
    status.index("static atomic_t status_state;"):status.index("\nLOG_MODULE_REGISTER")
]
status_fault_production += "\n" + "\n".join(function(status, name) for name in (
    "status_update", "set_status", "set_sensor_fault", "set_sensor_fault_if_unset",
    "get_status", "status_ready",
))
scan = sensor_function(sensor, "sensor_scan")
detected = extract_block(scan, r"\bif\s*\(\s*imu_id\s*>=\s*0\s*\)\s*\{")
missing = extract_block(scan, r"\belse\s*\{(?=\s*sensor_scan_clear\s*\()")
success = extract_match(scan, r"\breturn\s+0\s*;\s*\}\Z")
sensor_fault_production = extract_from_files(sensor, r"^struct sensor_binding\s*\{", semicolon=True) + "\n"
sensor_fault_production += "static struct sensor_binding binding;\n"
sensor_fault_production += "static int host_sensor_scan_result(struct sensor_binding *binding, int imu_id) {\n"
sensor_fault_production += detected + " " + missing + "\n" + success + "\n"
sensor_fault_production += sensor_function(sensor, "sensor_bind_devices") + "\n"
sensor_fault_production += sensor_function(sensor, "sensor_scan_thread") + "\n"
loop = sensor_function(sensor, "sensor_loop")
sensor_fault_production += "static void host_sensor_outer_init_failure(int err) {\n"
sensor_fault_production += extract_block(loop, r"\bif\s*\(\s*err\s*\)\s*\{") + "\n}\n"
sensor_fault_production += extract_define_from_files(sensor, "NO_PACKETS_TIMEOUT_MS") + "\n"
packets = sensor_function(sensor, "sensor_loop_check_packets")
sensor_fault_production += "static void host_sensor_packet_check(const struct host_sensor_frame *frame) {\n"
sensor_fault_production += extract_span(
    packets, r"\bint64_t\s+now_ms\s*=\s*k_uptime_get\s*\(\s*\)\s*;",
    r"\bsensor_int_during_loop\s*=\s*false\s*;", include_last=True,
) + "\n}\n"
with tempfile.TemporaryDirectory(prefix="tracker-led-business-") as directory:
    temporary = Path(directory)
    (temporary / "production.inc").write_text(production)
    (temporary / "ota_production.inc").write_text(ota_production)
    (temporary / "button_production.inc").write_text(button_production)
    (temporary / "manual_production.inc").write_text(manual_production)
    (temporary / "status_fault_production.inc").write_text(status_fault_production)
    (temporary / "sensor_fault_production.inc").write_text(sensor_fault_production)
    reset_mode = function(system, "sys_reset_mode").replace("void sys_reset_mode", "static void tracker_reset_mode", 1)
    (temporary / "startup_production.inc").write_text(reset_mode + "\n" + function(main, "main"))
    (temporary / "zephyr").mkdir()
    for header in ("kernel.h", "spinlock.h"):
        (temporary / "zephyr" / header).write_text("#pragma once\n")
    fixtures = (
        ("test_heated_persistence.c", ()),
        ("test_ota_identity.c", ()),
        ("test_sensor_fault.c", ()),
        ("test_button_ack.c", ("-DCONFIG_USER_EXTRA_ACTIONS=0",)),
        ("test_button_ack.c", ("-DCONFIG_USER_EXTRA_ACTIONS=1",)),
        ("test_manual_exit.c", ("-DCONFIG_USER_EXTRA_ACTIONS=0", "-DUSER_SHUTDOWN_ENABLED=1")),
        ("test_manual_exit.c", ("-DCONFIG_USER_EXTRA_ACTIONS=1", "-DUSER_SHUTDOWN_ENABLED=1")),
        ("test_manual_exit.c", ("-DCONFIG_USER_EXTRA_ACTIONS=1", "-DUSER_SHUTDOWN_ENABLED=0")),
        ("test_manual_exit.c", ("-DCONFIG_USER_EXTRA_ACTIONS=1", "-DUSER_SHUTDOWN_ENABLED=1", "-DUSB_DEVICE_ENABLED=1")),
    )
    if args.fixture and args.fixture not in {fixture for fixture, _ in fixtures}:
        parser.error(f"unknown fixture: {args.fixture}")
    for index, (fixture, defines) in enumerate(fixtures):
        if args.fixture and fixture != args.fixture:
            continue
        binary = temporary / f"{Path(fixture).stem}_{index}"
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) + list(defines) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-parameter",
            "-g", "-fsanitize=address,undefined", "-fno-pie", "-no-pie",
            "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1", "-DOTA_USES_STAGING=1",
            f"-I{temporary}", f"-I{HERE.parent / 'led_sync'}",
            str(HERE / fixture), *(str(SRC / "system" / name) for name in ("led_policy.c", "led_behavior.c", "led_timeline.c")),
            "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
