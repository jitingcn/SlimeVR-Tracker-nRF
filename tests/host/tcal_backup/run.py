#!/usr/bin/env python3
"""Real T-Cal backup CLI, parser, model refresh and MLS/LUT; modeled NVS/HW.

Default executes sanitizer and fast-math variants. --export FILE emits a full
model payload file; --smoke FILE erases the modeled RAM/NVS and feeds the whole
line through the production UART IRQ and worker, then cold-restores the records.
"""
import argparse
import base64
import os
from pathlib import Path
import re
import shlex
import subprocess
import struct
import sys
import tempfile
import zlib

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2])).resolve()
sys.path.insert(0, str(HERE.parent / "harness/python"))
from c_extract import (
    SourceBundle, console_sources, extract_declaration_from_files, extract_define_from_files,
    extract_from_files, extract_match_from_files, extract_typedef_from_files, system_sources,
    tcal_sources,
)
from console_extract import console_editor, console_function, console_reset_state, console_table


def function(sources, name):
    return extract_from_files(
        sources,
        r"^(?:static\s+)?(?:(?:void|bool|int|float|size_t|uint32_t|sensor_tcal_apply_mode_t)\s+|const\s+char\s*\*\s*)"
        rf"{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{",
    )


def runtime_code(runtime, header):
    return "\n\n".join([
        *(extract_define_from_files(header, name) for name in (
            "TCAL_HYSTERESIS_EMA_RISING", "TCAL_HYSTERESIS_EMA_FALLING", "TCAL_HYSTERESIS_EMA_UNKNOWN")),
        extract_typedef_from_files(header, "tcal_temp_direction_t"),
        extract_declaration_from_files(runtime, "tcal_current_direction"),
        extract_declaration_from_files(runtime, "tcal_direction_ref_temp"),
        *(function(runtime, name) for name in (
            "sensor_tcal_reset_direction", "sensor_tcal_track_direction", "sensor_tcal_blend_point",
            "sensor_tcal_refresh_apply_cache", "sensor_tcal_clear_doffset",
            "sensor_tcal_refresh_model", "sensor_tcal_get_apply_mode",
            "sensor_tcal_get_apply_mode_name", "sensor_tcal_runtime_init_from_retained")),
    ])


def backup_code(runtime):
    return "\n\n".join([
        extract_define_from_files(runtime, "TCAL_BACKUP_MAGIC"),
        extract_define_from_files(runtime, "TCAL_BACKUP_TIMEOUT_MS"),
        extract_from_files(runtime, r"^struct\s+tcal_backup_packet\s*\{", semicolon=True),
        extract_match_from_files(runtime, r"^BUILD_ASSERT\s*\(\s*sizeof\s*\(\s*struct\s+tcal_backup_packet\s*\)[^;]*;"),
        extract_define_from_files(runtime, "TCAL_BACKUP_TEXT_SIZE"),
        extract_define_from_files(runtime, "TCAL_BACKUP_DATA_CHARS"),
        "#if defined(CONFIG_HEAP_MEM_POOL_SIZE)",
        extract_match_from_files(runtime, r"^BUILD_ASSERT\s*\(\s*CONFIG_HEAP_MEM_POOL_SIZE\b[^;]*;"),
        "#endif",
        *(extract_declaration_from_files(runtime, name) for name in (
            "tcal_backup_alphabet", "tcal_backup", "tcal_backup_input_loss_generation")),
        *(function(runtime, name) for name in (
            "sensor_tcal_backup_input_generation", "sensor_tcal_backup_input_lost",
            "sensor_tcal_backup_active", "sensor_tcal_backup_input_byte",
            "tcal_backup_validate", "tcal_backup_apply", "sensor_tcal_backup_process",
            "sensor_tcal_backup_command")),
        function([ROOT / "src/parse_args.c"], "parse_args"),
    ])


def check_crc(path):
    lines = path.read_text().splitlines()
    assert len(lines) == 1 and len(lines[0]) == 1528
    packet = base64.b64decode(lines[0], validate=True)
    assert base64.b64encode(packet).decode() == lines[0]
    assert struct.unpack_from("<4I", packet) == (0x324C4354, 10, 45, 2)
    assert len(packet) == 24 + 70 * 16
    words = struct.unpack("<286I", packet)
    assert struct.pack("<286I", *words) == packet
    expected = zlib.crc32(packet[:-4])
    assert words[-1] == expected
    print(f"independent Python canonical LE bytes/one-line CRC-32 OK: {expected:08x}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--export", type=Path)
    mode.add_argument("--smoke", type=Path)
    mode.add_argument("--rtt", action="store_true", help="run only the real RTT line-reader regression")
    args = parser.parse_args()
    calibration_dir = ROOT / "src/sensor/calibration"
    runtime = tcal_sources(ROOT)
    runtime_header = SourceBundle([calibration_dir / "tcal_runtime.h"])
    production = runtime_code(runtime, runtime_header)
    backup = backup_code(runtime)
    console = console_sources(ROOT)
    console_parts = [console_editor(console), console_reset_state(console)]
    console_parts += [console_function(console, name) for name in ("console_reject", "console_require_args", "parse_on_off")]
    console_parts += ["#if CONFIG_SENSOR_TCAL_HEATED\n" + console_function(console, "console_cmd_tcal_heat") + "\n#endif",
                      console_function(console, "console_cmd_tcal"),
                      console_table(console, {"console_cmd_tcal"})]
    console_parts += [console_function(console, name) for name in (
        "console_serial_start", "console_serial_end", "console_serial_close", "console_serial_stop")]
    worker = console_function(console, "console_thread")
    console_production = "\n\n".join([*console_parts, worker])
    rtt_worker = worker.replace("console_thread(void)", "console_rtt_thread(void)", 1)
    zephyr = Path(os.environ.get("ZEPHYR_BASE", (ROOT.parent / "sdk-nrf").resolve().parent / "zephyr"))
    crc_source = (zephyr / "subsys/crc/crc32_sw.c").read_text()
    calibration = SourceBundle([calibration_dir / "calibration.c"])
    header = SourceBundle([calibration_dir / "calibration.h"])
    ownership = '#include "ownership.h"\n'
    for name in ("TCAL_ACCUM_FLUSH_INTERVAL_MS", "TCAL_ACCUM_MIN_SAMPLES", "TCAL_ACCUM_TEMP_DRIFT_MAX",
                 "TCAL_ACCUM_GYRO_RANGE_THRESHOLD", "TCAL_ACCUM_GYRO_MOTION_WINDOW_MS",
                 "TCAL_ACCUM_ROBUST_BLOCKS", "TCAL_ACCUM_ROBUST_MIN_BLOCKS", "TCAL_ACCUM_ROBUST_FLOOR_DPS",
                 "TCAL_ACCUM_ROBUST_MAD_SCALE", "TCAL_ACCUM_RETAIN_PERCENT", "TCAL_SAVE_SIGNIFICANCE_THRESHOLD"):
        ownership += extract_define_from_files(runtime, name) + "\n"
    ownership += "#if CONFIG_SENSOR_TCAL_HEATED\n"
    ownership += extract_define_from_files(runtime, "TCAL_ACCUM_SLOT_CONFIRM_MS") + "\n#endif\n"
    ownership += extract_define_from_files([calibration_dir / "bias_collect.h"],
                                           "BIAS_COLLECT_ACCEL_MOTION_THRESHOLD") + "\n"
    for constant in ("TCAL_ACCUM_ACCEL_MOTION_THRESHOLD", "TCAL_WRITE_DTDT_MAX_C_PER_S",
                     "TCAL_ACCUM_ACCEL_PEEK_DIV"):
        ownership += extract_define_from_files(runtime_header, constant) + "\n"
    for name in ("sensor_calibration_request_id", "cal_request_origin"):
        ownership += extract_from_files(header, rf"^enum\s+{name}\s*\{{", semicolon=True) + "\n"
    for name in ("calibration_mag_pending", "sensor_calibration_maintenance_begin",
                 "sensor_calibration_maintenance_end", "calibration_request_locked",
                 "sensor_calibration_request"):
        ownership += function(calibration, name) + "\n"
    for name in ("tcal_accum", "tcal_accum_reset_generation", "tcal_accum_seen_reset_generation",
                 "tcal_pending_point"):
        ownership += extract_declaration_from_files(runtime, name) + "\n"
    for name in ("tcal_accum_reset", "tcal_accum_request_reset", "tcal_accum_apply_reset",
                 "sensor_tcal_get_auto_calibration", "update_tcal_state", "tcal_save_point",
                 "tcal_pending_point_retry", "tcal_accum_check_accel", "tcal_accum_median",
                 "tcal_accum_commit_blocks", "tcal_accum_flush", "tcal_accum_feed",
                 "sensor_tcal_feed_continuous_sample", "sensor_tcal_continuous_motion_detected"):
        ownership += function(runtime, name) + "\n"
    # Both preprocessor branches open the same if block and share its closing brace.
    for name in ("sensor_tcal_clear", "sensor_tcal_remove_point"):
        ownership += extract_match_from_files(
            calibration, rf"^int\s+{name}\s*\([^;{{}}]*\)\s*\{{(?:[^\n]*\n)*?^\}}"
        ) + "\n"
    system = system_sources(ROOT)
    ownership += "#define k_mutex_lock system_storage_lock\n#define k_mutex_unlock system_storage_unlock\n"
    ownership += function(system, "sys_clear") + "\n"
    ownership += "#undef k_mutex_lock\n#undef k_mutex_unlock\n"
    finite = function([ROOT / "src/util.c"], "v_finite")
    with tempfile.TemporaryDirectory(prefix="tcal-backup-") as directory:
        work = Path(directory)
        for name, content in {
            "globals.h": '#include "adapter.h"\n',
            "zephyr/kernel.h": (HERE / "kernel.h").read_text(),
            "sensor/sensor.h": "",
            "util.h": "#pragma once\n" + finite,
            "production.inc": production,
            "backup.inc": backup,
            "console_production.inc": console_production,
            "rtt_worker.inc": rtt_worker,
            "crc_production.inc": crc_source,
            "zephyr/sys/crc.h": "#include <stdint.h>\n#include <stddef.h>\n#define __weak\nuint32_t crc32_ieee_update(uint32_t, const uint8_t *, size_t);\n",
            "ownership.inc": ownership,
            "SEGGER_RTT.h": "",
            "rtt_production.h": f'#include "{ROOT}/src/system/rtt_console.h"\n',
        }.items():
            destination = work / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(content)
        variants = ("sanitized",) if args.export or args.smoke else ("sanitized", "fast-math")
        for variant in variants:
            modes = ("backup",) if args.export or args.smoke else (("rtt",) if args.rtt else ("backup", "ownership", "rtt"))
            for test_mode in modes:
                actual_ownership = test_mode == "ownership"
                source = work / "main.c"
                source.write_text('#include <zephyr/kernel.h>\n#include "adapter.h"\n'
                                  f'#include "{ROOT}/src/sensor/calibration/tcal_mls_lut.c"\n'
                                  '#include "production.inc"\n'
                                  '#include "crc_production.inc"\n'
                                  + ('#include "ownership.inc"\n' if actual_ownership else "")
                                  + '#include "backup.inc"\n'
                                  + f'#include "test_{test_mode}.c"\n')
                binary = work / f"{variant}-{test_mode}"
                flags = (["-O1", "-g", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                          "-fno-pie", "-no-pie"] if variant == "sanitized" else ["-O2", "-ffast-math"])
                subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
                    "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-pthread", *flags,
                    f"-DACTUAL_OWNERSHIP={int(actual_ownership)}",
                    f"-DCONFIG_SENSOR_TCAL_HEATED={int(not actual_ownership)}",
                    "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
                    "-I", str(work), "-I", str(HERE), str(source), "-lm", "-o", str(binary),
                ], check=True)
                if args.export:
                    subprocess.run([str(binary), "--export", str(args.export.resolve())], check=True)
                    check_crc(args.export)
                elif args.smoke:
                    check_crc(args.smoke)
                    subprocess.run([str(binary), "--smoke", str(args.smoke.resolve())], check=True)
                else:
                    subprocess.run([str(binary)], check=True)
                    if test_mode == "backup":
                        exported = work / "exported.txt"
                        subprocess.run([str(binary), "--export", str(exported)], check=True)
                        check_crc(exported)
                        subprocess.run([str(binary), "--smoke", str(exported)], check=True)


if __name__ == "__main__":
    main()
