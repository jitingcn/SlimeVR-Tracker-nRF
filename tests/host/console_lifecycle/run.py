#!/usr/bin/env python3
"""Exercise production editor, lifecycle and worker with host UART/kernel leaves."""
from functools import partial
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import (
    CONSOLE_FILES, SourceBundle, console_sources, extract_block,
    extract_declaration_from_files, extract_define_from_files,
)
from console_extract import console_editor, console_function, console_reset_state, console_table

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2])) / "src"
baseline = os.environ.get("BASELINE_REV")


def read_source(name):
    if baseline:
        return subprocess.check_output(["git", "show", f"{baseline}:src/{name}"],
                                       cwd=HERE.parents[2], text=True)
    return (SRC / name).read_text()


if baseline:
    files = subprocess.check_output(["git", "ls-tree", "--name-only", f"{baseline}:src", "--", *CONSOLE_FILES],
                                    cwd=HERE.parents[2], text=True).splitlines()
    source = SourceBundle.from_texts({
        SRC / name: read_source(name).replace("USB_EXISTS", "USB_CONSOLE_IS_CDC")
        for name in CONSOLE_FILES if name == CONSOLE_FILES[0] or name in files
    })
else:
    source = console_sources(SRC.parent)
function = partial(console_function, source)
parse_args_source = read_source("parse_args.c")


def parser_function(name):
    return extract_block(parse_args_source, rf"^(?:static )?(?:bool|size_t|uint64_t) {re.escape(name)}\([^;{{]*\)\s*\{{")


reset = [
    extract_define_from_files(source, "CONSOLE_RESET_CONFIRM_MS"),
    console_reset_state(source),
    extract_declaration_from_files(source, "console_reset_deadline"),
]
parts = ["static void console_thread(void);", extract_declaration_from_files(source, "console_feedback_enabled"),
         *reset, console_editor(source)]
parts += [parser_function(name) for name in
          ("parse_args", "parse_u64", "parse_long_bounded", "parse_float_triplet")]
parts += [function(name) for name in ("console_reject", "console_require_args", "parse_on_off",
          "console_reset_cancel", "console_reset_confirm", "cmd_reset_bat", "cmd_sens_set", "cmd_shutdown",
          "console_cmd_sens", "console_cmd_reset", "console_cmd_channel",
          "console_cmd_radio", "console_cmd_set", "console_cmd_shutdown", "console_cmd_reboot",
          "console_cmd_scan", "console_cmd_pair", "console_cmd_clear", "console_cmd_clearchannel",
          "console_cmd_debug", "print_connection")]
parts.append(function("console_cmd_unavailable"))
parts.append("#if CONFIG_SENSOR_USE_MAGNETOMETER\n" +
             function("print_mag_calibration_status") + "\n" +
             function("print_mag_matrix") + "\n" +
             function("console_cmd_mag") + "\n#endif")
parts += [function(name) for name in ("console_calibrate_acc", "console_cmd_calibrate", "console_cmd_calibrate_acc_alias")]
parts.append(console_table(source, {
    "console_cmd_calibrate", "console_cmd_calibrate_acc_alias",
    "console_cmd_sens", "console_cmd_reset", "console_cmd_channel",
    "console_cmd_radio", "console_cmd_set", "console_cmd_mag", "console_cmd_unavailable",
    "console_cmd_shutdown", "console_cmd_reboot", "console_cmd_scan", "console_cmd_pair",
    "console_cmd_clear", "console_cmd_clearchannel", "console_cmd_debug",
}, fallback="handle_command"))
parts += [function(name) for name in ("console_serial_start", "console_serial_end", "console_serial_close", "console_serial_stop", "console_thread")]
usb = read_source("usb.c")
usb_parts = [usb[usb.index("static int64_t usb_start_time_ms;"):usb.index("LOG_MODULE_REGISTER(usb")],
             usb[usb.index("static void usb_serial_stop_locked("):usb.rindex("\n#endif")]]
with tempfile.TemporaryDirectory(prefix="tracker-console-lifecycle-") as directory:
    temporary = Path(directory)
    (temporary / "production.inc").write_text("\n\n".join(parts))
    (temporary / "production_usb.inc").write_text("\n\n".join(usb_parts))
    for accel_enabled in (0, 1):
        for raw_enabled in (0, 1):
            for mag_enabled in (0, 1):
                binary = temporary / f"console-lifecycle-{accel_enabled}-{raw_enabled}-{mag_enabled}"
                subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
                    "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-g", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                    "-fno-pie", "-no-pie", "-I", str(temporary), "-I", str(SRC),
                    f"-DCONFIG_SENSOR_USE_ACCEL_CALIBRATION={accel_enabled}",
                    f"-DCONFIG_CONNECTION_RAW_COLLECTION={raw_enabled}",
                    f"-DCONFIG_SENSOR_USE_MAGNETOMETER={mag_enabled}",
                    f"-DADAFRUIT_BOOTLOADER={accel_enabled}",
                    str(HERE / "test_console.c"), "-o", str(binary),
                ], check=True)
                subprocess.run([str(binary)], check=True)
    binary = temporary / "uart-reset"
    subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        "-Wno-unused-function", "-Wno-unused-variable",
        "-g", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-fno-pie", "-no-pie", "-I", str(temporary), "-I", str(SRC),
        "-DCONSOLE_TEST_UART=1", "-DCONFIG_SENSOR_USE_ACCEL_CALIBRATION=0",
        "-DCONFIG_CONNECTION_RAW_COLLECTION=0", "-DCONFIG_SENSOR_USE_MAGNETOMETER=0",
        str(HERE / "test_console.c"), "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
    rtt_parts = [
        *reset,
        parser_function("parse_args"),
        *[function(name) for name in ("console_reject", "console_require_args",
                                      "console_reset_cancel", "console_reset_confirm", "cmd_reset_bat",
                                      "console_cmd_reset")],
        console_table(source, {"console_cmd_reset"}),
        function("console_thread"),
    ]
    (temporary / "production_rtt.inc").write_text("\n\n".join(rtt_parts))
    (temporary / "SEGGER_RTT.h").write_text("")
    binary = temporary / "rtt-reset"
    subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        "-g", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-fno-pie", "-no-pie", "-I", str(temporary), "-I", str(SRC),
        str(HERE / "test_rtt_reset.c"), "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
    tcal_parts = [
        parser_function(name)
        for name in ("parse_args", "parse_long_bounded", "parse_float_triplet")
    ]
    tcal_parts += [function("console_reject"), function("console_require_args"), function("parse_on_off")]
    tcal_parts += ["#if CONFIG_SENSOR_USE_SENS_CALIBRATION\n" + function("cmd_sens_auto") + "\n" +
                   function("console_cmd_sens") + "\n#endif"]
    tcal_parts += ["#if CONFIG_SENSOR_USE_TCAL\n#if CONFIG_SENSOR_TCAL_HEATED\n" +
                   function("console_cmd_tcal_heat") + "\n#endif\n" +
                   function("console_cmd_tcal") + "\n#endif"]
    tcal_parts += [function(name) for name in ("console_cmd_unavailable", "console_cmd_ping", "console_cmd_tdma")]
    tcal_parts += ["#if DFU_EXISTS\n" + function("console_cmd_dfu") + "\n#endif",
                   "#if CONFIG_VQF_BENCH\n" + function("console_cmd_vqfbench") + "\n#endif"]
    tcal_parts += [console_table(source, {"console_cmd_sens", "console_cmd_tcal", "console_cmd_unavailable",
                                         "console_cmd_ping", "console_cmd_tdma", "console_cmd_dfu",
                                         "console_cmd_vqfbench"}),
                   function("console_thread")]
    (temporary / "production_tcal.inc").write_text("\n\n".join(tcal_parts))
    for tcal_enabled, sens_enabled, heated, diagnostics, dfu, adafruit, bench in (
            (1, 1, 0, 0, 0, 0, 0), (1, 1, 1, 1, 0, 0, 0), (0, 0, 0, 0, 0, 0, 0),
            (0, 0, 0, 1, 0, 0, 0), (1, 0, 0, 0, 0, 0, 0), (0, 1, 0, 1, 0, 0, 0),
            (1, 1, 0, 0, 1, 1, 1), (1, 1, 0, 0, 1, 0, 1)):
        binary = temporary / f"console-tcal-{tcal_enabled}-{sens_enabled}-{heated}-{diagnostics}-{dfu}-{adafruit}-{bench}"
        flags = [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
            "-Wno-unused-function", "-g", "-O1", "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
            f"-DCONFIG_SENSOR_USE_TCAL={tcal_enabled}",
            f"-DCONFIG_SENSOR_USE_SENS_CALIBRATION={sens_enabled}",
            f"-DCONFIG_SENSOR_TCAL_HEATED={heated}",
            f"-DDFU_EXISTS={dfu}", f"-DADAFRUIT_BOOTLOADER={adafruit}", f"-DCONFIG_VQF_BENCH={bench}",
        ]
        if diagnostics:
            flags.append("-DCONFIG_TDMA_DIAGNOSTICS=1")
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) + flags + [
            "-I", str(temporary), "-I", str(SRC), str(HERE / "test_tcal.c"), "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)
