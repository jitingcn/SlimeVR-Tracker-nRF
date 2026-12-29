#!/usr/bin/env python3
"""Run actual platform lifecycle functions against deterministic hardware failures."""
import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import esb_sources, extract_block, extract_from_files, sensor_function, sensor_sources
from esb_extract import boot_section, clock_section

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2])) / "src"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--clock-source", type=Path,
                    help="Extract clock functions from this file instead of SOURCE_ROOT")
args = parser.parse_args()


def function(text, name):
    return extract_block(text, rf"^(?:static )?(?:inline )?(?:void|bool|int|uint8_t|nrf_clock_lfclk_t) {re.escape(name)}\([^;{{]*\)\s*\{{")


globals_source = (SRC / "globals.h").read_text()
parts = re.findall(r"^#define ADAFRUIT_(?:WDT_RETRY_[12]|FATAL_RECOVERY|DFU_MAGIC_UF2_RESET) .*$",
                   globals_source, re.MULTILINE)
watchdog = (SRC / "system/watchdog.c").read_text()
watchdog_header = (SRC / "system/watchdog.h").read_text()
watchdog_config = [
    re.search(r"typedef enum \{.*?\} wdt_channel_id_t;", watchdog_header, re.DOTALL).group(),
]
for name in ("default_timeouts", "channel_names"):
    watchdog_config.append(re.search(
        rf"^static const [^\n]*\b{name}\[\] = \{{.*?^\}};",
        watchdog, re.MULTILINE | re.DOTALL,
    ).group())
parts += ["static bool boot_success_marked;"]
for name in ("should_enter_dfu", "enter_dfu_mode"):
    parts.append(function(watchdog, name))
for name in ("watchdog_get_reset_count", "watchdog_clear_reset_count", "watchdog_mark_boot_success"):
    parts.append(function(watchdog, name))
for path, names in (
    ("system/clock_control.c", ("normalize_source", "lfclk_running_source_get", "lfclk_start_source", "clock_switch", "clock_pre_shutdown", "clock_init_external")),
    ("system/watchdog.c", ("watchdog_init", "watchdog_register_thread", "watchdog_feed", "watchdog_pause", "watchdog_resume")),
    ("system/power.c", ("sys_interface_action", "sys_interface_suspend", "sys_interface_resume")),
):
    source_path = args.clock_source if path == "system/clock_control.c" and args.clock_source else SRC / path
    source = source_path.read_text()
    if path == "system/clock_control.c":
        clock_constants = re.findall(r"^#define LFCLK_(?:WAIT_STEP_US|STOP_TIMEOUT_US|START_TIMEOUT_US) .*$",
                                     source, re.MULTILINE)
        parts += re.findall(r"^static K_MUTEX_DEFINE\([^;]+\);$", source, re.MULTILINE)
        clock_latch = re.findall(r"^static bool clock_external_init_disallowed(?:\s*=\s*(?:true|false))?;",
                                 source, re.MULTILINE)
        parts += clock_latch
        clock_constants.append(f"#define HOST_LF_INIT_FENCE {int(bool(clock_latch))}")
    for name in names:
        # Helpers introduced by the fix are absent in baseline source.
        if name in ("lfclk_start_source", "sys_interface_action") and not re.search(rf"\b{name}\(", source):
            continue
        parts.append(function(source, name))
sensor = sensor_sources(SRC.parent)
has_binding = sensor.has(r"^static struct sensor_binding binding\b")
for name in ("sensor_transfer_suspension_to_power", "sensor_shutdown", "sensor_setup_WOM"):
    parts.append(sensor_function(sensor, name))
esb = esb_sources(SRC.parent)
owner = extract_from_files(esb, r"^(?:static\s+)?void\s+esb_thread\s*\(void\)\s*\{")
boot = boot_section(owner)
main = function((SRC / "main.c").read_text(), "main")
tail = main[main.index("\tsys_reset_mode(reset_mode);"):]
with tempfile.TemporaryDirectory(prefix="tracker-platform-") as directory:
    temp = Path(directory)
    (temp / "clock_config.inc").write_text("\n".join(clock_constants))
    (temp / "watchdog_config.inc").write_text("\n\n".join(watchdog_config))
    (temp / "production.inc").write_text("\n\n".join(parts))
    (temp / "clock_boot.inc").write_text(
        clock_section(esb) + "\n"
        + "static void esb_boot(void) {\n" + boot + "\n}\n"
        + "static int main_tail(uint8_t reset_mode) {\n" + tail + "\n")
    for adafruit, external in ((0, 0), (1, 0), (0, 1), (1, 1)):
        binary = temp / f"test-{adafruit}-{external}"
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
            "-Wno-unused-variable", "-g", "-O1", "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer", "-fno-pie", "-no-pie", "-pthread", "-I", str(temp),
            "-I", str(SRC),
            f"-DADAFRUIT_FAULT_RECOVERY={adafruit}", f"-DTEST_EXTERNAL={external}",
            f"-DHOST_SENSOR_BINDING={int(has_binding)}",
            "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
            str(HERE / "test.c"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
