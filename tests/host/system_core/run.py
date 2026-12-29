#!/usr/bin/env python3
"""Execute extracted production core paths with deterministic device failures."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import extract_block, system_sources
from system_extract import system_function

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2])) / "src"


def function(text, name):
    return extract_block(text, rf"^(?:static )?(?:void|bool|uint8_t) {re.escape(name)}\([^;{{]*\)\s*\{{")


system = system_sources(SRC.parent)
status = (SRC / "system/status.c").read_text()
build = (SRC / "build_defines.h").read_text()
parts = [line for line in build.splitlines() if line.startswith("#define BUILD_TIMESTAMP ")]
if len(parts) != 1:
    raise ValueError("Missing timestamp definition")
parts += [system_function(system, name) for name in (
    "reboot_counter_read", "reboot_counter_write", "button_read", "button_read_filtered",
    "dock_read", "chg_read", "stby_read")]
parts += ["#if BUTTON_EXISTS", system_function(system, "button_interrupt_handler"), "#endif"]
parts += [function(status, "status_update")]
with tempfile.TemporaryDirectory(prefix="tracker-system-core-") as directory:
    temp = Path(directory)
    (temp / "production.inc").write_text("\n\n".join(parts))
    binary = temp / "test"
    subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        "-Wno-unused-variable", "-g", "-O1", "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
        "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
        "-I", str(temp),
        "-I", str(SRC), str(HERE / "test.c"), "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
