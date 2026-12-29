#!/usr/bin/env python3
"""Compile the production read-only clock snapshot against deterministic clocks."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import SourceBundle, esb_sources, extract_block, extract_define_from_files, extract_from_files

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / "src/connection"
esb = esb_sources(HERE.parents[2])
tdma = (SRC / "tdma.c").read_text()


def function(source, name):
    if isinstance(source, SourceBundle):
        return extract_from_files(source, r"^[\w *]+\b" + re.escape(name) + r"\([^;{]*\)\s*\{")
    return extract_block(source, r"^[\w *]+\b" + re.escape(name) + r"\([^;]*?\n\{")


macros = []
for source, names in ((tdma, ("TDMA_PROFILE_BIT", "TDMA_ENABLED_BIT", "TDMA_UNPACK_TOTAL", "TDMA_UNPACK_EPOCH", "TDMA_UNPACK_SLOT", "TDMA_UNPACK_STICKS", "TDMA_UNPACK_FRAME", "TDMA_MIN_SAFE_SLOT_TICKS", "TDMA_SYNC_STALE_MS")),
                      ((SRC / "esb.h").read_text(), ("PING_INTERVAL_MS",)),
                      ((SRC / "tdma.h").read_text(), ("TDMA_MAX_TRACKERS",))):
    for name in names:
        macros.append(re.search(r"^#define " + name + r"\b[^\n]*", source, re.M).group())
macros.extend(extract_define_from_files(esb, name) for name in (
    "TIME_SYNC_TIMEOUT_MS", "SKEW_REF_REFRESH_TICKS", "SYNC_WARM_UP_COUNT"))
config = extract_block(tdma, r"^struct tdma_config \{", True)
clock = extract_block((SRC / "esb.h").read_text(), r"^struct esb_network_clock \{", True)
production = "\n".join(['#include "relay_protocol.h"'] + macros + [config, clock,
    "static void tdma_promote_staged(void) {}  /* staging is covered by tests/host/relay */",
    function(tdma, "tdma_config_snapshot"),
    function(tdma, "tdma_status_clock_max_age_ms"), function((SRC / "network_ticks.h").read_text(), "net_ticks_from_kernel64"),
    function((SRC / "network_ticks.h").read_text(), "net_ticks_from_ms_near32"),
    function((SRC / "network_ticks.h").read_text(), "net_ticks_to_ms_floor32"),
    function((SRC / "network_ticks.h").read_text(), "net_ticks_to_ms_ceil32"),
    function((SRC / "network_ticks.h").read_text(), "net_ticks_to_us_ceil64"),
    function(esb, "net_tick_difference"),
    extract_from_files(esb, r"^struct esb_sync_sample \{", True),
    function(esb, "esb_sync_filter_update"), function(esb, "esb_clear_time_sync_state"),
    function(esb, "esb_project_network_ticks"),
    function(esb, "esb_get_status_clock"),
    function(esb, "esb_get_network_clock"), function(esb, "esb_get_sync_age_ms")])
with tempfile.TemporaryDirectory(prefix="tracker-led-clock-") as directory:
    temporary = Path(directory)
    (temporary / "production.inc").write_text(production)
    for kernel_hz in (32768, 31250):
        for enabled in (0, 1):
            binary = temporary / f"clock-{kernel_hz}-{enabled}"
            subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
                "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-g", "-O1", "-fsanitize=undefined", f"-DCONFIG_SYS_CLOCK_TICKS_PER_SEC={kernel_hz}",
                f"-DCONFIG_CONNECTION_TDMA={enabled}",
                "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
                f"-I{temporary}", f"-I{SRC}",
                str(HERE / "test.c"), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
