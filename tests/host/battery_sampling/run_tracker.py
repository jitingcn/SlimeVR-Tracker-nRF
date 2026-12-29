#!/usr/bin/env python3
"""Run the complete production tracker with deterministic storage/clock leaves."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "harness/python"))
from c_extract import console_sources, extract_block
from console_extract import console_function

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2]))
source = (ROOT / "src/system/battery_tracker.c").read_text()
source = re.sub(r'^#include[^\n]*\n', '', source, flags=re.MULTILINE)
header = (ROOT / "src/system/battery_tracker.h").read_text()
filter_source = (ROOT / "src/system/power_battery.c").read_text()
filter_source = re.sub(r'^#include[^\n]*\n', '', filter_source, flags=re.MULTILINE)
battery = (ROOT / "src/system/battery.c").read_text()
mapping = "\n".join((
    extract_block(battery, r"^unsigned int\s+battery_level_pptt\([^;]*\)\s*\{"),
    extract_block(battery, r"^static const struct battery_level_point levels\[\]\s*=\s*\{", semicolon=True),
))
console = console_sources(ROOT)
console_functions = "\n".join(
    console_function(console, name)
    for name in ("print_battery", "print_uptime", "print_battery_tracker")
)
with tempfile.TemporaryDirectory(prefix="battery-tracker-") as directory:
    tmp = Path(directory)
    (tmp / "production.inc").write_text(header + "\n" + source)
    (tmp / "filter.inc").write_text(filter_source)
    (tmp / "mapping.inc").write_text(mapping)
    (tmp / "console.inc").write_text(console_functions)
    binary = tmp / "test"
    subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
        "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-type-limits",
        "-g", "-O1", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
        "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1", f"-I{tmp}",
        "-DCONFIG_BATTERY_USE_REG_BUCK_MAPPING=1", f"-I{ROOT / 'src'}",
        str(HERE / "test_tracker.c"), "-o", str(binary)], check=True)
    for scenario in ("retry", "retry_crossed", "retry_missed", "retry_charge",
                     "retry_charge_failure", "short", "short_crossed", "short_charge", "partial",
                     "rebound_transient", "rebound_persistent", "rebound_charge",
                     "noisy_discharge_buck", "runtime_transient_anomaly",
                     "runtime_sustained_charge", "runtime_sustained_drop", "low_soc_rebound_parity",
                     "top_interval_extrapolation", "top_curve_bounds",
                     "curve", "curve_failure", "reset", "reset_failure", "migration", "insufficient", "gaps",
                     "legacy_curve_top", "legacy_curve_no_history", "interval_read_failure",
                     "runtime_global_rate", "runtime_remainder_minmax", "runtime_full_coverage",
                     "runtime_sparse_curve", "runtime_read_recovery", "charging_runtime_zero",
                     "idle_gate", "anomaly_sample_gap", "console"):
        subprocess.run([str(binary), scenario], check=True)
    snapshot = subprocess.check_output([str(binary), "wom_sleep"])
    for scenario in ("wom_small", "wom_rebound", "wom_mild_persistent", "wom_persistent", "wom_rapid"):
        subprocess.run([str(binary), scenario], input=snapshot, check=True)
