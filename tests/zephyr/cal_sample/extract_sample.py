#!/usr/bin/env python3
"""Extract all production sample state/functions; kernel calls remain real."""
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host/harness/python"))
from c_extract import extract_block, extract_declaration_from_files, sensor_function, sensor_sources

source_path = Path(sys.argv[1]).resolve()
root = source_path.parents[3]
source = source_path.read_text()
body = source[source.index("#define CAL_SAMPLE_QUEUE_CAPACITY"):]
# Permit running the same behavioral assertions against a saved pre-fix source.
# This adapter only names its existing reset operation; it adds no admission.
if "void sensor_calibration_samples_reset(void)" in body:
    body += """
void sensor_calibration_samples_begin(uint8_t channels)
{
    ARG_UNUSED(channels);
    sensor_calibration_samples_reset();
}
void sensor_calibration_samples_end(void)
{
    sensor_calibration_samples_reset();
}
"""
# Exercise the real destructive acquisition path through the real queue and
# the AutoGSens admission guard. Only the SSI bus is injected by the test.
def function(text, name):
    return extract_block(text, rf"^(?:static )?(?:void|int|bool|float|uint16_t) {name}\([^;]*?\)\s*\{{")


sensor = sensor_sources(root)
sens = (root / "src/sensor/calibration/cal_sens.c").read_text()
util = (root / "src/util.c").read_text()
dsv = (root / "src/sensor/imu/LSM6DSV.c").read_text()
dsv_shub = (root / "src/sensor/imu/LSM6DSV_shub.c").read_text()
dsv_internal = (root / "src/sensor/imu/LSM6DSV_internal.h").read_text()
bias = (root / "src/sensor/calibration/bias_collect.c").read_text()
dso = (root / "src/sensor/imu/LSM6DSO.c").read_text()
body += "\n" + extract_declaration_from_files(sensor, "sensor_motion_discontinuity_pending")
body += "\n" + sensor_function(sensor, "sensor_gyro_report_discontinuity")
body += "\n" + function(util, "v_finite")
body += "\n" + function(util, "v_diff_mag")
body += "\n" + function(bias, "isAccRest")
body += "\n" + extract_block(sens, r"^struct sensitivity_stream\s*\{", semicolon=True)
body += "\n" + function(sens, "sensitivity_wait_sample")
body += "\n" + function(bias, "sensor_offsetBias_internal")
body += "\n" + "\n".join(line for line in dsv_internal.splitlines() if line.startswith("#define LSM6DSV_PACKET_SIZE "))
body += "\n" + "\n".join(line for line in dsv.splitlines() if line.startswith((
    "#define PACKET_SIZE ", "#define LSM6DSV_FIFO_MODE_", "#define LSM6DSV_UNKNOWN_TAG_",
)))
body += "\n" + "\n".join(line for line in dso.splitlines() if line.startswith((
    "#define LSM6DSO_FIFO_",
)))
body += "\n" + extract_block(dsv_shub, r"^struct lsm_ext_layout\s*\{", semicolon=True)
for name in (
    "ext_continuous_active", "ext_cont_layout", "ext_partial", "ext_ready",
    "ext_partial_next", "ext_partial_bytes", "ext_partial_bad", "ext_ready_valid",
    "ext_fifo_fence", "ext_running_slots",
):
    body += "\n" + re.search(rf"^static [^;\n]+ {name}\b[^;\n]*;", dsv_shub, re.MULTILINE).group()
for text, names in (
    (dsv_shub, (
        "lsm_ext_is_continuous_active", "lsm_ext_invalidate_fifo", "lsm_ext_fifo_packet",
        "lsm_ext_settle", "lsm_ext_stop_continuous",
    )),
    (dsv, (
        "lsm_fifo_resync", "lsm_fifo_read", "lsm_fifo_process",
    )),
    (dso, ("lsm6dso_fifo_read",)),
):
    for name in names:
        body += "\n" + function(text, name)
body += "\n"
Path(sys.argv[2]).write_text(body)
