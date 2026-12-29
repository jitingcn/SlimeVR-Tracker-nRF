#!/usr/bin/env python3
"""Exercise raw wire bytes, retained restore and the shared accelerometer solver."""
import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2]))
SRC = ROOT / "src"
sys.path.insert(0, str(HERE.parent / "harness/python"))
from c_extract import (SourceBundle, connection_sources, extract_block, extract_declaration_from_files,
                       extract_define_from_files, extract_from_files, sensor_function, sensor_sources)
from connection_extract import connection_function, raw_scratch

CONNECTION = connection_sources(ROOT)

SENSOR = sensor_sources(ROOT)
if SENSOR.has(r"^static struct sensor_binding binding\b"):
    DEVICE_IDS = """
static struct {
    int8_t imu_id;
#if CONFIG_SENSOR_USE_MAGNETOMETER
    int8_t mag_id;
    bool mag_available;
#endif
} binding = {
    .imu_id = 7,
#if CONFIG_SENSOR_USE_MAGNETOMETER
    .mag_id = 3, .mag_available = true,
#endif
};
"""
else:
    DEVICE_IDS = """
static int sensor_imu_id = 7, sensor_mag_id = 3;
static bool mag_available = true;
"""


def function(source, name):
    return extract_block(source, rf"^(?:static )?(?:inline )?(?:bool|int|void|float|uint8_t|uint16_t) {re.escape(name)}\([^;{{]*\)\s*(?://[^\n]*)?\s*\{{")


def load_pose_fixture():
    spec = importlib.util.spec_from_file_location("mag_events", HERE.parent / "tracker_events/test_mag.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def raw_source():
    producer = (SRC / "sensor/raw_collection.c").read_text()
    header = SourceBundle([SRC / "connection/esb.h"])
    parts = [extract_define_from_files(header, name) for name in (
        "ESB_RAW_META_TYPE", "ESB_RAW_IMU_QUAT_TYPE", "ESB_RAW_CAL_TYPE",
        "RAW_CAL_SUB_ACCEL", "RAW_CAL_SUB_MAG", "RAW_CAL_SUB_GYRO",
        "RAW_CAL_SUB_TCAL", "RAW_CAL_SUB_TCAL_POINTS")]
    parts.extend(extract_define_from_files(CONNECTION, name) for name in (
        "RAW_IMU_QUEUE_SIZE", "DC_BATCH_FUSION_TPS", "RAW_META_MASK_BASIC",
        "RAW_META_MASK_ACCEL", "RAW_META_MASK_MAG", "RAW_META_MASK_GYRO",
        "RAW_META_MASK_TCAL_STATE", "RAW_META_MASK_TCAL_POINTS", "RAW_META_MASK_ALL"))
    parts.extend(extract_from_files(CONNECTION, rf"^struct\s+{name}\s*\{{", semicolon=True)
                 for name in ("raw_imu_queued", "raw_cal_snapshot"))
    parts.extend(extract_declaration_from_files(CONNECTION, name) for name in (
        "_k_fifo_buf_raw_imu_msgq", "raw_imu_msgq", "raw_sequence", "data_collection_active",
        "data_collection_batch_active", "data_collection_batch_rate_hz", "dc_conn_error_start",
        "raw_metadata_sent", "raw_metadata_pending", "raw_metadata_buf", "raw_snapshot_ready",
        "raw_snapshot_capturing", "raw_meta_cal_last_ms", "raw_cal_pending_mask",
        "raw_cal_pending_chunk", "raw_request_lock", "raw_request_mask", "raw_request_chunk",
        "raw_request_token", "raw_cal_points_all", "raw_request_token_valid",
        "raw_collection_start_ms", "raw_cal_snapshot", "raw_collection_session", "raw_collection_lock"))
    parts.append(raw_scratch(CONNECTION))
    parts.append("#if CONFIG_SENSOR_USE_MAGNETOMETER")
    parts.extend(extract_declaration_from_files(CONNECTION, name) for name in (
        "latest_mag_lock", "latest_mag", "latest_mag_session", "latest_mag_valid"))
    parts.extend(connection_function(CONNECTION, name) for name in (
        "connection_align_mag_body", "connection_align_mag_BAinv_body"))
    parts.append("#endif")
    names = (
        "connection_get_id", "connection_raw_collection_active", "connection_schedule_calibration",
        "connection_capture_calibration_snapshot", "connection_request_raw_metadata",
        "connection_feedback_maintenance_update", "connection_reset_raw_collection",
        "connection_set_data_collection", "connection_get_data_collection",
        "connection_set_data_collection_batch", "connection_get_data_collection_batch",
        "connection_get_data_collection_batch_rate", "connection_raw_collection_startup_done",
        "connection_queue_raw_sample",
    )
    parts.extend(connection_function(CONNECTION, name) for name in names)
    parts.append("#if CONFIG_SENSOR_USE_MAGNETOMETER\n" +
                 connection_function(CONNECTION, "connection_queue_raw_mag") + "\n#endif")
    parts.extend(connection_function(CONNECTION, name) for name in (
        "connection_send_raw_metadata", "connection_prepare_calibration_packet",
        "connection_process_raw_data"))
    parts.append(extract_block(producer, r"^struct raw_rate_plan \{", semicolon=True))
    parts.append("static struct raw_rate_plan raw_rate_plan;\nstatic atomic_t batch_collect_active, batch_collect_rate_hz;\nstatic float gyro_actual_time;")
    parts.extend(function(producer, name) for name in ("raw_rate_plan_refresh", "sensor_raw_collection_send_metadata"))
    parts.append(DEVICE_IDS)
    parts.append(sensor_function(SENSOR, "sensor_send_raw_metadata"))
    return "\n\n".join(parts)


def restore_source():
    system = (SRC / "system/system.c").read_text()
    calibration = (SRC / "sensor/calibration/calibration.c").read_text()
    header = (SRC / "system/system.h").read_text()
    constants = "\n".join(re.findall(r"^#define (?:[A-Z0-9_]+_ID|MAG_ONLINE_CALIBRATION_[A-Z]+)\s+[^\n]+", header, re.MULTILINE))
    parts = [constants, function(system, "sys_retained_init"),
             function(calibration, "sensor_calibration_sensitivity_valid"),
             function(calibration, "sensor_calibration_read")]
    parts.append(DEVICE_IDS)
    parts.extend(sensor_function(SENSOR, name) for name in (
        "sensor_scan_read", "sensor_scan_write", "sensor_scan_clear",
        "sensor_get_mag_enabled", "sensor_get_mag_available", "sensor_get_mag_calibrated",
        "sensor_refresh_sensor_ids", "sensor_get_mag_odr"))
    parts.extend(connection_function(CONNECTION, name) for name in (
        "connection_get_data_collection", "connection_get_data_collection_batch",
        "connection_get_data_collection_batch_rate"))
    util = (SRC / "util.c").read_text()
    magneto = (SRC / "sensor/calibration/magneto.c").read_text()
    parts[1:1] = [function(util, "v_finite"), function(util, "v_avg"), function(util, "v_epsilon"),
                  function(magneto, "mag_bainv_structurally_ok")]
    build = (SRC / "build_defines.h").read_text()
    parts.append("\n".join(re.findall(r"^#define SVR_MAG_STATUS_[^\n]+", build, re.MULTILINE)))
    parts.append(connection_function(CONNECTION, "get_server_constant_mag_id"))
    return "\n\n".join(parts)


def pose_source():
    fixture = load_pose_fixture()
    mag = (SRC / "sensor/calibration/cal_mag.c").read_text()
    imu = (SRC / "sensor/calibration/cal_imu.c").read_text()
    magneto = (SRC / "sensor/calibration/magneto.c").read_text()
    bias = (SRC / "sensor/calibration/bias_collect.c").read_text()
    util = (SRC / "util.c").read_text()
    prelude = fixture.PRELUDE
    for name in ("magneto_sample", "magneto_current_calibration"):
        prelude = prelude.replace(function(prelude, name), "")
    sampler = r'''
static int sensor_wait_accel(float out[3], int timeout) {
    (void)timeout;
    unsigned direction = pose_index < pose_limit ? pose_index : pose_limit - 1;
    float z = 1.0f - 2.0f * ((float)direction + 0.5f) / 18.0f;
    float radius = sqrtf(1.0f - z*z);
    float angle = 2.3999632297f * (float)direction;
    out[0] = radius*cosf(angle); out[1] = radius*sinf(angle); out[2] = z;
    now += 2; reads++;
    if (pending_phase == CAL_PHASE_CAPTURE_POSE) {
        capture_reads++;
        if (reject_attempt) {
            unsigned other = fabsf(out[1]) > fabsf(out[2]) ? 1 : 2;
            float tilt = .00015f * capture_reads;
            float c = cosf(tilt), s = sinf(tilt);
            float x = out[0], y = out[other];
            out[0] = c*x + s*y;
            out[other] = c*y - s*x;
        } else {
            out[0] += capture_reads % 2 ? .001f : -.001f;
            magneto_sample(out[0], out[1], out[2], expected_ata, &expected_norm, &expected_count);
        }
    }
    return 0;
}
'''
    prelude = prelude.replace(function(prelude, "sensor_wait_accel"), sampler)
    original_step = function(prelude, "cal_event_step")
    prelude = prelude.replace(original_step, original_step.replace(
        "pending_phase = p;", """pending_phase = p;
        if (p == CAL_PHASE_CAPTURE_POSE) {
            capture_reads=0; reject_attempt=(rejected_pose != pose_index+1);
        }
        if (p == CAL_PHASE_RETRY && detail == CAL_REASON_MOTION) rejected_pose = pose_index + 1;
        if (p == CAL_PHASE_POSE_DONE) pose_index = detail;"""))
    prelude = ('#include "sensor/magneto/magneto1_4.h"\nstatic unsigned pose_index;\n'
               + prelude)
    state = mag[mag.index("static atomic_t mag_collecting;"):mag.index("static void magneto_update_dir_range")]
    constants = "\n".join(line for line in imu.splitlines() if line.startswith((
        "#define CALIB_", "#define MIN_ORIENTATION_", "#define THRESHOLD_ACC", "#define SAMPLES_PER_")))
    return "\n\n".join((
        prelude, '#include "sensor/magneto/magneto1_4.h"',
        "#if CONFIG_SENSOR_USE_MAGNETOMETER\n" + state + "\n#endif",
        "#if CONFIG_SENSOR_USE_MAGNETOMETER\n" + function(magneto, "magneto_center_reset") + "\n#endif",
        constants, "typedef struct { float x,y,z; } Vector3;",
        function(util, "v_finite"), function(util, "v_diff_mag"), function(util, "v_epsilon"),
        function(mag, "magneto_reset"), function(bias, "isAccRest"),
        function(imu, "sensor_calibration_collect_accel_poses"),
    ))


def main():
    with tempfile.TemporaryDirectory(prefix="tracker-capabilities-") as directory:
        temporary = Path(directory)
        (temporary / "raw.inc").write_text(raw_source())
        (temporary / "restore.inc").write_text(restore_source())
        (temporary / "poses.inc").write_text(pose_source())
        cc = shlex.split(os.environ.get("CC", "cc"))
        common = ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                  "-Wno-unused-variable", "-Wno-unused-parameter", "-g", "-O1",
                  "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
                  "-I", str(temporary), "-I", str(SRC), "-I", str(HERE.parent / "raw_collection")]
        for raw in (0, 1):
            for mag in (0, 1):
                flags = [f"-DCONFIG_CONNECTION_RAW_COLLECTION={raw}", f"-DCONFIG_SENSOR_USE_MAGNETOMETER={mag}",
                         "-DCONFIG_SENSOR_USE_ACCEL_CALIBRATION=1"]
                for name in ("restore", "poses") + (("raw",) if raw else ()):
                    binary = temporary / f"{name}-{raw}-{mag}"
                    sources = [str(HERE / f"test_{name}.c")]
                    if name == "poses":
                        sources = ["-I", str(HERE.parent / "magneto")] + sources
                        sources += [str(SRC / "sensor/magneto/magneto1_4.c")]
                    if name == "raw" and mag:
                        tcal = ["-DCONFIG_SENSOR_USE_TCAL=1", "-DCONFIG_SENSOR_POLY_TEMP_MIN=10",
                                "-DCONFIG_SENSOR_POLY_TEMP_MAX=45", "-DCONFIG_SENSOR_POLY_STEPS_PER_DEGREE=2"]
                        subprocess.run(cc + common + flags + tcal + sources + ["-lm", "-o", str(binary)], check=True)
                        subprocess.run([str(binary)], check=True)
                    subprocess.run(cc + common + flags + sources + ["-lm", "-o", str(binary)], check=True)
                    subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
