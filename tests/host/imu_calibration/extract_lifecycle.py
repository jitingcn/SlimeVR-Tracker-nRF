"""Compile actual caller bodies with hardware leaves stubbed by the host tests."""
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import extract_block, sensor_function, sensor_sources, system_sources
from system_extract import button_control, system_function

root = Path(__file__).resolve().parents[3]


def function(path, name):
    source = (root / path).read_text()
    return extract_block(source, rf"^(?:static )?(?:void|int) {re.escape(name)}\([^;]*?\)\s*\{{") + "\n"


out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
system = system_sources(root)
(out / "clear_resume.inc").write_text(
    system_function(system, "sys_clear") + "\n"
    + sensor_function(sensor_sources(root), "main_imu_resume") + "\n"
)
(out / "button.inc").write_text(
    button_control(system, include_isr=False)
    + system_function(system, "sys_user_shutdown") + "\n"
)
(out / "imu_worker.inc").write_text(
    function("src/sensor/calibration/cal_imu.c", "imu_step")
    + function("src/sensor/calibration/cal_imu.c", "imu_failed")
    + function("src/sensor/calibration/cal_imu.c", "imu_cancelled")
    + function("src/sensor/calibration/cal_imu.c", "sensor_calibrate_imu")
)
