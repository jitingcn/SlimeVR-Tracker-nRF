"""Compile actual caller bodies with hardware leaves stubbed by the host tests."""
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import extract_block, sensor_function, sensor_sources

root = Path(__file__).resolve().parents[3]


def function(path, name):
    source = (root / path).read_text()
    return extract_block(source, rf"^(?:static )?(?:void|int) {re.escape(name)}\([^;]*?\)\s*\{{") + "\n"


out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
(out / "clear_resume.inc").write_text(
    function("src/system/system.c", "sys_clear")
    + sensor_function(sensor_sources(root), "main_imu_resume") + "\n"
)
system = (root / "src/system/system.c").read_text()
(out / "button.inc").write_text(
    function("src/system/system.c", "button_release_consume")
    + function("src/system/system.c", "button_press_cancel")
    + function("src/system/system.c", "button_status_clear_if_idle")
    + system[system.index("#define CONTROL_BUTTON "):system.index("static void control_thread(void);")]
    + system[system.index("struct button_exit {"):system.index("static int sys_gpio_init(void)")]
    + function("src/system/system.c", "sys_user_shutdown")
)
(out / "imu_worker.inc").write_text(
    function("src/sensor/calibration/cal_imu.c", "imu_step")
    + function("src/sensor/calibration/cal_imu.c", "imu_failed")
    + function("src/sensor/calibration/cal_imu.c", "imu_cancelled")
    + function("src/sensor/calibration/cal_imu.c", "sensor_calibrate_imu")
)
