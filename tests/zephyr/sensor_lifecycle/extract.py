"""Extract complete on-disk production bodies into a native simulator TU."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'host/harness/python'))
from c_extract import SourceBundle, extract_from_files, extract_match, sensor_function, sensor_sources

tracker, twim_path, dest = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
sensor = sensor_sources(tracker)
scan = SourceBundle([tracker / 'src/sensor/scan.c'])
twim = SourceBundle([twim_path])


def pieces(sources, names):
    return ''.join(sensor_function(sources, name) + '\n\n' for name in names)


twim_data = extract_from_files(twim, r'^struct i2c_nrfx_twim_data\s*\{', semicolon=True)
(dest / 'twim_data.inc').write_text(twim_data + '\n')
(dest / 'twim_funcs.inc').write_text(pieces(twim, [
    'i2c_nrfx_twim_exclusive_access_acquire', 'i2c_nrfx_twim_exclusive_access_release',
    'i2c_nrfx_twim_transfer', 'event_handler']))
(dest / 'scan_funcs.inc').write_text(
    '#include "sensor/scan_table.h"\n\n'
    + pieces(scan, ['scan_i2c_pre_addr', 'scan_i2c_probe_reg', 'sensor_scan_i2c'])
)
binding = r'^struct sensor_binding\s*\{'
if sensor.has(binding):
    devices = extract_from_files(sensor, binding, semicolon=True) + '\n'
    devices += 'static struct sensor_binding binding;\n#define HAS_SENSOR_BINDING 1\n'
    scan_helpers = ['sensor_bind_devices', 'sensor_scan_reset_hints']
else:
    devices = 'static const sensor_imu_t *sensor_imu;\nstatic int sensor_imu_id;\n'
    scan_helpers = []

(dest / 'lifecycle_funcs.inc').write_text(devices + pieces(sensor, [
    'sensor_life_mark_idle', 'sensor_life_mark_busy', 'sensor_lifecycle_lock_take', 'sensor_activity_quiesce',
    'sensor_output_ready',
    'sensor_loop_enter', 'sensor_loop_leave', 'sensor_scan_imu_once', 'sensor_scan', *scan_helpers,
    'sensor_scan_thread', 'main_imu_suspend', 'main_imu_resume',
    'sensor_request_scan_locked', 'sensor_request_scan', 'sensor_transfer_suspension_to_power',
    'sensor_release_failed_restart',
    'sensor_shutdown', 'sensor_setup_WOM']))
(dest / 'sensor_loop.inc').write_text(pieces(sensor, ['sensor_loop']))
(dest / 'sensor_wait.inc').write_text(pieces(sensor, ['sensor_loop_apply_mode', 'sensor_loop_wait']))
suspend = sensor_function(sensor, 'main_imu_suspend')
signature = extract_match(suspend, r'\A(?:static\s+)?int\s+main_imu_suspend\s*\(\s*void\s*\)')
heated_suspend = 'static int sensor_suspend_heated(void)' + suspend[len(signature):]
(dest / 'sensor_suspend_heated.inc').write_text(heated_suspend + '\n\n')
for path in (*sensor, *scan, *twim):
    print(f'SOURCE {path}')
