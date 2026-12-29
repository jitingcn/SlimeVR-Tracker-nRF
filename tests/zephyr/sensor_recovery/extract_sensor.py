"""Compile actual lifecycle bodies, preserving the production scheduler calls."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host/harness/python"))
from c_extract import sensor_function, sensor_sources

sources = sensor_sources(primary=sys.argv[1])
Path(sys.argv[2]).write_text("".join(
    sensor_function(sources, name) + "\n"
    for name in ("sensor_loop_enter", "sensor_loop_leave", "main_imu_resume")
))
