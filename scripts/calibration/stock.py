"""
Stock calibration values (config/calibration_stock.yaml), shared by every car.

`apply(step)` writes a step's values into the car profile, as its own
calibration would. The IMUs and the magnetometer have none.
"""

from __future__ import annotations

from datetime import datetime
from functools import cache
from pathlib import Path
from typing import Any

from racecar_neo_ros2_driver import car_profile
import yaml

STOCK = Path(__file__).resolve().parents[2] / 'config' / 'calibration_stock.yaml'
# Profile files that hold ROS parameters, and the node that reads them.
NODES = {
    'lsm9ds1_cal': 'pit_node',
    'lsm9ds1_mag_cal': 'pit_node',
    'realsense_cal': 'imu_fusion_node',
    'odom': 'pit_node',
    'throttle': 'throttle_node',
    'steering_table': '/**',
}
# Files whose other parameters stay when some are written.
SHARED = ('odom', 'throttle')


@cache
def table(path: Path = STOCK) -> dict[str, dict[str, dict[str, Any]]]:
    """Return step -> profile file -> values."""
    return yaml.safe_load(path.read_text()) or {}


def values(step: str) -> dict[str, Any]:
    """Return a step's stock values by key, {} when it has none."""
    return {k: v for part in table().get(step, {}).values() for k, v in part.items()}


def apply(step: str) -> list[Path]:
    """Write a step's stock values into the car profile; return the files written."""
    stamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    return write(table().get(step, {}), f'# Stock calibration values, {stamp}.\n')


def write(parts: dict[str, dict[str, Any]], header: str) -> list[Path]:
    """Write profile file -> values into the car profile; return the files written."""
    written = []
    for name, part in parts.items():
        if name in NODES:
            merge = name in SHARED
            written.append(car_profile.write_params(name, NODES[name], part, header, merge))
        else:
            written.append(car_profile.write_values(name, part, header))
    return written
