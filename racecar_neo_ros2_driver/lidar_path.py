"""Distance to the nearest object in the car's straight path, from one lidar scan."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import LaserScan

HALF_CLEAR = 0.21  # meters either side of the car's center line: half its width plus margin
MIN_POINTS = 3  # lidar points that make an obstacle; one or two are noise
FRONT_X = 0.2875  # the car's front bumper in base_link (footprint_front_x_mm)
REAR_X = -0.06  # the car's rear end in base_link (config/frames.yaml, footprint_rear_x_mm)
BODY_MARGIN = 0.04  # returns this close behind the rear end are the car itself


def _path_points(
    msg: LaserScan, mount: tuple[float, float, float]
) -> np.ndarray[tuple[int], np.dtype[np.float64]]:
    """Return the meters ahead of the lidar (negative: behind) of the points in the path."""
    _, side, yaw = mount
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment + yaw
    valid = (ranges > msg.range_min) & (ranges < msg.range_max)
    ranges, angles = ranges[valid], angles[valid]
    forward, left = ranges * np.cos(angles), ranges * np.sin(angles) + side
    return forward[np.abs(left) < HALF_CLEAR]


def distance_ahead(msg: LaserScan, mount: tuple[float, float, float]) -> float | None:
    """Return the meters from the lidar to the nearest object ahead; None when it is clear."""
    forward = _path_points(msg, mount)
    path = np.sort(forward[forward > 0])
    return float(path[MIN_POINTS - 1]) if len(path) >= MIN_POINTS else None


def gap_ahead(msg: LaserScan, mount: tuple[float, float, float]) -> float | None:
    """
    Return the meters from the front bumper to the nearest object ahead; None when clear.

    What stands beside the car, behind the line of its bumper, does not count.
    """
    gaps = _path_points(msg, mount) - (FRONT_X - mount[0])
    path = np.sort(gaps[gaps > 0])
    return float(path[MIN_POINTS - 1]) if len(path) >= MIN_POINTS else None


def distance_behind(msg: LaserScan, mount: tuple[float, float, float]) -> float | None:
    """Return the meters from the car's rear end to the nearest object behind; None when clear."""
    behind = -_path_points(msg, mount) - (mount[0] - REAR_X)
    path = np.sort(behind[behind > BODY_MARGIN])
    return float(path[MIN_POINTS - 1]) if len(path) >= MIN_POINTS else None
