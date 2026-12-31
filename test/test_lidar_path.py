"""Tests for lidar_path.gap_ahead: the free meters from the front bumper."""

import math

import pytest
from racecar_neo_ros2_driver import lidar_path
from sensor_msgs.msg import LaserScan

MOUNT = (0.2383, 0.0, math.pi)


def scan(points):
    """Return a scan of points (ahead, left) in meters from the lidar, as it is mounted."""
    msg = LaserScan(angle_min=-math.pi, angle_increment=math.tau / 1440, range_max=12.0)
    msg.range_min, ranges = 0.05, [math.inf] * 1440
    for x, y in points:
        angle = math.remainder(math.atan2(y, x) - MOUNT[2], math.tau)
        ranges[round((angle + math.pi) / msg.angle_increment) % 1440] = math.hypot(x, y)
    msg.ranges = ranges
    return msg


def test_from_the_bumper():
    wall = [(0.5, y / 100) for y in range(-10, 11, 2)]
    gap = lidar_path.gap_ahead(scan(wall), MOUNT)
    assert gap == pytest.approx(0.5 - 0.0492, abs=0.003)
    assert lidar_path.distance_ahead(scan(wall), MOUNT) == pytest.approx(0.5, abs=0.003)


def test_beside_the_car_does_not_count():
    """A wall 0.15 m to the left, from behind the car up to its bumper."""
    beside = [(x / 100, 0.15) for x in range(-30, 5)]
    assert lidar_path.gap_ahead(scan(beside), MOUNT) is None
    corner = [*beside, (0.10, 0.15), (0.12, 0.15), (0.14, 0.15)]
    assert lidar_path.gap_ahead(scan(corner), MOUNT) == pytest.approx(0.09, abs=0.005)
