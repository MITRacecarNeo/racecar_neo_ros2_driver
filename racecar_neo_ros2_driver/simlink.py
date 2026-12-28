"""
What the car tells a simulator about itself: /racecar/info and /api/v1/info.

The Sim Link app publishes the JSON on /racecar/info while the link is on and
the Mapper serves the same JSON over HTTP, so both build it here. A value the
car does not know is None, never a missing key.

No ROS dependency, so it is unit-testable.
"""

from __future__ import annotations

from collections.abc import Mapping
import json
import math
from pathlib import Path
import re
import socket
from typing import Any
import urllib.request

from . import apps, car_profile, frames
from .paths import config_dir

LINK_INTERFACE = '1.1'
BRIDGE_PORT = 9090
SERVICES = ('autonomy', 'mapview', 'simlink')
OFF_MESSAGE = 'Sim Link is off'

# Speed commands the straight runs use, as the calibration keys spell them.
COMMANDS = {'025': '0.25', '05': '0.5', '075': '0.75', '10': '1.0'}
SIDES = ('left', 'right')
CALIBRATION_FILES = ('dynamics', 'odom', 'throttle', 'frames')
STAMP = re.compile(r'(\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d)')
TCP_TABLES = (Path('/proc/net/tcp'), Path('/proc/net/tcp6'))
TCP_LISTEN = '0A'


def listening(port: int, tables: tuple[Path, ...] = TCP_TABLES) -> bool:
    """Check whether a program on this car listens on `port`, without connecting to it."""
    for table in tables:
        try:
            rows = table.read_text().splitlines()[1:]
        except OSError:
            continue
        for row in rows:
            cols = row.split()
            if cols[3] == TCP_LISTEN and int(cols[1].rsplit(':', 1)[1], 16) == port:
                return True
    return False


def link_on() -> bool:
    return listening(BRIDGE_PORT)


def app_request(on: bool | None = None, timeout: float = 2.0) -> dict[str, Any] | None:
    """
    Return the Sim Link app's state, or None when the app does not answer.

    With `on`, turn the link on or off first.
    """
    url = f'http://127.0.0.1:{apps.port("simlink")}/api/' + ('state' if on is None else 'link')
    body = None if on is None else json.dumps({'on': on}).encode()
    try:
        with urllib.request.urlopen(url, data=body, timeout=timeout) as reply:
            state = json.load(reply)
    except (OSError, ValueError):
        return None
    return state if isinstance(state, dict) else None


def number(value: Any) -> float | None:
    """Return `value` as a finite float, else None."""
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def active_cap(value: Any) -> float | None:
    """Return a speed cap as a fraction of full scale, or None when it is off (1.0)."""
    cap = number(value)
    return cap if cap is not None and cap < 1.0 else None


def speed_caps() -> tuple[float | None, float | None]:
    """Return (speed cap, mapping speed cap) as throttle_node loads them; None is off."""
    params = car_profile.node_params('throttle', 'throttle_node', config_dir())
    return active_cap(params.get('speed_cap')), active_cap(params.get('mapping_speed_cap'))


def lidar_info(scan: Any) -> dict[str, Any]:
    """Return the lidar's shape from a LaserScan; every value is None without one."""
    keys = ('samples', 'angle_min', 'angle_max', 'range_min', 'range_max', 'rate_hz')
    out: dict[str, Any] = {'model': None, **dict.fromkeys(keys)}
    if scan is None:
        return out
    out['samples'] = len(scan.ranges)
    for key in ('angle_min', 'angle_max', 'range_min', 'range_max'):
        value = number(getattr(scan, key))
        out[key] = None if value is None else round(value, 5)
    if scan.scan_time > 0:
        out['rate_hz'] = round(1.0 / scan.scan_time, 1)
    return out


def firmware_info(firmware: Mapping[str, str]) -> dict[str, Any]:
    """Return the speed range from the firmware's own report (/pit/firmware)."""
    return {
        'source': 'firmware' if firmware else None,
        'version': firmware.get('fw.version'),
        'min_speed_mps': number(firmware.get('speed.min_mps')),
        'max_speed_mps': number(firmware.get('speed.max_mps')),
        'slow_speed_mps': number(firmware.get('speed.slow_mps')),
        'deadband': number(firmware.get('speed.deadband')),
        'setpoint_offset_mps': None,
    }


def calibrated_at() -> str | None:
    """Return the newest calibration date written in the profile's files, or None."""
    stamps = []
    for name in CALIBRATION_FILES:
        try:
            first = car_profile.param_path(name).read_text().partition('\n')[0]
        except OSError:
            continue
        found = STAMP.search(first)
        if found:
            stamps.append(f'{found[1]}T{found[2]}')
    return max(stamps, default=None)


def calibration_info() -> dict[str, Any]:
    """Return the car profile's measured values, in the simulator's names."""
    dyn = car_profile.read_yaml(car_profile.param_path('dynamics'))
    odom = car_profile.node_params('odom', 'pit_node', config_dir())
    throttle = car_profile.node_params('throttle', 'throttle_node', config_dir())

    def by_command(name: str) -> dict[str, float | None]:
        found = {label: number(dyn.get(f'{name}_{key}')) for key, label in COMMANDS.items()}
        return {label: value for label, value in found.items() if value is not None}

    def by_side(name: str) -> dict[str, float | None]:
        return {side: number(dyn.get(f'{name}_{side}')) for side in SIDES}

    return {
        'steady_speed_mps': by_command('steady_speed_mps') or None,
        'rise_90_s': by_command('rise_90_s') or None,
        'stop_distance_mm': by_command('stop_distance_mm') or None,
        'stop_time_s': by_command('stop_time_s') or None,
        'steer_inner_deg': by_side('steer_inner_deg'),
        'steer_outer_deg': by_side('steer_outer_deg'),
        'turn_radius_mm': by_side('turn_radius_mm'),
        'servo_s': {
            'center_to_lock_left': number(dyn.get('servo_center_to_lock_s_left')),
            'center_to_lock_right': number(dyn.get('servo_center_to_lock_s_right')),
            'lock_to_lock': number(dyn.get('servo_lock_to_lock_s')),
        },
        'steering_trim': number(throttle.get('steering_trim')),
        'speed_scale': number(odom.get('odometry.speed_scale')),
        'yaw_scale': number(odom.get('odometry.yaw_rate_scale')),
        'encoder_turn_overread': by_side('encoder_turn_overread'),
        'calibrated': calibrated_at(),
    }


def car_info(
    driver_version: str,
    services: Mapping[str, bool],
    firmware: Mapping[str, str],
    scan: Any = None,
) -> dict[str, Any]:
    """Return the car's description for a simulator."""
    speed_cap, mapping_cap = speed_caps()
    return {
        'link_interface': LINK_INTERFACE,
        'driver_version': driver_version,
        'hostname': socket.gethostname(),
        'services': {name: bool(services.get(name)) for name in SERVICES},
        'ports': {'bridge': BRIDGE_PORT, 'api': apps.port('mapview')},
        'firmware': firmware_info(firmware),
        'lidar': lidar_info(scan),
        'frames': frames.current(),
        'calibration': calibration_info(),
        'caps': {
            'mapping_speed_cap': mapping_cap,
            'sim_speed_cap': None,
            'speed_cap': speed_cap,
        },
        'twin': {'available': False},
    }
