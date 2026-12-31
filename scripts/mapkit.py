"""
The loaded map for a page with a program on it (Modules).

MapSide keeps the map picture and Nav2's path, sets the car's pose, and loads a
map with `racecar map load`, as the Mapper and the Planner do. The car's own
place on the map comes from modulekit.ModuleNode.
"""

from __future__ import annotations

import gzip
from pathlib import Path
import sys
from typing import Any

from geometry_msgs.msg import PoseWithCovarianceStamped
import map_control
import mapview
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
import numpy as np
from planner_app import path_points
from racecar_neo_ros2_driver import missions
from racecar_neo_ros2_driver.maps import map_root, valid_name
from racecar_neo_ros2_driver.qos import LATCHED

MAP_COMMAND = [sys.executable, str(Path(__file__).resolve().parent / 'racecar_map.py')]
GONE = 'The map is no longer on the car.'
MAPPING = 'Finish the mapping run in the Mapper first.'


class MapSide:
    def __init__(self, node: Any) -> None:
        self._node = node
        self.job = mapview.Job(MAP_COMMAND)
        self.version = 0  # of the map picture
        self._map: Any = None
        self._packed: tuple[int, bytes] = (0, b'')
        self.plan: list[list[float]] = []
        self._pose = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        node.create_subscription(OccupancyGrid, '/map', self._map_cb, LATCHED)
        node.create_subscription(PathMsg, '/plan', self._plan_cb, 10)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._map = msg
        self.version += 1

    def _plan_cb(self, msg: PathMsg) -> None:
        self.plan = path_points(msg)

    def names(self) -> list[str]:
        """Return the maps that can be loaded."""
        rows = map_control.map_rows(map_root())
        return [r['name'] for r in rows if r['state'] != 'unsaved']

    def picture(self) -> tuple[dict[str, Any], bytes] | None:
        """Return the loaded map as mapview.Handler sends it."""
        msg, version = self._map, self.version
        if msg is None:
            return None
        if self._packed[0] != version:
            cells = np.asarray(msg.data, dtype=np.int8).tobytes()
            self._packed = (version, gzip.compress(cells, compresslevel=5))
        return {**mapview.grid_info(msg.info), 'version': version}, self._packed[1]

    def load(self, name: Any, mode: str) -> str:
        """Start loading a map; return what forbids it. `mode` is what autonomy does now."""
        if not isinstance(name, str) or not valid_name(name) or name not in self.names():
            return GONE
        if mode == 'mapping':
            return MAPPING
        self.plan = []
        started = self.job.start(mapview.action_argv({'action': 'load', 'name': name}))
        return '' if started else 'A map is loading.'

    def set_pose(self, x: float, y: float, yaw: float) -> None:
        self._pose.publish(mapview.pose_message(self._node, x, y, yaw))

    def shown(self) -> dict[str, Any]:
        job = self.job.state()
        failed = not job['running'] and job['code'] not in (None, 0)
        lines = job['lines']
        return {
            'version': self.version,
            'loading': job['argv'][1] if job['running'] else None,
            'failed': (
                [job['id'], lines[-1].removeprefix('racecar map: ')] if failed and lines else None
            ),
        }


def mission_points(on_map: str, name: str) -> list[dict[str, Any]]:
    """Return a saved mission's waypoints as a program holds them."""
    return [
        {'x': w['x'], 'y': w['y'], 'heading': w['heading_deg'], 'radius': w['radius_m']}
        for w in missions.load(on_map, name)['waypoints']
    ]
