#!/usr/bin/env python3
"""
RACECAR Neo AR marker follow service: drive to an AR marker, as a web dashboard.

The app finds ArUco markers in the camera picture itself, 15 times a second;
the Coral is not used. Per picture:

  markers of marker_type -> target_marker, or every ID -> largest = target

A marker's size is its longest side, so one seen at an angle does not look
farther away than it is. The controller and the stops are in
scripts/followkit.py, shared with Car Follow.

The Camera button asks the 8080 home page, which turns the camera on or off for
the whole car by restarting teleop.

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper. The shipped yaml
has speed at 0.0, so the car cannot drive until the slider is raised.
"""

from pathlib import Path
import sys
import threading
from typing import Any

import cv2
import numpy as np
from racecar_neo_ros2_driver import apps, behaviors
import rclpy

PORT = apps.port('markerfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import followkit  # noqa: E402, I100
from followkit import GRAY, ORANGE  # noqa: E402
import labkit  # noqa: E402
import webui  # noqa: E402

SMALLEST_STOP = 0.001  # about 18 pixels

TUNE_KEYS = followkit.CONTROL_KEYS
TEXT_KEYS = ('marker_type', 'target_marker')

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict[str, Any] = {**followkit.first_state('no_camera'), 'ids': []}


def _clean(p: dict[str, Any]) -> None:
    """Clamp every tunable into its range. Caller holds _lock."""
    behaviors.clean_target(p, SMALLEST_STOP)
    if p['marker_type'] not in behaviors.MARKER_TYPES:
        p['marker_type'] = '5x5'
    text = str(p['target_marker']).strip()
    p['target_marker'] = (
        str(int(text)) if text.isdecimal() and int(text) < behaviors.MARKER_IDS else ''
    )


# Shipped defaults in markerfollow.yaml; saved tuning in the car profile
# (dashboards/markerfollow.yaml), loaded on top.
TUNING = labkit.Tuning(
    'markerfollow',
    BASE / 'markerfollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=_clean,
    text_keys=TEXT_KEYS,
)
_params = TUNING.params
LOG = labkit.RunLog('markerfollow', followkit.LOG_HEADER, _marks)


def draw_overlay(
    img: np.ndarray,
    scale: float,
    found: list[dict[str, Any]],
    target: dict[str, Any] | None,
    stop_size: float,
) -> None:
    """Draw the markers' outlines and IDs, and the stop size around the target."""
    for d in sorted(found, key=lambda d: d is target):
        color = ORANGE if d is target else GRAY
        points = np.rint(d['corners'] * scale).astype(np.int32)
        cv2.polylines(img, [points], True, color, 3 if d is target else 1, cv2.LINE_AA)
        x, y = points.min(axis=0)
        followkit.draw_label(img, int(x), int(y), f'ID {d["label"]}', color)
    followkit.draw_stop_size(img, scale, target, stop_size)


class MarkerFollowNode(followkit.FollowNode):
    silent = 'no_camera'

    def __init__(self) -> None:
        super().__init__('markerfollow', TUNING, LOG, _state, _lock)

    def look(self, frame: np.ndarray, now: float) -> None:
        with _lock:
            marker_type = _params['marker_type']
        self.detected(behaviors.find_markers(frame, marker_type), now)

    def pick(
        self, found: list[dict[str, Any]], p: dict[str, Any]
    ) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
        return found, behaviors.pick_marker(found, p)

    def overlay(self, img: np.ndarray, scale: float, p: dict[str, Any]) -> None:
        draw_overlay(img, scale, self._kept, self.follower.target, p['safety_area'])

    def more_state(self) -> dict[str, Any]:
        live = _state['state'] != self.silent
        return {'ids': sorted({int(d['label']) for d in self._kept}) if live else []}


class Handler(followkit.FollowHandler):
    node: MarkerFollowNode
    html = BASE / 'markerfollow.html'
    tuning, log, state, marks, lock = TUNING, LOG, _state, _marks, _lock
    switch = 'camera'

    def do_GET(self) -> None:
        if not self.get_shared():
            self.send_error(404)

    def do_POST(self) -> None:
        if not self.refuse_cross_site() and not self.post_shared():
            self.send_error(404)


def main() -> None:
    TUNING.load()
    rclpy.init()
    Handler.node = MarkerFollowNode()
    print(f'AR marker follow dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(Handler.node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
