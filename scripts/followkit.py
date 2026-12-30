"""
The controller, stops and page routes shared by Car Follow and Marker Follow.

An app finds things in the camera picture and picks its target; this file
does the rest. A target is a dict with its center and size in camera pixels
(cx, cy, w, h) and a label.

The target's offset from the picture center, -1 to 1, is the error; steering is
angle_kp * error + angle_kd * (change in error). The throttle is speed,
reduced by speed_kp as the target grows, and 0 from safety_area on. /drive is
published at a fixed rate from a timer, which also applies the stops:

  - no target for target_hold seconds: the last command is held that long,
    then the car stops
  - something in the car's path closer than stop_distance on the lidar, or no
    lidar data while stop_distance is set

The controller follows the NeoRacer's Pure Pursuit dashboard (Neobotics
Foundation), with the same setting names and defaults.
"""

from __future__ import annotations

import json
from pathlib import Path
import threading
import time
from typing import Any
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from ackermann_msgs.msg import AckermannDriveStamped
import cv2
import labkit
from nav_msgs.msg import Odometry
import numpy as np
from racecar_neo_ros2_driver import apps, frames, imaging
from racecar_neo_ros2_driver.lidar_path import distance_ahead
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
import webui

PUBLISH_RATE_HZ = 15.0  # /drive rate, and the rate angle_kd is tuned at
SPEED_UP = 0.2  # part of the way to a higher throttle covered per tick; a lower one is immediate
PREVIEW_RATE_HZ = 15.0
STALE_SEC = 0.5  # sensor data older than this counts as missing
HOME_TIMEOUT_SEC = 5.0
# Overlay colors, BGR, matching the dashboard's tokens.
ORANGE = (75, 154, 244)
GOLD = (74, 184, 255)
GRAY = (200, 200, 200)
INK = (32, 31, 35)

CONTROL_KEYS = (
    'angle_kp',
    'angle_kd',
    'speed',
    'speed_kp',
    'safety_area',
    'stop_distance',
    'target_hold',
)
LOG_HEADER = 't,offset,size,steer,speed_cmd,speed_ms,lost'
FEATURE_WORDS = {'camera': 'the camera', 'detections': 'detections'}


def clean_control(p: dict[str, Any], smallest_stop: float) -> None:
    """Clamp the controller's settings into range."""
    p['speed'] = labkit.clamp_speed(p['speed'])
    p['speed_kp'] = max(0.0, min(1.0, float(p['speed_kp'])))
    p['angle_kp'] = max(0.0, float(p['angle_kp']))
    p['angle_kd'] = max(0.0, float(p['angle_kd']))
    p['safety_area'] = max(smallest_stop, min(1.0, float(p['safety_area'])))
    p['stop_distance'] = max(0.0, float(p['stop_distance']))
    p['target_hold'] = max(0.0, float(p['target_hold']))


def first_state(silent: str) -> dict[str, Any]:
    """Return the page's state before the first tick."""
    return {
        'state': silent,
        'target': None,
        'error': None,
        'size': None,
        'steer': 0.0,
        'speed_cmd': 0.0,
        'ahead': None,
        'res': [0, 0],
        'det_fps': 0.0,
        'enc_speed': 0.0,
        'hist': [],
    }


# -- preview --


def dashed_box(img: np.ndarray, x0: int, y0: int, x1: int, y1: int) -> None:
    dash, gap = 8, 6
    for a in range(x0, x1, dash + gap):
        for y in (y0, y1):
            cv2.line(img, (a, y), (min(a + dash, x1), y), GOLD, 2)
    for a in range(y0, y1, dash + gap):
        for x in (x0, x1):
            cv2.line(img, (x, a), (x, min(a + dash, y1)), GOLD, 2)


def draw_label(img: np.ndarray, x: int, y: int, text: str, color: tuple[int, int, int]) -> None:
    """Draw a label whose bottom left corner is (x, y), kept inside the picture."""
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    top, x = max(0, y - th - 8), max(0, min(img.shape[1] - tw - 8, x))
    cv2.rectangle(img, (x, top), (x + tw + 8, top + th + 8), color, -1)
    at = (x + 4, top + th + 4)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.45, INK, 1, cv2.LINE_AA)


def draw_stop_size(
    img: np.ndarray, scale: float, target: dict[str, Any] | None, stop_size: float
) -> None:
    """Draw the target's box at the stop size around its center."""
    h, w = img.shape[:2]
    if target is None or target['w'] * target['h'] <= 0:
        return
    grow = (stop_size * w * h / (target['w'] * target['h'] * scale * scale)) ** 0.5
    cx, cy = target['cx'] * scale, target['cy'] * scale
    half_w, half_h = target['w'] * scale * grow / 2, target['h'] * scale * grow / 2
    dashed_box(
        img,
        max(1, int(cx - half_w)),
        max(1, int(cy - half_h)),
        min(w - 2, int(cx + half_w)),
        min(h - 2, int(cy + half_h)),
    )


# -- the node --


class FollowNode(Node):
    """
    Steer toward a target and stop short of it.

    A subclass calls detected() with what it found, and defines pick() and
    overlay(). `silent` is the state shown while nothing calls detected().
    """

    silent = 'detections_off'

    def __init__(
        self,
        app_id: str,
        tuning: labkit.Tuning,
        log: labkit.RunLog,
        state: dict[str, Any],
        lock: threading.Lock,
    ) -> None:
        super().__init__(app_id)
        self._tuning, self._log, self._page, self._lock = tuning, log, state, lock
        with lock:
            camera = tuning.params['camera_topic']
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate(app_id)
        self.create_subscription(Image, camera, self._image_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_profile_sensor_data)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._actuate)

        self.preview = b''
        self._mount = frames.laser_mount()
        self._res = (640, 480)
        self._last_preview = 0.0
        self._kept: list[dict[str, Any]] = []
        self._target: dict[str, Any] | None = None
        self._error = 0.0
        self._size = 0.0
        self._steer_cmd = 0.0
        self._speed_cmd = 0.0
        self._ahead: float | None = None
        self._enc = 0.0
        # Monotonic seconds of the last message or sight; None before the first.
        self._det_at: float | None = None
        self._seen_at: float | None = None
        self._scan_at: float | None = None
        self._det_stamps: list[float] = []

    # -- what an app defines --

    def pick(
        self, found: list[dict[str, Any]], p: dict[str, Any]
    ) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
        """Return what counts of `found`, and the target among it."""
        raise NotImplementedError

    def overlay(self, img: np.ndarray, scale: float, p: dict[str, Any]) -> None:
        """Draw what was found on the preview."""
        raise NotImplementedError

    def look(self, frame: np.ndarray, now: float) -> None:
        """Use a camera picture, for an app that finds its targets itself."""

    def more_state(self) -> dict[str, Any]:
        """Return the app's own part of the page's state. Runs under the lock."""
        return {}

    # -- topics --

    def _odom_cb(self, msg: Odometry) -> None:
        self._enc = msg.twist.twist.linear.x

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan_at = time.monotonic()
        self._ahead = distance_ahead(msg, self._mount)

    def _image_cb(self, msg: Image) -> None:
        self._res = (msg.width, msg.height)
        now = time.monotonic()
        if now - self._last_preview < 1.0 / PREVIEW_RATE_HZ:
            return
        self._last_preview = now
        frame = imaging.bgr(msg)
        if frame is None:
            return
        self.look(frame, now)
        with self._lock:
            p = dict(self._tuning.params)
        small = imaging.fit_width(frame, int(p['preview_width']))
        if self._det_at is not None and now - self._det_at < STALE_SEC:
            self.overlay(small, small.shape[1] / frame.shape[1], p)
        self.preview = imaging.jpeg(small, int(p['preview_quality']))

    # -- control --

    def detected(self, found: list[dict[str, Any]], now: float) -> None:
        """Pick the target and steer toward it."""
        with self._lock:
            p = dict(self._tuning.params)
        self._det_at = now
        self._det_stamps = [t for t in self._det_stamps if now - t < 2.0] + [now]
        self._kept, self._target = self.pick(found, p)
        if self._target is not None:
            width, height = self._res
            error = (self._target['cx'] - width / 2) / (width / 2)
            gap = now - self._seen_at if self._seen_at is not None else STALE_SEC
            # The change per 1/15 s, whatever the detection rate; none after a
            # gap, where the last error says nothing.
            change = (error - self._error) / (gap * PUBLISH_RATE_HZ) if 0 < gap < STALE_SEC else 0
            steer = p['angle_kp'] * error + p['angle_kd'] * change
            self._steer_cmd = max(-1.0, min(1.0, steer))
            self._error = error
            self._size = self._target['w'] * self._target['h'] / (width * height)
            self._seen_at = now
        t, lost = labkit.now(), 0 if self._target is not None else 1
        self._log.rows.append(
            f'{t},{self._error:.4f},{self._size:.4f},{self._steer_cmd:.4f},'
            f'{self._speed_cmd:.3f},{self._enc:.3f},{lost}\n'
        )
        self._log.hist.append([t, round(self._error, 4), round(self._size, 4), lost])

    def situation(self, p: dict[str, Any], now: float) -> str:
        """Return what the car is doing: the first stop that applies, else following."""
        live = self._det_at is not None and now - self._det_at <= STALE_SEC
        held = self._seen_at is not None and now - self._seen_at <= p['target_hold']
        # A short silence, such as a model being loaded, is a lost target.
        if not live and not held:
            return self.silent
        if p['stop_distance'] > 0:
            if self._scan_at is None or now - self._scan_at > STALE_SEC:
                return 'no_lidar'
            if self._ahead is not None and self._ahead < p['stop_distance']:
                return 'too_close'
        if self._target is None or not live:
            return 'holding' if held else 'no_target'
        return 'at_stop_size' if self._size >= p['safety_area'] else 'following'

    def _actuate(self) -> None:
        self.step(time.monotonic())
        if self.drive_gate.allow(self._speed_cmd != 0.0):
            self._pub.publish(labkit.drive_msg(self._speed_cmd, self._steer_cmd))

    def step(self, now: float) -> None:
        """Update the throttle for the current situation."""
        with self._lock:
            p = dict(self._tuning.params)
        state = self.situation(p, now)
        if state in ('following', 'at_stop_size'):
            near = self._size / p['safety_area']
            goal = p['speed'] * (1.0 - p['speed_kp'] * near) if near < 1.0 else 0.0
            self._speed_cmd = min(goal, self._speed_cmd + SPEED_UP * (goal - self._speed_cmd))
        elif state != 'holding':
            self._speed_cmd = 0.0
            if state in ('no_target', self.silent):
                self._steer_cmd = 0.0
        # The Stop button and a lowered slider act at once, during a hold too.
        self._speed_cmd = labkit.clamp_speed(min(self._speed_cmd, p['speed']))
        # The target on the page, None unless it is in view now.
        target = self._target if state in ('following', 'at_stop_size', 'too_close') else None
        with self._lock:
            self._page.update(
                {
                    'state': state,
                    'target': target['label'] if target else None,
                    'error': round(self._error, 3) if target else None,
                    'size': round(self._size, 4) if target else None,
                    'steer': round(self._steer_cmd, 3),
                    'speed_cmd': round(self._speed_cmd, 3),
                    'ahead': None if self._ahead is None else round(self._ahead, 2),
                    'res': list(self._res),
                    'det_fps': round(sum(now - t < 2.0 for t in self._det_stamps) / 2.0, 1),
                    'enc_speed': round(self._enc, 3),
                    'hist': self._log.thin(),
                    **self.more_state(),
                }
            )


# -- the car's camera and detections --


def home_page(path: str, body: dict[str, Any] | None = None) -> dict[str, Any] | None:
    """Ask the home page on this car; None when it does not answer."""
    request = Request(
        f'http://127.0.0.1:{apps.home_port()}{path}',
        data=None if body is None else json.dumps(body).encode(),
        headers={'Content-Type': 'application/json'},
    )
    try:
        with urlopen(request, timeout=HOME_TIMEOUT_SEC) as r:
            return json.load(r)
    except HTTPError as e:  # a refusal carries its reason
        try:
            return json.load(e)
        except ValueError:
            return None
    except (OSError, ValueError):
        return None


def feature(name: str) -> dict[str, Any]:
    """
    Return a switch of the home page (camera or detections).

    state is active, activating, inactive or unknown, and wanted is what it
    asks for. on lists the features that are on.
    """
    view = home_page('/api/features') or {}
    items = {f['id']: f for f in view.get('items', [])}
    found = items.get(name, {})
    return {
        'state': found.get('state', 'unknown'),
        'wanted': bool(found.get('wanted')),
        'on': [k for k in FEATURE_WORDS if items.get(k, {}).get('state') == 'active'],
        'message': view.get('job', {}).get('message', ''),
    }


def set_feature(name: str, on: bool) -> str:
    """Turn a feature on or off; return what went wrong, '' when the change started."""
    reply = home_page('/api/feature', {'feature': name, 'on': on})
    if reply is None:
        return 'The home page does not answer.'
    if reply.get('ok'):
        return ''
    return str(reply.get('message') or f'Could not change {FEATURE_WORDS[name]}.')


# -- the page --


class FollowHandler(webui.AppHandler):
    """The routes both pages use. A subclass sets these fields and adds its own routes."""

    node: Any
    html: Path
    tuning: labkit.Tuning
    log: labkit.RunLog
    state: dict[str, Any]
    marks: labkit.Marks
    lock: threading.Lock
    switch: str  # the home page feature behind the page's button, also its path

    def get_shared(self) -> bool:
        """Answer a GET both pages use; return False for any other path."""
        if self.serve_asset():
            return True
        if self.path == '/':
            self.page(self.html)
        elif self.path.startswith('/frame'):
            data = self.node.preview
            if data:
                self.send(200, data, 'image/jpeg', cache='no-store')
            else:
                self.send_error(503)
        elif self.path == '/state':
            with self.lock:
                body = json.dumps(
                    {**self.state, 'params': self.tuning.params, 'marks': list(self.marks)}
                )
            self.send(200, body.encode(), 'application/json')
        elif self.path == f'/{self.switch}':
            self.send_json(feature(self.switch))
        else:
            return bool(self.log.get(self))
        return True

    def answer(self, wrong: str, code: int = 409) -> None:
        self.send_json({'ok': not wrong, 'message': wrong}, 200 if not wrong else code)

    def post_shared(self) -> bool:
        """Answer a POST both pages use; return False for any other path."""
        if self.log.post(self):
            return True
        if self.path == f'/{self.switch}':
            self.answer(set_feature(self.switch, self.read_json().get('on') is True))
            return True
        if self.path == '/params':
            self.tuning.update(self.read_json())
        elif self.path == '/save':
            self.tuning.save()
        elif self.path == '/load':
            self.tuning.load()
        else:
            return False
        self.send(200, b'ok', 'text/plain')
        return True
