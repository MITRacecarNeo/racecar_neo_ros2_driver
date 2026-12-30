#!/usr/bin/env python3
"""
RACECAR Neo car-follow service: chase a detected object, as a web dashboard.

Detections come from edgetpu_node (/edgetpu/inference), which runs the chosen
model on the Coral. Per detection message:

  score threshold -> class -> the best max_detections -> largest box = target

The target's offset from the image center, -1 to 1, is the error; steering is
angle_kp * error + angle_kd * (change in error). The throttle is speed,
reduced by speed_kp as the target's box grows, and 0 from safety_area on.
/drive is published at a fixed rate from a timer, which also applies the
stops:

  - no target for target_hold seconds: the last command is held that long,
    then the car stops
  - something in the car's path closer than stop_distance on the lidar, or no
    lidar data while stop_distance is set

The Detections switch asks the 8080 home page, which turns the feature on or
off for the whole car by restarting teleop.

The page also lists the detection models, loads one into edgetpu_node, and
takes uploads. The choice is kept in the car profile (params/edgetpu.yaml).

The controller follows the NeoRacer's Pure Pursuit dashboard (Neobotics
Foundation), with the same setting names and defaults.

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper. The shipped yaml
has speed at 0.0, so the car cannot drive until the slider is raised.
"""

import json
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen

from ackermann_msgs.msg import AckermannDriveStamped
import cv2
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import numpy as np
from racecar_neo_ros2_driver import apps, car_profile, detection_model, frames, imaging
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from vision_msgs.msg import Detection2DArray

PORT = apps.port('carfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

CONFIG_DIR = BASE.parents[2] / 'config'
PUBLISH_RATE_HZ = 15.0  # /drive rate, and the rate angle_kd is tuned at
SPEED_UP = 0.2  # part of the way to a higher throttle covered per tick; a lower one is immediate
PREVIEW_RATE_HZ = 15.0
HALF_CLEAR = 0.21  # meters either side of the car's center line: half its width plus margin
MIN_POINTS = 3  # lidar points that make an obstacle; one or two are noise
STALE_SEC = 0.5  # sensor data older than this counts as missing
MODEL_STALE_SEC = 3.0  # edgetpu_node reports its model once a second
LOAD_TIMEOUT_SEC = 20.0
MAX_MODEL_BYTES = 40 * 1024 * 1024
DETECTOR = 'edgetpu_node'
DIAGNOSTIC = 'EdgeTPU Inference'
HOME_TIMEOUT_SEC = 5.0
PARAMS_HEADER = '# Detection model chosen on the Car Follow page.\n'
# Overlay colors, BGR, matching the dashboard's tokens.
ORANGE = (75, 154, 244)
GOLD = (74, 184, 255)
GRAY = (200, 200, 200)
INK = (32, 31, 35)

TEXT_KEYS = ('target_class',)
INT_KEYS = ('max_detections',)
TUNE_KEYS = (
    'score_threshold',
    'max_detections',
    'angle_kp',
    'angle_kd',
    'speed',
    'speed_kp',
    'safety_area',
    'stop_distance',
    'target_hold',
)

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict[str, Any] = {
    'state': 'detections_off',
    'target': None,
    'error': None,
    'size': None,
    'steer': 0.0,
    'speed_cmd': 0.0,
    'ahead': None,
    'res': [0, 0],
    'det_fps': 0.0,
    'enc_speed': 0.0,
    'model': None,
    'hist': [],
}
_preview = b''


def _clean(p: dict[str, Any]) -> None:
    """Clamp every tunable into its range. Caller holds _lock."""
    p['speed'] = labkit.clamp_speed(p['speed'])
    p['speed_kp'] = max(0.0, min(1.0, float(p['speed_kp'])))
    p['angle_kp'] = max(0.0, float(p['angle_kp']))
    p['angle_kd'] = max(0.0, float(p['angle_kd']))
    p['score_threshold'] = max(0.0, min(1.0, float(p['score_threshold'])))
    p['max_detections'] = max(1, int(p['max_detections']))
    p['safety_area'] = max(0.01, min(1.0, float(p['safety_area'])))
    p['stop_distance'] = max(0.0, float(p['stop_distance']))
    p['target_hold'] = max(0.0, float(p['target_hold']))


# Shipped defaults in carfollow.yaml; saved tuning in the car profile
# (dashboards/carfollow.yaml), loaded on top.
TUNING = labkit.Tuning(
    'carfollow',
    BASE / 'carfollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=_clean,
    int_keys=INT_KEYS,
    text_keys=TEXT_KEYS,
)
_params = TUNING.params
LOG = labkit.RunLog('carfollow', 't,offset,size,steer,speed_cmd,speed_ms,lost', _marks)


# -- control --


def detections(msg: Detection2DArray) -> list[dict[str, Any]]:
    """Return the message's detections, boxes in camera pixels."""
    found = []
    for d in msg.detections:
        best = d.results[0].hypothesis if d.results else None
        found.append(
            {
                'cx': d.bbox.center.position.x,
                'cy': d.bbox.center.position.y,
                'w': d.bbox.size_x,
                'h': d.bbox.size_y,
                'score': round(float(best.score), 3) if best else 1.0,
                'label': str(best.class_id) if best else '',
            }
        )
    return found


def pick_target(
    found: list[dict[str, Any]], p: dict[str, Any]
) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
    """Return the detections that count, best first, and the largest of them."""
    kept = [
        d
        for d in found
        if d['score'] >= p['score_threshold'] and p['target_class'] in ('', d['label'])
    ]
    kept = sorted(kept, key=lambda d: d['score'], reverse=True)[: p['max_detections']]
    return kept, max(kept, key=lambda d: d['w'] * d['h'], default=None)


def distance_ahead(msg: LaserScan, mount: tuple[float, float, float]) -> float | None:
    """
    Return the meters from the lidar to the nearest object in the car's path.

    The path is the car's width straight ahead. None when it is clear.
    """
    _, side, yaw = mount
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment + yaw
    valid = (ranges > msg.range_min) & (ranges < msg.range_max)
    ranges, angles = ranges[valid], angles[valid]
    forward, left = ranges * np.cos(angles), ranges * np.sin(angles) + side
    path = np.sort(forward[(forward > 0) & (np.abs(left) < HALF_CLEAR)])
    return float(path[MIN_POINTS - 1]) if len(path) >= MIN_POINTS else None


# -- preview --


def dashed_box(img: np.ndarray, x0: int, y0: int, x1: int, y1: int) -> None:
    dash, gap = 8, 6
    for a in range(x0, x1, dash + gap):
        for y in (y0, y1):
            cv2.line(img, (a, y), (min(a + dash, x1), y), GOLD, 2)
    for a in range(y0, y1, dash + gap):
        for x in (x0, x1):
            cv2.line(img, (x, a), (x, min(a + dash, y1)), GOLD, 2)


def draw_overlay(
    img: np.ndarray,
    scale: float,
    kept: list[dict[str, Any]],
    target: dict[str, Any] | None,
    stop_size: float,
) -> None:
    """Draw the boxes, and the target's box at the stop size around its center."""
    h, w = img.shape[:2]
    for d in sorted(kept, key=lambda d: d is target):
        color = ORANGE if d is target else GRAY
        x0, y0 = int((d['cx'] - d['w'] / 2) * scale), int((d['cy'] - d['h'] / 2) * scale)
        x1, y1 = int((d['cx'] + d['w'] / 2) * scale), int((d['cy'] + d['h'] / 2) * scale)
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 3 if d is target else 1)
        text = f'{d["label"]} {d["score"]:.2f}'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        top = max(0, y0 - th - 8)
        cv2.rectangle(img, (x0, top), (x0 + tw + 8, top + th + 8), color, -1)
        at = (x0 + 4, top + th + 4)
        cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.45, INK, 1, cv2.LINE_AA)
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


class CarFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('carfollow')
        with _lock:
            camera, found = _params['camera_topic'], _params['detections_topic']
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('carfollow')
        self.create_subscription(Image, camera, self._image_cb, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, found, self._det_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._diag_cb, 10)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._actuate)
        self.detector = AsyncParameterClient(self, DETECTOR)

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

    def _odom_cb(self, msg: Odometry) -> None:
        self._enc = msg.twist.twist.linear.x

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan_at = time.monotonic()
        self._ahead = distance_ahead(msg, self._mount)

    def _diag_cb(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            if status.name == DIAGNOSTIC:
                values = {kv.key: kv.value for kv in status.values}
                with _lock:
                    MODELS.reported(values.get('model', ''), values.get('avg_inference_ms', ''))

    def _image_cb(self, msg: Image) -> None:
        global _preview
        self._res = (msg.width, msg.height)
        now = time.monotonic()
        if now - self._last_preview < 1.0 / PREVIEW_RATE_HZ:
            return
        self._last_preview = now
        frame = imaging.bgr(msg)
        if frame is None:
            return
        with _lock:
            p = dict(_params)
        small = imaging.fit_width(frame, int(p['preview_width']))
        fresh = self._det_at is not None and now - self._det_at < STALE_SEC
        if fresh:
            scale = small.shape[1] / frame.shape[1]
            draw_overlay(small, scale, self._kept, self._target, p['safety_area'])
        data = imaging.jpeg(small, int(p['preview_quality']))
        with _lock:
            _preview = data

    def _det_cb(self, msg: Detection2DArray) -> None:
        self.detected(detections(msg), time.monotonic())

    def detected(self, found: list[dict[str, Any]], now: float) -> None:
        """Pick the target and steer toward it."""
        with _lock:
            p = dict(_params)
        self._det_at = now
        self._det_stamps = [t for t in self._det_stamps if now - t < 2.0] + [now]
        self._kept, self._target = pick_target(found, p)
        if self._target is not None:
            width, height = self._res
            error = (self._target['cx'] - width / 2) / (width / 2)
            gap = now - self._seen_at if self._seen_at is not None else STALE_SEC
            # The change per 1/15 s, whatever rate the model runs at; none
            # after a gap, where the last error says nothing.
            change = (error - self._error) / (gap * PUBLISH_RATE_HZ) if 0 < gap < STALE_SEC else 0
            steer = p['angle_kp'] * error + p['angle_kd'] * change
            self._steer_cmd = max(-1.0, min(1.0, steer))
            self._error = error
            self._size = self._target['w'] * self._target['h'] / (width * height)
            self._seen_at = now
        t, lost = labkit.now(), 0 if self._target is not None else 1
        LOG.rows.append(
            f'{t},{self._error:.4f},{self._size:.4f},{self._steer_cmd:.4f},'
            f'{self._speed_cmd:.3f},{self._enc:.3f},{lost}\n'
        )
        LOG.hist.append([t, round(self._error, 4), round(self._size, 4), lost])

    def situation(self, p: dict[str, Any], now: float) -> str:
        """Return what the car is doing: the first stop that applies, else following."""
        live = self._det_at is not None and now - self._det_at <= STALE_SEC
        held = self._seen_at is not None and now - self._seen_at <= p['target_hold']
        # A short silence, such as a model being loaded, is a lost target.
        if not live and not held:
            return 'detections_off'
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
        with _lock:
            p = dict(_params)
        state = self.situation(p, now)
        if state in ('following', 'at_stop_size'):
            near = self._size / p['safety_area']
            goal = p['speed'] * (1.0 - p['speed_kp'] * near) if near < 1.0 else 0.0
            self._speed_cmd = min(goal, self._speed_cmd + SPEED_UP * (goal - self._speed_cmd))
        elif state != 'holding':
            self._speed_cmd = 0.0
            if state in ('no_target', 'detections_off'):
                self._steer_cmd = 0.0
        # The Stop button and a lowered slider act at once, during a hold too.
        self._speed_cmd = labkit.clamp_speed(min(self._speed_cmd, p['speed']))
        # The target on the page, None unless it is in view now.
        target = self._target if state in ('following', 'at_stop_size', 'too_close') else None
        with _lock:
            _state.update(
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
                    'model': MODELS.running(),
                    'hist': LOG.thin(),
                }
            )

    def load_model(self, path: str) -> str:
        """Load a model into edgetpu_node; return what went wrong, '' when it runs."""
        if not self.detector.services_are_ready():
            return 'Detections are not running.'
        done = threading.Event()
        # Class names come from the model itself, so labels_path is cleared.
        future = self.detector.set_parameters_atomically(
            [Parameter('model_path', value=path), Parameter('labels_path', value='')]
        )
        future.add_done_callback(lambda _: done.set())
        if not done.wait(LOAD_TIMEOUT_SEC) or future.result() is None:
            return 'The model did not load.'
        result = future.result().result
        return '' if result.successful else result.reason


# -- models --


class Models:
    """The model files on the car, and the one edgetpu_node runs."""

    def __init__(self) -> None:
        self._path = ''
        self._at = 0.0
        self._ms: dict[str, float] = {}  # measured, by file name
        self._facts: dict[tuple[str, int], tuple[list[str], str]] = {}

    def reported(self, path: str, ms: str) -> None:
        """Take the node's report. Caller holds _lock."""
        self._path, self._at = path, time.monotonic()
        try:
            if float(ms) > 0:
                self._ms[Path(path).name] = float(ms)
        except ValueError:
            pass

    def running(self) -> str | None:
        """Return the file name of the model edgetpu_node runs. Caller holds _lock."""
        fresh = self._path and time.monotonic() - self._at < MODEL_STALE_SEC
        return Path(self._path).name if fresh else None

    def _describe(self, path: Path) -> tuple[list[str], str]:
        key = (str(path), path.stat().st_mtime_ns)
        if key not in self._facts:
            names = detection_model.class_names(path)
            width, height = detection_model.input_size(path)
            self._facts[key] = ([names[i] for i in sorted(names)], f'{width}x{height}')
        return self._facts[key]

    def chosen(self) -> str:
        """Return the file name of the model that loads when detections start."""
        params = car_profile.node_params('edgetpu', DETECTOR, CONFIG_DIR)
        return Path(str(params.get('model_path') or '')).name

    def listed(self) -> list[dict[str, Any]]:
        with _lock:
            running, ms = self.running(), dict(self._ms)
        active = running or self.chosen()
        out = []
        for m in detection_model.model_files():
            try:
                classes, size = self._describe(m.path)
            except (OSError, ValueError, RuntimeError):
                classes, size = [], ''
            out.append(
                {
                    'file': m.path.name,
                    'title': m.title,
                    'student': m.student,
                    'classes': classes,
                    'input': size,
                    'ms': round(ms[m.path.name], 1) if m.path.name in ms else None,
                    'active': m.path.name == active,
                }
            )
        return out

    @staticmethod
    def find(name: str) -> detection_model.ModelFile | None:
        return next((m for m in detection_model.model_files() if m.path.name == name), None)

    def use(self, name: str, node: CarFollowNode) -> str:
        """Load a model and keep the choice; return what went wrong."""
        m = self.find(name)
        if m is None:
            return 'The model is no longer on the car.'
        path = str(m.path) if m.student else f'models/{m.path.name}'
        wrong = node.load_model(path)
        if wrong:
            return wrong
        car_profile.write_params(
            'edgetpu', DETECTOR, {'model_path': path, 'labels_path': ''}, PARAMS_HEADER, merge=True
        )
        with _lock:
            self._path, self._at = str(m.path), time.monotonic()
            wanted = _params['target_class']
        if wanted and wanted not in self._describe(m.path)[0]:
            TUNING.update({'target_class': ''})
        return ''

    @staticmethod
    def add(name: str, data: bytes, replace: bool) -> tuple[int, str]:
        """Store an uploaded model; return the HTTP status and the reason for a refusal."""
        try:
            name = detection_model.safe_name(name)
        except ValueError as e:
            return 400, str(e)
        if name in detection_model.SHIPPED:
            return 400, 'A model that comes with the car has this name.'
        folder = detection_model.student_dir()
        target = folder / name
        if target.exists() and not replace:
            return 409, 'exists'
        part = folder / f'.{name}.part'
        try:
            part.write_bytes(data)
            wrong = detection_model.problem(part)
            if wrong:
                return 400, wrong
            os.replace(part, target)
        except OSError as e:
            return 500, f'The car could not save the model: {e.strerror}.'
        finally:
            part.unlink(missing_ok=True)
        return 200, ''

    def delete(self, name: str) -> str:
        m = self.find(name)
        if m is None or not m.student:
            return 'The model is no longer on the car.'
        with _lock:
            running = self.running()
        if name in (running, self.chosen()):
            return 'The model is in use.'
        m.path.unlink()
        return ''


MODELS = Models()


# -- the Detections feature --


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


def detection_feature() -> dict[str, Any]:
    """Return the switch: state (active, activating, inactive, unknown) and what it asks for."""
    view = home_page('/api/features') or {}
    items = {f['id']: f for f in view.get('items', [])}
    found = items.get('detections', {})
    return {
        'state': found.get('state', 'unknown'),
        'wanted': bool(found.get('wanted')),
        'camera': items.get('camera', {}).get('state') == 'active',
        'message': view.get('job', {}).get('message', ''),
    }


def set_detections(on: bool) -> str:
    """Turn detections on or off; return what went wrong, '' when the change started."""
    reply = home_page('/api/feature', {'feature': 'detections', 'on': on})
    if reply is None:
        return 'The home page does not answer.'
    return '' if reply.get('ok') else str(reply.get('message') or 'Could not change detections.')


class Handler(webui.AppHandler):
    max_body = MAX_MODEL_BYTES
    node: CarFollowNode

    def do_GET(self) -> None:
        if self.serve_asset():
            return
        if self.path == '/':
            self.page(BASE / 'carfollow.html')
        elif self.path.startswith('/frame'):
            with _lock:
                data = _preview
            if data:
                self.send(200, data, 'image/jpeg', cache='no-store')
            else:
                self.send_error(503)
        elif self.path == '/state':
            with _lock:
                body = json.dumps({**_state, 'params': _params, 'marks': list(_marks)})
            self.send(200, body.encode(), 'application/json')
        elif self.path == '/detections':
            self.send_json(detection_feature())
        elif self.path == '/models':
            self.send_json(MODELS.listed())
        elif not LOG.get(self):
            self.send_error(404)

    def _answer(self, wrong: str, code: int = 409) -> None:
        self.send_json({'ok': not wrong, 'message': wrong}, 200 if not wrong else code)

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        url = urlparse(self.path)
        if self.path == '/params':
            TUNING.update(self.read_json())
        elif LOG.post(self):
            return
        elif self.path == '/save':
            TUNING.save()
        elif self.path == '/load':
            TUNING.load()
        elif self.path == '/detections':
            self._answer(set_detections(self.read_json().get('on') is True))
            return
        elif self.path == '/models/use':
            self._answer(MODELS.use(str(self.read_json().get('file')), self.node))
            return
        elif self.path == '/models/delete':
            self._answer(MODELS.delete(str(self.read_json().get('file'))))
            return
        elif url.path == '/models/upload':
            query = parse_qs(url.query)
            name = query.get('name', [''])[0]
            code, wrong = MODELS.add(name, self.body, 'replace' in query)
            self._answer(wrong, code)
            return
        else:
            self.send_error(404)
            return
        self.send(200, b'ok', 'text/plain')


def main() -> None:
    TUNING.load()
    rclpy.init()
    Handler.node = CarFollowNode()
    print(f'Car follow dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(Handler.node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
