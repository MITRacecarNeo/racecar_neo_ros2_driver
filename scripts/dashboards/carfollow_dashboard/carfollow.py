#!/usr/bin/env python3
"""
RACECAR Neo car-follow service: chase a detected object, as a web dashboard.

Detections come from edgetpu_node (/edgetpu/inference), which runs the chosen
model on the Coral. Per detection message:

  score threshold -> class -> the best max_detections -> largest box = target

The controller and the stops are in scripts/followkit.py.

The Detections button asks the 8080 home page, which turns the feature on or
off for the whole car by restarting teleop.

The page also lists the detection models, loads one into edgetpu_node, and
takes uploads. The choice is kept in the car profile (params/edgetpu.yaml).

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper. The shipped yaml
has speed at 0.0, so the car cannot drive until the slider is raised.
"""

import os
from pathlib import Path
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

import cv2
from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
from racecar_neo_ros2_driver import apps, car_profile, detection_model
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from vision_msgs.msg import Detection2DArray

PORT = apps.port('carfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import followkit  # noqa: E402, I100
from followkit import GRAY, ORANGE  # noqa: E402
import labkit  # noqa: E402
import webui  # noqa: E402

CONFIG_DIR = BASE.parents[2] / 'config'
MODEL_STALE_SEC = 3.0  # edgetpu_node reports its model once a second
LOAD_TIMEOUT_SEC = 20.0
MAX_MODEL_BYTES = 40 * 1024 * 1024
DETECTOR = 'edgetpu_node'
DIAGNOSTIC = 'EdgeTPU Inference'
PARAMS_HEADER = '# Detection model chosen on the Car Follow page.\n'

TEXT_KEYS = ('target_class',)
INT_KEYS = ('max_detections',)
TUNE_KEYS = ('score_threshold', 'max_detections', *followkit.CONTROL_KEYS)

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict[str, Any] = {**followkit.first_state('detections_off'), 'model': None}


def _clean(p: dict[str, Any]) -> None:
    """Clamp every tunable into its range. Caller holds _lock."""
    followkit.clean_control(p, 0.01)
    p['score_threshold'] = max(0.0, min(1.0, float(p['score_threshold'])))
    p['max_detections'] = max(1, int(p['max_detections']))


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
LOG = labkit.RunLog('carfollow', followkit.LOG_HEADER, _marks)


# -- the target --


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


def draw_overlay(
    img: np.ndarray,
    scale: float,
    kept: list[dict[str, Any]],
    target: dict[str, Any] | None,
    stop_size: float,
) -> None:
    """Draw the boxes, and the target's box at the stop size around its center."""
    for d in sorted(kept, key=lambda d: d is target):
        color = ORANGE if d is target else GRAY
        x0, y0 = int((d['cx'] - d['w'] / 2) * scale), int((d['cy'] - d['h'] / 2) * scale)
        x1, y1 = int((d['cx'] + d['w'] / 2) * scale), int((d['cy'] + d['h'] / 2) * scale)
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 3 if d is target else 1)
        text = f'{d["label"]} {d["score"]:.2f}'
        followkit.draw_label(img, x0, y0, text, color)
    followkit.draw_stop_size(img, scale, target, stop_size)


class CarFollowNode(followkit.FollowNode):
    def __init__(self) -> None:
        super().__init__('carfollow', TUNING, LOG, _state, _lock)
        with _lock:
            found = _params['detections_topic']
        self.create_subscription(Detection2DArray, found, self._det_cb, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._diag_cb, 10)
        self.detector = AsyncParameterClient(self, DETECTOR)

    def pick(
        self, found: list[dict[str, Any]], p: dict[str, Any]
    ) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
        return pick_target(found, p)

    def overlay(self, img: np.ndarray, scale: float, p: dict[str, Any]) -> None:
        draw_overlay(img, scale, self._kept, self._target, p['safety_area'])

    def more_state(self) -> dict[str, Any]:
        return {'model': MODELS.running()}

    def _diag_cb(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            if status.name == DIAGNOSTIC:
                values = {kv.key: kv.value for kv in status.values}
                with _lock:
                    MODELS.reported(values.get('model', ''), values.get('avg_inference_ms', ''))

    def _det_cb(self, msg: Detection2DArray) -> None:
        self.detected(detections(msg), time.monotonic())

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


class Handler(followkit.FollowHandler):
    max_body = MAX_MODEL_BYTES
    node: CarFollowNode
    html = BASE / 'carfollow.html'
    tuning, log, state, marks, lock = TUNING, LOG, _state, _marks, _lock
    switch = 'detections'

    def do_GET(self) -> None:
        if self.path == '/models':
            self.send_json(MODELS.listed())
        elif not self.get_shared():
            self.send_error(404)

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        url = urlparse(self.path)
        if self.path == '/models/use':
            self.answer(MODELS.use(str(self.read_json().get('file')), self.node))
        elif self.path == '/models/delete':
            self.answer(MODELS.delete(str(self.read_json().get('file'))))
        elif url.path == '/models/upload':
            query = parse_qs(url.query)
            name = query.get('name', [''])[0]
            code, wrong = MODELS.add(name, self.body, 'replace' in query)
            self.answer(wrong, code)
        elif not self.post_shared():
            self.send_error(404)


def main() -> None:
    TUNING.load()
    rclpy.init()
    Handler.node = CarFollowNode()
    print(f'Car follow dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(Handler.node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
