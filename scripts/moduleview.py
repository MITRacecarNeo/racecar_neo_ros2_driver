"""
The display of the Modules page: a state's camera picture, mask, lidar scan or steps.

A View searches the newest sensor message with the state's own settings, and
for whatever its transitions look for. It works without a run, so settings can
be tried while a program is edited.
"""

from __future__ import annotations

import hashlib
import json
import threading
from typing import Any

import numpy as np
from racecar_neo_ros2_driver import behaviors, frames, imaging, module_program, step_program
from racecar_neo_ros2_driver.lidar_path import FRONT_X, HALF_CLEAR
from racecar_neo_ros2_driver.module_runner import CAMERA, DETECTIONS, FIXED, LIDAR
import viewkit

WIDTH, QUALITY = 480, 80
VIEWS = ('camera', 'mask', 'lidar', 'steps')
LASER_X = 0.2383  # the lidar's place in base_link (config/frames.yaml)
GAINS = {'speed': 0, 'angle_kp': 0, 'angle_kd': 0, 'speed_kp': 0, 'max_detections': 100}


def draft_state(given: Any) -> dict[str, Any]:
    """Return one state of an unfinished program, its settings complete; ModuleError if damaged."""
    if not isinstance(given, dict):
        raise module_program.ModuleError(module_program.DAMAGED)
    rows = given.get('transitions', [])
    if isinstance(rows, list):
        rows = [{**t, 'to': None} if isinstance(t, dict) else t for t in rows]
    program = {
        'format': module_program.FORMAT,
        'version': module_program.VERSION,
        'states': [{**given, 'transitions': rows}],
    }
    return module_program.checked(program, draft=True)['states'][0]


def looks(state: dict[str, Any]) -> list[tuple[str, dict[str, Any], bool]]:
    """Return what a state looks for: (line, marker or object; settings; its own target)."""
    found = []
    own = module_program.FOLLOWS.get(state['module'])
    if own:
        found.append((own, state['settings'], True))
    for t in state['transitions']:
        s = t['settings']
        if t['when'] in module_program.FINDERS:
            found.append((t['when'], s, False))
        elif t['when'] == 'lost' and 'of' in s:
            found.append((s['what'], s['of'], False))
    return found


class View:
    def __init__(self, kind: str, state: dict[str, Any], max_speed: float) -> None:
        self.kind = kind
        self.state = state
        self.max_speed = max_speed
        self.asked_at = 0.0
        self.looks = looks(state)
        self._lock = threading.Lock()
        self._drawn: tuple[Any, bytes] = (None, b'')

    @property
    def needs(self) -> set[str]:
        """Return the sensors to read for it."""
        if self.kind == 'camera':
            objects = any(what == 'object' for what, _, _ in self.looks)
            return {CAMERA, DETECTIONS} if objects else {CAMERA}
        return {'mask': {CAMERA}, 'lidar': {LIDAR}}.get(self.kind, set())

    @property
    def empty(self) -> str:
        """Return why there is nothing to show, '' when there is."""
        if self.kind == 'mask' and not any(what == 'line' for what, _, _ in self.looks):
            return 'This state has no line color.'
        if self.kind == 'steps' and self.state['module'] != 'instruction_follow':
            return 'This state has no steps.'
        return ''

    def steps(self) -> list[step_program.Step]:
        program = self.state['settings'].get('program')
        return step_program.queue(program) if self.kind == 'steps' and program else []

    # -- camera --

    def jpeg(self, stamp: float, frame: np.ndarray, objects: list[dict[str, Any]] | None) -> bytes:
        """Return the picture taken at `stamp`; objects: None without detection data."""
        with self._lock:
            if self._drawn[0] != stamp:
                self._drawn = (stamp, imaging.jpeg(self.draw(frame, objects), QUALITY))
            return self._drawn[1]

    def draw(self, frame: np.ndarray, objects: list[dict[str, Any]] | None) -> np.ndarray:
        if self.kind == 'mask':
            settings = next(s for what, s, _ in self.looks if what == 'line')
            return viewkit.mask_picture(self._line(frame, settings), WIDTH)
        img = imaging.fit_width(frame, WIDTH)
        scale = WIDTH / frame.shape[1]
        for what, settings, own in self.looks:
            p = GAINS | FIXED | settings
            if what == 'line':
                sight = self._line(frame, settings)
                viewkit.draw_line(img, WIDTH / sight.mask.shape[1], sight)
                continue
            if what == 'marker':
                found = behaviors.find_markers(frame, p['marker_type'])
                target = behaviors.pick_marker(found, p)
                viewkit.draw_markers(img, scale, found, target, sizes=True)
            elif objects is not None:
                found, target = behaviors.pick_object(objects, p)
                viewkit.draw_objects(img, scale, found, target, sizes=True)
            else:
                viewkit.draw_label(img, 0, 0, 'No detection data', viewkit.GOLD)
                continue
            if own:
                viewkit.draw_stop_size(img, scale, target, p['safety_area'])
        return img

    @staticmethod
    def _line(frame: np.ndarray, settings: dict[str, Any]) -> behaviors.LineSight:
        p = GAINS | FIXED | settings
        behaviors.clean_line(p)
        return behaviors.see_line(frame, p)

    # -- lidar --

    def lidar(self, msg: Any, yaw: float) -> dict[str, Any]:
        """Return the scan, what Wall Follow measures in it, and the distances watched ahead."""
        overlay: dict[str, Any] = {}
        if self.state['module'] == 'wall_follow':
            p = FIXED | self.state['settings'] | {'speed': 0.0}
            behaviors.clean_wall(p)
            follower = behaviors.WallFollower()
            follower.look(behaviors.Scan.of(msg, yaw), p, None)
            overlay = follower.overlay
        watched = [
            t['settings']['distance']
            for t in self.state['transitions']
            if t['when'] in ('path_clear', 'safety_stop')
        ]
        return {
            'scan': frames.student_scan(msg, yaw),
            'overlay': overlay,
            'watched': watched,
            'half': HALF_CLEAR,
            'front': FRONT_X - LASER_X,
        }


def key_of(kind: str, state: dict[str, Any], max_speed: float) -> str:
    """Return a short name for a view, the same for the same settings."""
    text = json.dumps([kind, state, max_speed], sort_keys=True)
    return hashlib.sha256(text.encode()).hexdigest()[:16]
