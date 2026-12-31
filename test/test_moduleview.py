"""The display of the Modules page: what a state looks for, drawn on sensor data."""

import math
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver.module_program import ModuleError
from racecar_neo_ros2_driver.module_runner import CAMERA, DETECTIONS, LIDAR
from sensor_msgs.msg import LaserScan
from test_module_code import steps, World
from test_module_program import state, when

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import moduleview  # noqa: E402, I100
import viewkit  # noqa: E402

BLUE = {'h_low': 95, 'h_high': 125, 's_low': 100, 'v_low': 80}
SCENE = World(lambda t: {'line': 400, 'side': 80, 'marker': 200}).picture()
LINE = state('a', 'line_follow', when('marker', 'b', target_marker='7'), settings=BLUE)


def view(kind, given):
    return moduleview.View(kind, moduleview.draft_state(given), 0.25)


def colors(img):
    return {tuple(int(v) for v in c) for c in img.reshape(-1, 3)}


def scan(meters=2.0):
    msg = LaserScan(angle_min=-math.pi, angle_increment=math.tau / 360, range_max=12.0)
    msg.range_min, msg.ranges = 0.05, [meters] * 360
    return msg


class TestNeeds:
    def test_only_what_is_shown_is_read(self):
        assert view('camera', LINE).needs == {CAMERA}
        assert view('camera', state('a', 'car_follow')).needs == {CAMERA, DETECTIONS}
        assert view('camera', state('a', 'stop', when('object', 'b'))).needs == {
            CAMERA,
            DETECTIONS,
        }
        assert view('mask', state('a', 'car_follow')).needs == {CAMERA}
        assert view('lidar', LINE).needs == {LIDAR}
        assert view('steps', LINE).needs == set()

    def test_reason_for_an_empty_view(self):
        assert view('mask', LINE).empty == '' and view('camera', state('a', 'stop')).empty == ''
        assert view('mask', state('a', 'wall_follow')).empty == 'This state has no line color.'
        assert view('steps', LINE).empty == 'This state has no steps.'
        assert view('steps', state('a', 'instruction_follow')).empty == ''

    def test_damaged_state(self):
        for bad in (
            None,
            {'id': 'a', 'module': 'nope'},
            {'id': 'a', 'module': 'stop'} | {'transitions': 3},
        ):
            with pytest.raises(ModuleError):
                moduleview.draft_state(bad)

    def test_a_lost_target_of_its_own_is_looked_for(self):
        row = when('lost', 'b', what='marker', of={'target_marker': '3'})
        found = view('camera', state('a', 'wall_follow', row)).looks
        assert [(what, s['target_marker'], own) for what, s, own in found] == [
            ('marker', '3', False)
        ]


class TestCamera:
    def test_line_crop_area_and_the_marker_of_a_transition(self):
        img = view('camera', LINE).draw(SCENE, None)
        assert img.shape == (360, 480, 3)
        assert {viewkit.GOLD, viewkit.GRAY, viewkit.RED, viewkit.ORANGE} <= colors(img)

    def test_plain_picture_for_a_state_that_looks_for_nothing(self):
        img = view('camera', state('a', 'stop')).draw(SCENE, None)
        assert not {viewkit.GOLD, viewkit.RED, viewkit.ORANGE} & colors(img)

    def test_objects_with_and_without_detections(self):
        given = view('camera', state('a', 'car_follow'))
        box = {'cx': 300, 'cy': 200, 'w': 80, 'h': 60, 'score': 0.9, 'label': 'car'}
        assert viewkit.ORANGE in colors(given.draw(SCENE, [box]))
        assert viewkit.ORANGE not in colors(given.draw(SCENE, None))
        assert viewkit.GOLD in colors(given.draw(SCENE, None))  # the note

    def test_mask_follows_the_color(self):
        def white(settings):
            img = view('mask', state('a', 'line_follow', settings=settings)).draw(SCENE, None)
            return int((img == 255).all(axis=2).sum())

        assert white(BLUE) > 3000 and white({**BLUE, 'h_low': 124}) == 0

    def test_a_picture_is_drawn_once(self, monkeypatch):
        given, drawn = view('camera', LINE), []
        draw = given.draw
        monkeypatch.setattr(given, 'draw', lambda *a: drawn.append(1) or draw(*a))
        first = given.jpeg(1.0, SCENE, None)
        assert given.jpeg(1.0, SCENE, None) is first and len(drawn) == 1
        given.jpeg(2.0, SCENE, None)
        assert len(drawn) == 2
        assert cv2.imdecode(np.frombuffer(first, np.uint8), cv2.IMREAD_COLOR).shape[1] == 480


class TestLidarAndSteps:
    def test_wall_follow_shows_its_measurement(self):
        out = view('lidar', state('a', 'wall_follow')).lidar(scan(), math.pi)
        assert out['overlay']['mode'] == 'dynamic' and len(out['scan']) == 120
        static = state('a', 'wall_follow', settings={'mode': 0})
        assert view('lidar', static).lidar(scan(), math.pi)['overlay']['left'] == 2

    def test_distances_of_the_transitions(self):
        rows = (when('path_clear', 'b', distance=1.5), when('time', 'b'), when('safety_stop', 'b'))
        out = view('lidar', state('a', 'stop', *rows)).lidar(scan(), 0.0)
        assert out['watched'] == [1.5, 0.8] and out['overlay'] == {}
        assert out['front'] == pytest.approx(0.049, abs=0.001)  # from the lidar to the bumper

    def test_steps(self):
        given = state('a', 'instruction_follow', settings=steps((1, 0.5, 0), (2, 0.5, 1)))
        assert [s.time for s in view('steps', given).steps()] == [1, 2]
        assert view('steps', state('a', 'instruction_follow')).steps() == []


def test_the_key_changes_with_the_settings():
    a, b = moduleview.draft_state(LINE), moduleview.draft_state({**LINE, 'speed': 50})
    assert moduleview.key_of('camera', a, 0.25) == moduleview.key_of('camera', dict(a), 0.25)
    assert len({moduleview.key_of(k, s, 0.25) for k in ('camera', 'mask') for s in (a, b)}) == 4
