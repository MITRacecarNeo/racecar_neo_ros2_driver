"""Tests for behaviors.py: what the lab dashboards' own tests do not cover."""

import ast
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors, frames


def test_it_needs_only_numpy_and_opencv():
    # The student library can hold a copy: no ROS and nothing of the driver.
    tree = ast.parse(Path(behaviors.__file__).read_text())
    names = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    names |= {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
    top = {name.split('.')[0] for name in names} - set(sys.stdlib_module_names)
    assert top == {'numpy', 'cv2'}


@pytest.mark.parametrize('yaw', [0.0, 1.0, 3.141592653589793, 3.05, -3.1])
def test_a_scan_reads_lab_angles_as_the_rest_of_the_driver(yaw):
    scan = behaviors.Scan([1.0] * 1080, -3.14159, 0.0058, 0.05, 12.0, yaw)
    for deg in range(-180, 181, 7):
        raw = frames.raw_rad(deg, yaw)
        assert scan.index_at(deg) == round((raw + 3.14159) / 0.0058) % 1080


class TestTargetFollower:
    P = {
        'angle_kp': 1.0,
        'angle_kd': 0.0,
        'speed': 0.5,
        'speed_kp': 0.0,
        'safety_area': 0.1,
        'stop_distance': 0.0,
        'target_hold': 0.7,
    }

    @staticmethod
    def target(x=480, side=48):
        return {'cx': x, 'cy': 240, 'w': side, 'h': side, 'label': '7'}

    @pytest.mark.parametrize('rate', [15, 30, 50])
    def test_the_throttle_rises_alike_at_every_loop_rate(self, rate):
        f = behaviors.TargetFollower()
        f.see(self.target(), (640, 480), self.P, 0.0)
        for _ in range(rate):  # one second
            f.drive('following', self.P, 1 / rate)
        assert f.speed == pytest.approx(0.5 * (1 - 0.8**15))

    def test_seen_held_and_gone(self):
        f = behaviors.TargetFollower()
        assert f.situation(self.P, 0.0) == 'no_target'
        f.see(self.target(), (640, 480), self.P, 1.0)
        assert f.situation(self.P, 1.1) == 'following' and f.steer == 0.5
        f.see(None, (640, 480), self.P, 1.2)
        assert f.situation(self.P, 1.6) == 'holding' and f.steer == 0.5
        assert f.situation(self.P, 1.8) == 'no_target'
        f.drive('no_target', self.P)
        assert (f.steer, f.speed) == (0.0, 0.0)

    def test_big_enough_is_the_stop(self):
        f = behaviors.TargetFollower()
        f.see(self.target(side=200), (640, 480), self.P, 1.0)
        assert f.situation(self.P, 1.0) == 'at_stop_size'
        f.speed = 0.5
        f.drive('at_stop_size', self.P)
        assert f.speed == 0.0


def test_a_line_is_found_in_every_picture_size():
    p = {'h_low': 95, 'h_high': 125, 's_low': 100, 's_high': 255, 'v_low': 100, 'v_high': 255,
         'speed': 0.2, 'speed_kp': 0, 'angle_kp': 1, 'angle_kd': 0, 'crop_top': 0.6,
         'crop_bottom': 1.0, 'min_area': 30, 'process_width': 320}  # fmt: skip
    behaviors.clean_line(p)
    for w, h in ((640, 480), (1280, 720), (320, 240)):
        img = np.full((h, w, 3), 110, np.uint8)
        cv2.rectangle(img, (int(0.72 * w), h // 2), (int(0.78 * w), h), (255, 80, 0), -1)
        assert behaviors.see_line(img, p).error == pytest.approx(0.5, abs=0.02)


# -- the LED strip --


def leds(pattern, seconds, color='#ff8000', hz=1.0):
    frame = behaviors.led_frame(pattern, color, hz, seconds)
    assert len(frame) == behaviors.LEDS * 3
    return [tuple(frame[i:][:3]) for i in range(0, len(frame), 3)]


def test_led_patterns():
    on, off = (255, 128, 0), (0, 0, 0)
    assert set(leds('solid', 7.3)) == {on}
    assert set(leds('blink', 0.2)) == {on} and set(leds('blink', 0.7)) == {off}
    assert set(leds('blink', 0.2, hz=3.0)) == {off}
    assert set(leds('breathe', 0)) == {off} and set(leds('breathe', 0.5)) == {on}
    chase = leds('chase', 0.5)
    assert chase[42] == on and off in chase and chase.index(max(chase)) == 42
    assert len(set(leds('rainbow', 0))) > 60
    assert leds('rainbow', 0) != leds('rainbow', 0.25) and leds('rainbow', 0) == leds('rainbow', 1)
