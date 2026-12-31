"""Tests for captures.py and picture_sets.py: pictures from a program, two programs at once."""

import errno
import math
import multiprocessing
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import captures, picture_sets


def scan(ranges):
    return SimpleNamespace(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=math.tau / len(ranges),
        range_min=0.05,
        range_max=12.0,
    )


def test_ahead_is_up_and_left_is_left():
    ranges = [math.inf] * 360
    ranges[180] = 3.0  # angle 0: ahead
    ranges[270] = 2.0  # 90 deg counterclockwise: to the left
    white = np.argwhere((captures.lidar_picture(scan(ranges), (0, 0, 0)) == 255).all(axis=2))
    middles = {(320 - 3 * 64, 320), (320, 320 - 2 * 64)}
    assert {tuple(p) for p in white} >= middles
    assert all(min(math.dist(p, m) for m in middles) <= 3 for p in white)


def test_the_mount_turns_and_moves_the_scan():
    ranges = [math.inf] * 360
    ranges[180] = 2.0
    out = captures.lidar_picture(scan(ranges), (0.5, 0.0, math.pi / 2))
    assert (out[320 - 32, 320 - 128] == 255).all()


@pytest.mark.parametrize('bad', [math.nan, math.inf, 0.0, 20.0, 11.0])
def test_a_ray_without_a_place_in_the_picture_is_left_out(bad):
    assert not (captures.lidar_picture(scan([bad] * 360), (0, 0, 0)) == 255).all(axis=2).any()


def test_depth_becomes_a_color_picture():
    data = np.full((4, 6), 1000, np.uint16)
    msg = SimpleNamespace(encoding='16UC1', height=4, width=6, step=12, data=data.tobytes())
    out = cv2.imdecode(np.frombuffer(captures.depth_jpeg(msg), np.uint8), cv2.IMREAD_COLOR)
    assert out.shape == (4, 6, 3)
    msg.encoding = 'rgb8'
    with pytest.raises(ValueError):
        captures.depth_jpeg(msg)


@pytest.mark.parametrize(
    ('program', 'name'),
    [
        ('Loop 1', 'Loop 1'),
        ('', 'Modules'),
        ('  _odd: name!  ', 'odd name'),
        ('\u00fc\u00fc', 'Modules'),
        ('images', 'images pictures'),
        ('x' * 80, 'x' * 40),
    ],
)
def test_the_dataset_of_a_program(program, name):
    assert picture_sets.program_set(program) == name
    assert picture_sets.VALID_NAME.fullmatch(name)


def test_every_run_adds_to_the_dataset(tmp_path):
    saves = captures.Captures(lambda: tmp_path)
    for program in ('Loop', 'loop'):
        saves.start(program)
        saves.add(lambda: b'picture')
        saves.finish()
    assert picture_sets.names(tmp_path) == ['', 'Loop']
    assert picture_sets.numbers(tmp_path / 'Loop' / 'unlabeled', 'u') == [1, 2]
    assert saves.count == 1 and not saves.problem


def test_a_failed_picture_is_a_problem_and_the_next_one_is_saved(tmp_path, monkeypatch):
    saves = captures.Captures(lambda: tmp_path)
    saves.start('Loop')

    def full():
        raise OSError(errno.ENOSPC, 'No space left on device')

    saves.add(full)
    saves.finish()
    assert saves.problem == 'Image not saved. No space left on device.'
    saves.add(lambda: b'picture')
    saves.finish()
    assert saves.count == 1
    monkeypatch.setattr(captures, 'MIN_FREE_BYTES', math.inf)
    saves.add(lambda: b'picture')
    saves.finish()
    assert saves.problem == 'Image not saved. The storage is full.' and saves.count == 1


def _add(where, name, count):
    lock = picture_sets.SetLock(lambda: where)
    for _ in range(count):
        with lock:
            picture_sets.add(where, where / name, b'picture')


def test_two_programs_never_use_a_number_twice(tmp_path):
    context = multiprocessing.get_context('fork')
    both = [context.Process(target=_add, args=(tmp_path, n, 40)) for n in ('a', 'b')]
    for p in both:
        p.start()
    for p in both:
        p.join(30)
    found = [picture_sets.numbers(tmp_path / n / 'unlabeled', 'u') for n in ('a', 'b')]
    assert sorted(found[0] + found[1]) == list(range(1, 81))
