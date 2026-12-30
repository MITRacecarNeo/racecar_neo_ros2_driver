"""Tests for module_runner.py: every transition around its limit, and whole programs."""

import math

import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors, module_program as mp
from racecar_neo_ros2_driver.module_runner import ModuleRunner
from racecar_neo_ros2_driver.step_runner import DONE, IDLE, PAUSED, RUNNING, STOPPED, WAITING
from test_module_program import program, state, when

DT = 1 / 30
BLUE = {'h_low': 95, 'h_high': 125, 's_low': 100, 'v_low': 100}
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)


def floor():
    return np.full((480, 640, 3), 190, np.uint8)


def line(x=480):
    img = floor()
    cv2.rectangle(img, (x - 20, 300), (x + 20, 480), (255, 80, 0), -1)
    return img


def marker(number=7, side=100, x=320):
    img = floor()
    draw = getattr(cv2.aruco, 'drawMarker', None) or cv2.aruco.generateImageMarker
    card = cv2.cvtColor(draw(DICTIONARY, number, side), cv2.COLOR_GRAY2BGR)
    for half, content in ((side // 2 + 20, 255), (side // 2, card)):
        rows, columns = (slice(c - half, c + half) for c in (240, x))
        img[rows, columns] = content
    return img


def box(side=100, label='car', score=0.9, x=320):
    return [{'cx': x, 'cy': 240, 'w': side, 'h': side, 'label': label, 'score': score}]


def scan(ranges=3.0):
    return behaviors.Scan([ranges] * 360, -math.pi, math.tau / 360, 0.05, 12.0, math.pi)


class Car:
    """Feeds a runner at 30 Hz with whatever the test sets."""

    def __init__(self, *states, armed=True, **more):
        self.runner = ModuleRunner()
        self.t = 100.0
        self.frame, self.found = floor(), []
        self.ahead = self.behind = None
        self.speed, self.yaw = 0.0, 0.0
        self.silent, self.armed = set(), armed
        self.sense()
        self.program = mp.checked(program(*states, **more))
        self.runner.play(self.program)

    def sense(self):
        r = self.runner
        if 'camera' not in self.silent:
            r.picture(self.frame, self.t)
        if 'lidar' not in self.silent:
            r.scan(scan(), self.ahead, self.behind, self.t)
        if 'detections' not in self.silent:
            r.objects(self.found, self.t)
        if 'odometry' not in self.silent:
            r.odometry(self.speed, self.yaw, self.t)

    def run(self, seconds=DT, problem=''):
        for _ in range(max(1, round(seconds / DT))):
            self.t += DT
            self.sense()
            self.command = self.runner.tick(self.t, self.armed, problem)
        return self.command

    @property
    def now(self):
        return self.runner.active.state['id']


def pair(kind, module='stop', settings=None, **watch):
    """Return a program of a state with one transition, then a Stop."""
    return state('a', module, when(kind, **watch), settings=settings or {}), state('b')


class TestTransitions:
    def test_time(self):
        car = Car(*pair('time', seconds=1))
        car.run(0.9)
        assert car.now == 'a'
        car.run(0.2)
        assert car.now == 'b'

    def test_distance_forward_or_back(self):
        for speed in (0.5, -0.5):
            car = Car(*pair('distance', meters=1))
            car.speed = speed
            car.run(1.9)
            assert car.now == 'a'
            car.run(0.2)
            assert car.now == 'b'

    @pytest.mark.parametrize(
        ('direction', 'rate', 'fires'),
        [
            ('left', 1, True),
            ('left', -1, False),
            ('right', -1, True),
            ('right', 1, False),
            ('either', 1, True),
            ('either', -1, True),
        ],
    )
    def test_turn(self, direction, rate, fires):
        car = Car(*pair('turn', degrees=200, direction=direction))
        car.yaw = 3.0  # the heading wraps on the way
        for _ in range(60):  # 2 s at 1.7 rad/s: 195 degrees
            car.yaw = math.remainder(car.yaw + rate * 1.7 * DT, math.tau)
            car.run()
        assert car.now == 'a'
        for _ in range(4):
            car.yaw = math.remainder(car.yaw + rate * 1.7 * DT, math.tau)
            car.run()
        assert car.now == ('b' if fires else 'a')

    def test_marker_by_id_and_size(self):
        car = Car(*pair('marker', target_marker='7', size=90))
        for frame in (floor(), marker(8, 140), marker(7, 80)):
            car.frame = frame
            car.run(0.3)
            assert car.now == 'a'
        car.frame = marker(7, 100)
        car.run(0.2)
        assert car.now == 'b'

    def test_any_marker_of_the_type(self):
        car = Car(*pair('marker', marker_type='6x6', size=0))
        car.frame = marker(3)
        car.run(0.3)
        assert car.now == 'a'
        car = Car(*pair('marker', size=0))
        car.frame = marker(3)
        car.run(0.2)
        assert car.now == 'b'

    def test_object_by_class_size_and_score(self):
        car = Car(*pair('object', target_class='car', size=90, score_threshold=0.6))
        for found in ([], box(80), box(200, 'person'), box(200, score=0.5)):
            car.found = found
            car.run(0.2)
            assert car.now == 'a'
        car.found = box(95)
        car.run(0.1)
        assert car.now == 'b'

    def test_line_found(self):
        car = Car(*pair('line', **BLUE))
        car.run(0.5)
        assert car.now == 'a'
        car.frame = line()
        car.run(0.2)
        assert car.now == 'b'

    @pytest.mark.parametrize(
        ('module', 'settings', 'there'),
        [
            ('line_follow', BLUE, {'frame': line()}),
            ('marker_follow', {}, {'frame': marker()}),
            ('car_follow', {}, {'found': box()}),
        ],
    )
    def test_loss_counts_from_the_last_sight(self, module, settings, there):
        car = Car(*pair('lost', module, settings, seconds=0.5))
        vars(car).update(there)
        car.run(2)
        assert car.now == 'a'
        car.frame, car.found = floor(), []
        car.run(0.4)
        assert car.now == 'a'
        car.run(0.25)
        assert car.now == 'b'

    def test_loss_counts_from_the_start_when_never_seen(self):
        car = Car(*pair('lost', what='marker', seconds=0.5))
        car.run(0.4)
        assert car.now == 'a'
        car.run(0.2)
        assert car.now == 'b'

    def test_loss_without_a_wait_needs_one_look(self):
        car = Car(*pair('lost', 'marker_follow', seconds=0))
        car.frame = marker()
        car.run(1)
        assert car.now == 'a'
        car.frame = floor()
        car.run(0.2)
        assert car.now == 'b'

    def test_safety_stop(self):
        car = Car(*pair('safety_stop', distance=0.8))
        car.ahead = 0.81
        car.run(0.5)
        assert car.now == 'a'
        car.ahead = 0.79
        car.run()
        assert car.now == 'b'

    def test_path_clear_for_a_time(self):
        car = Car(*pair('path_clear', distance=1, seconds=0.5))
        car.ahead = 0.9
        car.run(1)
        car.ahead = None
        car.run(0.4)
        car.ahead = 0.9
        car.run()
        car.ahead = 1.1
        car.run(0.4)
        assert car.now == 'a'
        car.run(0.2)
        assert car.now == 'b'

    def test_button(self):
        car = Car(*pair('button', button='X'))
        car.runner.press('X')  # before the run
        car.run()
        car.runner.press('A')
        car.run()
        assert car.now == 'a'
        car.runner.press('X')
        car.run()
        assert car.now == 'b'

    def test_stuck_only_while_it_wants_to_drive(self):
        car = Car(*pair('stuck', seconds=0.5))
        car.run(2)
        assert car.now == 'a'  # Stop does not want to drive
        car = Car(*pair('stuck', 'wall_follow', seconds=0.5))
        car.speed = 0.3
        car.run(2)
        assert car.now == 'a'
        car.speed = 0.0
        car.run(0.4)
        assert car.now == 'a'
        car.run(0.2)
        assert car.now == 'b'

    def test_the_top_one_wins(self):
        rows = [when('time', 'b', seconds=0.49), when('button', 'c')]
        for order, goes in ((rows, 'b'), (rows[::-1], 'c')):
            car = Car(state('a', 'stop', *order), state('b'), state('c'))
            car.run(0.5)
            car.runner.press('A')
            car.run()  # both are true now
            assert car.now == goes and car.runner.switches[0].row == 0


class TestStates:
    def test_a_condition_already_true_fires_a_tick_later(self):
        car = Car(
            state('a', 'stop', when('safety_stop', 'b')),
            state('b', 'stop', when('safety_stop', 'c')),
            state('c'),
        )
        car.ahead = 0.3
        seen = []
        for _ in range(4):
            car.run()
            seen.append(car.now)
        assert seen[-1] == 'c' and seen.index('c') - seen.index('b') == 1

    def test_a_button_counts_for_one_state(self):
        car = Car(state('a', 'stop', when('button', 'b')), state('b', 'stop', when('button', 'a')))
        car.run()
        car.runner.press('A')
        car.run(0.5)
        assert car.now == 'b'

    def test_bouncing_is_reported(self):
        loop = [state('a', 'stop', when('marker', 'b')), state('b', 'stop', when('marker', 'a'))]
        car = Car(*loop)
        car.run(1)
        assert not car.runner.bouncing
        car.frame = marker()
        car.run(1)
        assert car.runner.bouncing and car.runner.state == RUNNING
        car.frame = floor()
        car.run(1.5)
        assert not car.runner.bouncing

    def test_the_last_command_stays_until_the_first_data(self):
        car = Car(
            state('a', 'marker_follow', when('time', seconds=1)),
            state('b', 'line_follow', **{'settings': BLUE}),
        )
        car.frame = marker(x=480)
        before = car.run(1 - DT)
        assert before[0] > 0 and before[1] == pytest.approx(0.5, abs=0.02)
        car.frame = floor()  # no line yet
        after = car.run(0.5)
        assert car.now == 'b' and after == pytest.approx(before, abs=0.02)
        car.frame = line(160)
        assert car.run(0.2)[1] == pytest.approx(-0.5, abs=0.02)

    def test_no_kick_from_the_damper_at_the_start(self):
        for module, settings in (
            ('wall_follow', {'mode': 0}),
            ('line_follow', {**BLUE, 'angle_kd': 9}),
        ):
            car = Car(state('a', module, settings=settings))
            car.frame = line(400)
            assert abs(car.run(0.1)[1]) < 0.3

    def test_speeds_scale(self):
        for top, share in ((0.4, 100), (0.4, 50), (1.0, 25)):
            car = Car(state('a', 'wall_follow', speed=share), max_speed=top)
            assert car.run(0.2)[0] == pytest.approx(top * share / 100)

    def test_end(self):
        car = Car(state('a', 'wall_follow', when('time', seconds=0.5)), state('b', 'end'))
        car.run(1)
        assert car.runner.state == DONE and car.command == (0.0, 0.0)

    def test_the_program_is_locked_during_a_run(self):
        car = Car(state('a', 'wall_follow'))
        car.program['states'][0]['speed'] = 0
        car.program['max_speed'] = 1.0
        assert car.run(0.2)[0] == 0.25


STEPS = {
    'steps': [
        {'block': 'steps.add', 'inputs': {'time': 1, 'speed': 1, 'angle': 0.5}},
        {'block': 'steps.add', 'inputs': {'time': 1, 'speed': -0.5, 'angle': 0}},
    ]
}


class TestInstructionFollow:
    def steps(self, *rows, **more):
        return state('a', 'instruction_follow', *rows, settings={'program': STEPS}, **more)

    def test_the_queue_then_finished(self):
        car = Car(self.steps(when('finished'), speed=50), state('b'), max_speed=0.4)
        assert car.run(0.9) == (pytest.approx(0.2), 0.5)
        assert car.run(0.9) == (pytest.approx(-0.1), 0)
        car.run(0.4)
        assert car.now == 'b'

    def test_another_transition_interrupts_it_and_it_starts_again(self):
        car = Car(self.steps(when('button')), state('b', 'stop', when('time', 'a', seconds=0.5)))
        car.run(1.5)
        car.runner.press('A')
        car.run()
        assert car.now == 'b'
        car.run(0.6)
        assert car.now == 'a' and car.command[0] == 0.25  # the first step

    def test_the_safety_stop_holds_the_queue(self):
        car = Car(self.steps(when('finished')), state('b'))
        car.run(0.5)
        car.ahead = 0.3
        assert car.run(5)[0] == 0 and car.now == 'a'
        car.ahead = None
        assert car.run(0.4)[0] == 0.25  # the rest of the first step
        assert car.run(0.4)[0] < 0

    def test_the_rear_counts_in_reverse(self):
        car = Car(self.steps(when('finished')), state('b'))
        car.behind = 0.2
        assert car.run(0.9)[0] == 0.25
        assert car.run(0.5)[0] == 0 and car.runner.blocked


class TestSafetyStop:
    def test_it_waits_and_goes_on(self):
        car = Car(state('a', 'wall_follow'))
        assert car.run(0.2)[0] == 0.25
        car.ahead = 0.49
        assert car.run()[0] == 0 and car.runner.blocked and car.runner.state == RUNNING
        car.ahead = 0.51
        assert car.run()[0] == 0.25 and not car.runner.blocked

    def test_the_switch_acts_first_at_a_longer_distance(self):
        car = Car(*pair('safety_stop', 'wall_follow', distance=0.8))
        car.run(0.2)
        car.ahead = 0.7
        car.run(0.1)
        assert car.now == 'b' and not car.runner.blocked

    def test_time_and_stuck_get_the_car_out(self):
        for kind in ('time', 'stuck'):
            car = Car(*pair(kind, 'wall_follow', seconds=1))
            car.ahead = 0.3
            car.run(0.9)
            assert car.now == 'a' and car.runner.blocked
            car.run(0.2)
            assert car.now == 'b'

    def test_off(self):
        car = Car(state('a', 'wall_follow'), stop_distance=0)
        car.ahead = 0.1
        assert car.run(0.2)[0] == 0.25

    def test_a_target_is_approached_again_from_a_stand(self):
        car = Car(state('a', 'marker_follow', settings={'speed_kp': 0}))
        car.frame = marker(side=60)
        full = car.run(2)[0]
        car.ahead = 0.3
        car.run(0.5)
        car.ahead = None
        assert 0 < car.run()[0] < full / 2


class TestRun:
    def test_waits_for_rb_and_play_goes_on_in_the_same_state(self):
        car = Car(*pair('time', 'wall_follow', seconds=1), armed=False)
        assert car.run(5)[0] == 0 and car.runner.state == WAITING
        car.armed = True
        car.run(0.6)
        car.armed = False
        assert car.run(5)[0] == 0
        assert (car.runner.state, car.runner.reason) == (PAUSED, 'released')
        car.armed = True
        assert car.run(1)[0] == 0 and car.runner.state == PAUSED  # RB alone does not go on
        car.runner.resume()
        car.run(0.3)
        assert car.now == 'a' and car.command[0] == 0.25  # the pause did not count
        car.run(0.3)
        assert car.now == 'b'

    def test_a_pause_is_no_loss_and_no_distance(self):
        car = Car(
            state('a', 'marker_follow', when('lost', seconds=0.5), when('distance', meters=1)),
            state('b'),
        )
        car.frame, car.speed = marker(), 0.5
        car.run(1)
        car.runner.pause()
        car.frame = floor()
        car.run(5)
        car.frame = marker()
        car.runner.resume()
        car.run(0.5)
        assert car.now == 'a'

    @pytest.mark.parametrize(
        ('sensor', 'module', 'more'),
        [
            ('camera', 'line_follow', {}),
            ('camera', 'marker_follow', {}),
            ('lidar', 'wall_follow', {'stop_distance': 0}),
            ('lidar', 'line_follow', {}),
            ('detections', 'car_follow', {}),
        ],
    )
    def test_a_silent_sensor_ends_the_run(self, sensor, module, more):
        car = Car(state('a', module), **more)
        car.frame, car.found = marker(), box()
        car.run(1)
        car.silent = {sensor}
        car.run(0.4)
        assert car.runner.state == RUNNING
        assert car.run(0.2) == (0.0, 0.0)
        assert (car.runner.state, car.runner.reason) == (STOPPED, f'no_{sensor}')
        car.silent = set()
        assert car.run(1) == (0.0, 0.0) and car.now == 'a'

    def test_a_sensor_no_state_needs_now_does_not(self):
        car = Car(state('a', 'wall_follow', when('time')), state('b', 'line_follow'))
        car.silent = {'camera', 'detections', 'odometry'}
        car.run(2)
        assert car.runner.state == RUNNING
        car.run(2)
        assert (car.now, car.runner.reason) == ('b', 'no_camera')

    def test_a_transition_needs_its_sensor(self):
        car = Car(*pair('distance', 'wall_follow'))
        car.silent = {'odometry'}
        car.run(1)
        assert car.runner.reason == 'no_odometry'
        assert car.runner.needed(car.program) == {'lidar', 'odometry'}

    def test_a_problem_ends_the_run(self):
        car = Car(state('a', 'wall_follow'))
        car.run(0.5)
        assert car.run(problem='other_driver') == (0.0, 0.0)
        assert car.runner.state == STOPPED

    def test_stop_and_restart(self):
        car = Car(*pair('time', 'wall_follow', seconds=0.5))
        car.run(1)
        car.runner.stop()
        assert car.run() == (0.0, 0.0) and (car.runner.state, car.now) == (STOPPED, 'b')
        car.runner.restart()
        assert car.runner.state == IDLE and car.runner.active is None
        car.runner.play(car.program)
        car.run(0.2)
        assert car.now == 'a' and car.runner.t < 0.3 and not car.runner.switches

    def test_every_needless_marker_search_is_shared(self, monkeypatch):
        calls = []
        real = behaviors.find_markers
        monkeypatch.setattr(behaviors, 'find_markers', lambda *a: calls.append(1) or real(*a))
        rows = [when('marker', target_marker='1'), when('marker', target_marker='2'), when('lost')]
        car = Car(state('a', 'marker_follow', *rows), state('b'))
        car.frame = marker()
        car.run(1)
        assert 10 <= len(calls) <= 16
