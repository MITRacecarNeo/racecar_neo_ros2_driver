"""
Playback, stops, driven path and program store of instructionfollow.py.

Runs without a ROS graph: Node.__init__ and the create_* factories are
stubbed, so the real node's __init__ still sets every field.
"""

import http.client
import json
import math
import threading
import time

from conftest import load_dashboard
import numpy as np
import pytest
from racecar_neo_ros2_driver import lidar_path
from racecar_neo_ros2_driver.odometry import OdomState
from racecar_neo_ros2_driver.pit_node import build_integrated_odom
from racecar_neo_ros2_driver.step_program import Step
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

f = load_dashboard('instructionfollow')
AHEAD, BACK = Step(1.0, 1.0, 0.5), Step(1.0, -1.0, 0.0)
TICK = 0.02


@pytest.fixture(autouse=True)
def params(monkeypatch, tmp_path):
    monkeypatch.setattr(f.TUNING, 'path', tmp_path / 'instructionfollow.yaml')
    monkeypatch.setattr(f.LOG, 'dir', tmp_path / 'logs')
    monkeypatch.setattr(f, 'programs_dir', lambda: tmp_path)
    f._params.clear()
    f._marks.clear()
    f.LOG.rows.clear()
    f.TUNING.load()
    yield f._params


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(f.Node, '__init__', lambda self, name: None)
    for name in ('create_publisher', 'create_subscription', 'create_timer'):
        monkeypatch.setattr(
            f.InstructionFollowNode, name, lambda self, *a, **k: None, raising=False
        )
    n = f.InstructionFollowNode()
    # Everything is live and the way is clear unless a test says otherwise.
    n._scan_at = n._odom_at = n._mux_at = n.page_at = 1e12
    n._armed = True
    return n


def run(node, seconds, now=100.0, speed=0.0):
    """Tick for some seconds, the car moving ahead at `speed`; return the time after them."""
    for _ in range(round(seconds / TICK)):
        now += TICK
        x, y, yaw = node._pose
        node._pose = (x + speed * TICK * math.cos(yaw), y + speed * TICK * math.sin(yaw), yaw)
        node._speed = speed
        node.last = node.step(now)
    return now


class TestSettings:
    def test_defaults(self, params):
        assert params == {'max_speed': 0.25, 'stop_distance': 0.0}

    def test_only_the_stop_distance_is_saved(self):
        f.TUNING.update({'stop_distance': 9, 'max_speed': 1})
        f.TUNING.save()
        f.TUNING.load()
        assert f._params == {'max_speed': 0.25, 'stop_distance': 5.0}


class TestPlay:
    def test_speed_is_scaled_and_the_wheels_turn_right(self, node):
        assert node.play([AHEAD], 0.25) == ''
        run(node, 0.1)
        assert node.last == (0.25, 0.5)

    def test_needs_steps_and_odometry(self, node):
        assert node.play([], 0.25) == 'Add a drive step to the program.'
        node._odom_at = None
        assert node.play([AHEAD], 0.25) == 'No odometry data.'
        assert node.runner.state == 'idle'

    def test_another_driver_has_the_car(self, node):
        node._refused = 'Web Teleop is driving.'
        assert node.play([AHEAD], 0.25) == 'Web Teleop is driving.'

    def test_a_released_rb_pauses_and_play_goes_on(self, node):
        node.play([AHEAD], 0.25)
        now = run(node, 0.4)
        node._armed = False
        now = run(node, 0.4, now)
        assert node.shown()['state'] == 'paused' and node.last == (0.0, 0.5)
        node._armed = True
        now = run(node, 0.4, now)
        assert node.shown()['state'] == 'paused'
        node.play([BACK], 0.9)  # goes on with its own steps
        run(node, 0.1, now)
        assert node.last == (0.25, 0.5)

    def test_an_old_mux_report_does_not_arm(self, node):
        node.play([AHEAD], 0.25)
        node._mux_at = 90.0
        run(node, 0.1)
        assert node.shown()['state'] == 'waiting' and node.last[0] == 0.0

    def test_the_mux_report(self, node):
        for source, armed in (('idle', False), ('autonomy', True), ('gamepad', False)):
            node._mux_cb(String(data=json.dumps({'source': source})))
            assert node._armed is armed


class TestStops:
    @pytest.mark.parametrize(
        ('change', 'reason'),
        [
            ({'_ahead': 0.4}, 'too_close'),
            ({'_scan_at': 90.0}, 'no_lidar'),
            ({'_odom_at': 90.0}, 'no_odometry'),
            ({'page_at': 90.0}, 'page_closed'),
            ({'_refused': 'Web Teleop is driving.'}, 'other_driver'),
        ],
    )
    def test_reasons(self, node, params, change, reason):
        params['stop_distance'] = 0.5
        node.play([AHEAD], 0.25)
        now = run(node, 0.1)
        vars(node).update(change)
        run(node, TICK, now)
        shown = node.shown()
        assert (shown['state'], shown['reason'], node.last) == ('stopped', reason, (0.0, 0.0))

    def test_only_the_side_it_drives_to_counts(self, node, params):
        params['stop_distance'] = 0.5
        node._behind = 0.1
        node.play([AHEAD, BACK], 0.25)
        now = run(node, 0.5)
        assert node.runner.state == 'running'
        run(node, 0.7, now)
        assert node.runner.reason == 'too_close'

    def test_zero_turns_the_lidar_stop_off(self, node, params):
        params['stop_distance'] = 0.0
        node._ahead, node._scan_at = 0.1, None
        node.play([AHEAD], 0.25)
        run(node, 0.1)
        assert node.runner.state == 'running'


class TestDrivenPath:
    def test_the_pose_comes_from_the_integrated_odometry(self, node, monkeypatch):
        topics = []
        monkeypatch.setattr(
            f.InstructionFollowNode,
            'create_subscription',
            lambda s, m, topic, *a: topics.append(topic),
        )
        f.InstructionFollowNode()
        assert '/odom/integrated' in topics and '/odom' not in topics

    def test_the_pose_as_pit_node_builds_it(self, node):
        state = OdomState(t=1.0, x=1.5, y=-0.5, theta=0.8, v=0.6, omega=0.1)
        node._odom_cb(build_integrated_odom(state, 'odom', 'base_link')[1])
        assert node._pose == pytest.approx((1.5, -0.5, 0.8))
        assert node._speed == 0.6

    def test_from_the_pose_at_the_start(self, node):
        node._pose = (5.0, -2.0, math.pi / 2)
        node.play([AHEAD, AHEAD], 0.25)
        now = run(node, 2.1, speed=0.5)
        trace = node.trace
        assert trace.pose[0] == pytest.approx(1.05, abs=0.03)
        assert trace.pose[1:] == pytest.approx([0, 0], abs=1e-3)
        assert len(trace.ends) == 1 and trace.gap is None  # still rolling
        run(node, 0.4, now)
        assert len(trace.ends) == 2 and trace.closed
        assert node.shown()['run']['gap'][0] > 0

    def test_a_car_that_never_stops_still_ends_the_run(self, node):
        node.play([AHEAD], 0.25)
        run(node, 4.2, speed=0.5)
        assert node.trace.closed

    def test_a_stopped_run_has_no_gap(self, node):
        node.play([AHEAD], 0.25)
        now = run(node, 0.5)
        node.stop()
        run(node, 0.5, now)
        assert node.trace.closed and node.trace.gap is None

    def test_a_long_path_is_thinned(self):
        t = f.Trace(1, (0.0, 0.0, 0.0))
        for i in range(10000):
            t.add((0.02 * i, 0.0, 0.0))
        assert 700 < len(t.points) <= 1501 and t.points[0] == [0.0, 0.0]
        assert t.points[-1][0] == pytest.approx(200, abs=0.5)

    def test_a_spiral_keeps_its_turns(self):
        t = f.Trace(1, (0.0, 0.0, 3.0))
        for i in range(100):
            t.add((0.0, 0.0, math.remainder(3.0 + 0.1 * i, math.tau)))
        assert t.pose[2] == pytest.approx(9.9, abs=1e-2)

    def test_three_earlier_runs_of_the_same_program(self, node):
        now = 100.0
        for _ in range(6):
            node.play([AHEAD], 0.25)
            now = run(node, 1.6, now)
        assert [r['number'] for r in node.kept()] == [3, 4, 5]
        assert node.shown()['run']['number'] == 6
        node.play([AHEAD], 0.3)
        assert node.kept() == []

    def test_reset(self, node):
        node.play([AHEAD], 0.25)
        run(node, 0.5)
        node.reset()
        assert (node.shown()['state'], node.shown()['run'], node.kept()) == ('idle', None, [])

    def test_log_rows_match_the_header(self, node):
        node.play([AHEAD], 0.25)
        run(node, 0.5, speed=0.5)
        assert len(f.LOG.rows) >= 4
        assert all(r.count(',') == f.LOG.header.count(',') for r in f.LOG.rows)


class TestLidarPath:
    MOUNT = (0.24, 0.0, math.pi)

    @staticmethod
    def _scan(points):
        n = 1080
        msg = LaserScan(angle_min=-math.pi, angle_increment=2 * math.pi / n,
                        range_min=0.05, range_max=12.0)  # fmt: skip
        ranges = np.full(n, np.inf)
        for x, y in points:
            i = round((math.atan2(y, x) - math.pi + math.pi) / msg.angle_increment) % n
            ranges[i] = math.hypot(x, y)
        msg.ranges = ranges.tolist()
        return msg

    def test_the_car_itself_is_not_behind_it(self):
        body = [(-0.2, y / 100) for y in range(-10, 11, 2)]
        assert lidar_path.distance_behind(self._scan(body), self.MOUNT) is None
        wall = [(-0.8, y / 100) for y in range(-10, 11, 2)]
        found = lidar_path.distance_behind(self._scan(wall), self.MOUNT)
        assert found == pytest.approx(0.5, abs=0.01)


@pytest.fixture
def web(node):
    class Handler(f.Handler):
        pass

    Handler.node = node
    server = f.webui.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
        data = None if body is None else json.dumps(body)
        c.request('GET' if body is None else 'POST', path, data, headers or {})
        r = c.getresponse()
        text = r.read()
        return r.status, json.loads(text) if r.status != 403 else text.decode()

    yield ask
    server.shutdown()
    server.server_close()


STEP = {'block': 'steps.add', 'id': 'a', 'inputs': {'time': 1, 'speed': 1, 'angle': 0}}
BODY = {'program': {'steps': [STEP], 'functions': []}, 'max_speed': 0.25}


class TestPage:
    def test_preview(self, web):
        code, found = web('/preview', BODY)
        assert code == 200 and found['total'] == 1.0 and found['range'] == [0.5, 0.62]
        assert found['steps'][0]['mps'] == 0.62 and found['steps'][0]['block'] == 'a'
        assert found['ends'][0][1:] == [0.0, 0.0]
        assert 'add_step(1, 1, 0)' in found['code']

    @pytest.mark.parametrize(
        'body', [{}, {'program': 3, 'max_speed': 1}, {'program': {'steps': [3]}, 'max_speed': 1}]
    )
    def test_a_damaged_program(self, web, body):
        assert web('/preview', body)[0] == 400

    def test_the_block_at_fault(self, web):
        bad = {**STEP, 'inputs': {'time': 1, 'speed': 3, 'angle': 0}}
        code, found = web('/play', {**BODY, 'program': {'steps': [bad]}})
        assert code == 400 and found['block'] == 'a'

    def test_asking_for_the_state_keeps_the_program_running(self, web, node):
        node.page_at = None
        assert web('/state')[1]['state'] == 'idle'
        assert time.monotonic() - node.page_at < 5

    def test_play_from_another_site_does_not_drive(self, web, node):
        body = json.dumps(BODY)
        headers = {'Origin': 'http://elsewhere.net', 'Content-Length': str(len(body))}
        assert web('/play', BODY, headers)[0] == 403
        assert node.runner.state == 'idle'

    def test_store_open_and_delete(self, web):
        assert web('/programs/save', {**BODY, 'name': ' My run '})[1]['ok']
        assert web('/programs/save', {**BODY, 'name': 'My run'})[1]['message'] == 'exists'
        assert web('/programs/save', {**BODY, 'name': 'My run', 'replace': True})[1]['ok']
        assert [p['name'] for p in web('/programs')[1]] == ['Forward and Back', 'My run']
        found = web('/programs/My%20run')[1]
        assert found['max_speed'] == 0.25 and len(found['program']['steps']) == 1
        assert web('/programs/delete', {'name': 'My run'})[1]['ok']
        assert web('/programs/My%20run')[0] == 404

    @pytest.mark.parametrize('name', ['../x', '', '.hidden', 'Forward and Back', None])
    def test_names_that_are_refused(self, web, name):
        assert not web('/programs/save', {**BODY, 'name': name})[1]['ok']

    def test_the_shipped_program_opens_and_stays(self, web):
        found = web('/programs/Forward%20and%20Back')[1]
        assert found['ok'] and len(found['program']['steps']) == 3
        assert not web('/programs/delete', {'name': 'Forward and Back'})[1]['ok']

    def test_export_and_import(self, web):
        text = web('/export', BODY)[1]['text']
        assert json.loads(text)['format'] == 'racecar-neo-modblocks'
        assert web('/import', {'text': text})[1]['program']['steps'][0]['inputs']['speed'] == 1
        assert (
            web('/import', {'text': 'no'})[1]['message'] == 'The file is not a modblocks program.'
        )
