"""Tests for modulekit.py and racecar_modules.py: topics to runner, and the terminal's words."""

import json
import math
from types import SimpleNamespace

from conftest import load_script
import pytest
from racecar_neo_ros2_driver.module_program import checked, ModuleError
from racecar_neo_ros2_driver.step_runner import RUNNING, STOPPED
from sensor_msgs.msg import Joy, LaserScan
from test_module_program import program, state, when
import yaml

for name in ('webui', 'labkit'):
    load_script(name)
modulekit = load_script('modulekit')
racecar_modules = load_script('racecar_modules')


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(modulekit.Node, '__init__', lambda self, name: None)
    sent, topics = [], []
    publisher = SimpleNamespace(publish=sent.append)
    for name, made in (
        ('create_publisher', lambda self, *a: publisher),
        ('create_subscription', lambda self, kind, topic, *a: topics.append(topic) or topic),
        ('destroy_subscription', lambda self, topic: topics.remove(topic)),
        ('create_timer', lambda self, *a: None),
    ):
        monkeypatch.setattr(modulekit.ModuleNode, name, made, raising=False)
    n = modulekit.ModuleNode()
    n.sent, n.topics = sent, topics
    return n


@pytest.fixture
def clock(monkeypatch):
    c = SimpleNamespace(now=100.0)
    monkeypatch.setattr(modulekit.time, 'monotonic', lambda: c.now)
    return c


def scan():
    return LaserScan(
        angle_min=-math.pi,
        angle_increment=math.tau / 360,
        range_min=0.05,
        range_max=12.0,
        ranges=[3.0] * 360,
    )


def mux(node, source='autonomy'):
    node._mux_cb(SimpleNamespace(data=json.dumps({'source': source})))


def drive(node, clock, seconds, source='autonomy'):
    for _ in range(round(seconds * 30)):
        clock.now += 1 / 30
        node._scan_cb(scan())
        mux(node, source)
        node._actuate()


WALL = program(state('a', 'wall_follow'))


def test_only_the_sensors_of_the_program_are_read(node):
    always = set(node.topics)
    node.listen({'camera', 'lidar'})
    assert set(node.topics) - always == {'/camera/color', '/scan'}
    node.listen({'camera', 'lidar'})
    assert len(node.topics) == len(set(node.topics))
    node.listen({'detections'})
    assert set(node.topics) - always == {'/edgetpu/inference'}


def test_play_says_what_is_missing(node, clock):
    assert node.play(program(state('a', 'stop', when('time', None)))) == 'Connect Time to a state.'
    assert node.play(WALL) == 'No lidar data.'
    node._scan_cb(scan())
    assert node.play(WALL) == 'No answer from the drive control.'
    mux(node)
    node.refused = 'Teleop is driving.'
    assert node.play(WALL) == 'Teleop is driving.'
    node.refused = ''
    assert node.play(WALL) == ''


def test_drive_messages_and_the_rate(node, clock):
    node._scan_cb(scan())
    mux(node)
    node.play(WALL)
    drive(node, clock, 3)
    assert node.sent[-1].drive.speed == pytest.approx(0.25)
    shown = node.shown()
    assert shown['state'] == RUNNING and shown['rate'] == pytest.approx(30, abs=0.2)
    json.dumps(shown)
    drive(node, clock, 0.1, 'manual')
    assert node.sent[-1].drive.speed == 0 and node.shown()['reason'] == 'released'
    node.play(WALL)
    drive(node, clock, 0.2)
    assert node.sent[-1].drive.speed == pytest.approx(0.25)
    node.close()
    assert node.sent[-1].drive.speed == 0


@pytest.mark.parametrize('refused', [True, False])
def test_another_driver_or_no_mux_ends_the_run(node, clock, monkeypatch, refused):
    node._scan_cb(scan())
    mux(node)
    node.play(WALL)
    drive(node, clock, 0.5)
    count = len(node.sent)
    if refused:
        monkeypatch.setattr(node._gate, 'allow', lambda moving: False)
        monkeypatch.setattr(node._gate.lease, 'refused', lambda: 'Teleop is driving.')
        drive(node, clock, 0.1)
        assert len(node.sent) == count and node.shown()['driver'] == 'Teleop is driving.'
    else:
        for _ in range(60):
            clock.now += 1 / 30
            node._scan_cb(scan())
            node._actuate()
        assert node.sent[-1].drive.speed == 0 and node.shown()['reason'] == 'no_control'
    assert node.shown()['state'] == STOPPED


def test_a_held_button_is_one_press(node, monkeypatch):
    pressed = []
    monkeypatch.setattr(node.runner, 'press', pressed.append)
    for buttons in ([0, 0, 1, 0], [0, 0, 1, 0], [0, 0, 0, 0], [1, 0, 1, 0], [1]):
        node._joy_cb(Joy(buttons=buttons))
    assert pressed == ['X', 'A', 'X']


def test_blocks_start_from_the_saved_settings(car_profile_dir):
    path = modulekit.car_profile.dashboard_settings('wallfollow')
    assert modulekit.saved_settings('wall_follow')['kp'] == 0.5
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump({'kp': 0.9, 'kd': 'x', 'other': 1}))
    saved = modulekit.saved_settings('wall_follow')
    assert (saved['kp'], saved['kd']) == (0.9, 4.0) and 'other' not in saved
    path.write_text(': : [')
    assert modulekit.saved_settings('wall_follow')['kp'] == 0.5


class TestTerminal:
    def test_a_mistake_is_named_with_its_state(self, tmp_path):
        path = tmp_path / 'x.modules.json'
        bad = program(state('a', 'stop', when('time', 'a'), when('button', None), name='Wait'))
        path.write_text(json.dumps(bad))
        with pytest.raises(ModuleError, match='State Wait, transition 2: Connect Controller'):
            racecar_modules.read(str(path))
        path.write_text('{')
        with pytest.raises(ModuleError, match='not a Modules program'):
            racecar_modules.read(str(path))
        with pytest.raises(ModuleError, match='Cannot read nothing'):
            racecar_modules.read('nothing')

    def test_a_shipped_program_goes_by_its_name(self):
        assert racecar_modules.read('Stop and Go')['states']

    def test_each_change_is_printed_once(self, capsys):
        prog = checked(program(state('a', 'line_follow', when('lost')), state('b')))
        report = racecar_modules.Report(prog)
        shown = {'state': RUNNING, 'blocked': False, 'bouncing': False, 'time': 0.0}
        shown |= {'running': 'a', 'switches': []}
        report.update(shown)
        shown = shown | {'time': 2.0, 'blocked': True}
        shown |= {'switches': [{'at': 2.0, 'from': 'a', 'row': 0, 'to': 'b'}]}
        report.update(shown)
        report.update(shown)
        assert capsys.readouterr().out.splitlines() == [
            '   0.00 s  Running: Line Follow',
            '   2.00 s  Line Follow -> Stop  (Loss of Line)',
            '   2.00 s  Safety stop.',
        ]
        for at in (3.0, 3.1, 3.2):  # one line for states that switch all the time
            shown = shown | {'time': at, 'bouncing': True}
            shown |= {'switches': [{'at': at, 'from': 'b', 'row': 0, 'to': 'a'}]}
            prog['states'][1]['transitions'] = prog['states'][0]['transitions']
            report.update(shown)
        assert capsys.readouterr().out.splitlines() == [
            '   3.00 s  Stop -> Line Follow  (Loss of Line)',
            '   3.00 s  The states switch back and forth very fast.',
        ]
