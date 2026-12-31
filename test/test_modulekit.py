"""Tests for modulekit.py and racecar_modules.py: topics to runner, and the terminal's words."""

import json
import math
from types import SimpleNamespace

from conftest import load_script
import pytest
from racecar_neo_ros2_driver import behaviors
from racecar_neo_ros2_driver.module_program import checked, ModuleError
from racecar_neo_ros2_driver.nav_drive import DRIVING, Goal, Status
from racecar_neo_ros2_driver.step_runner import RUNNING, STOPPED
from sensor_msgs.msg import Joy, LaserScan
from test_module_program import program, state, when
import yaml

for name in (
    'webui',
    'labkit',
    'programkit',
    'racecar_log',
    'mission_recorder',
    'module_recording',
):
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
    assert (
        node.play(program(state('a', 'stop', when('time', None))))
        == 'Connect On Time Elapsed to a state.'
    )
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


POINTS = {'points': [{'x': 1, 'y': 0}]}
TOUR = program(
    state('a', 'waypoint_follow', when('finished'), when('unreachable'), settings=POINTS),
    state('b'),
    map='hall',
)


def on_map(node, name='hall', localized='true', mode='localization'):
    values = {'mode': mode, 'map': name, 'localized': localized}
    pairs = [SimpleNamespace(key=k, value=v) for k, v in values.items()]
    node._map_cb(SimpleNamespace(values=pairs))


class TestWaypoints:
    def test_the_map_must_be_the_programs(self, node, clock):
        node._scan_cb(scan())
        mux(node)
        assert node.play(TOUR) == 'No map is loaded.'
        on_map(node, mode='mapping')
        assert node.play(TOUR) == 'No map is loaded.'
        on_map(node, 'attic')
        assert node.play(TOUR) == 'Load the map hall.'
        on_map(node)
        assert node.play(TOUR) == ''
        drive(node, clock, 0.2)
        on_map(node, 'attic')
        drive(node, clock, 0.1)
        assert node.shown()['reason'] == 'other_map'

    def test_a_map_that_is_gone_ends_the_run(self, node, clock):
        node._scan_cb(scan())
        mux(node)
        on_map(node)
        node.play(TOUR)
        drive(node, clock, 0.2)
        on_map(node, '')
        drive(node, clock, 0.1)
        assert node.shown()['state'] == STOPPED and node.shown()['reason'] == 'no_location'

    def test_it_is_silent_while_the_navigator_drives(self, node, clock):
        node._scan_cb(scan())
        mux(node)
        on_map(node)
        node.play(TOUR)
        drive(node, clock, 0.2)
        goal = node.nav._goal
        assert goal.go and goal.mps == pytest.approx(0.62, abs=0.01)
        assert node.shown()['waypoint']['state'] == 'starting'
        count = len(node.sent)
        assert count and all(m.drive.speed == 0 for m in node.sent)
        node.nav._status = Status(goal.number, DRIVING, 0)
        drive(node, clock, 0.2)
        assert node._gate.lease.nav and len(node.sent) <= count + 1
        count = len(node.sent)
        drive(node, clock, 0.1, source='idle')  # RB released: the car is told to stand
        assert not node._gate.lease.nav and len(node.sent) >= count + 3
        assert node.nav._goal.go is False

    def test_the_navigators_speed_counts_while_it_is_new(self, node, clock):
        node._nav_cb(SimpleNamespace(linear=SimpleNamespace(x=-0.6)))
        assert node.nav_speed(clock.now) is None
        node.nav._goal, node.nav._status = Goal(1, (), 0.6), Status(1, DRIVING)
        assert node.nav_speed(clock.now) == -0.6
        assert node.nav_speed(clock.now + 0.6) is None


def test_without_a_program_the_car_is_shared_and_nothing_is_sent(node, clock):
    drive(node, clock, 1)
    assert node.sent == [] and node._gate.lease.share
    node.play(WALL)
    drive(node, clock, 0.2)
    assert node.sent and not node._gate.lease.share
    node.runner.stop()
    drive(node, clock, 0.3)
    assert node.sent[-1].drive.speed == 0 and not node._gate.lease.share
    count = len(node.sent)
    drive(node, clock, 1)
    assert len(node.sent) < count + 10 and node._gate.lease.share


@pytest.mark.parametrize('running', [True, False])
def test_two_processes_of_modules(node, clock, monkeypatch, running):
    other = SimpleNamespace(share=not running, name='Modules')
    node._scan_cb(scan())
    mux(node)
    drive(node, clock, 0.2)
    monkeypatch.setattr(node._gate.lease, 'rival', lambda: other)
    kept = []
    monkeypatch.setattr(node._gate, 'allow', lambda moving: kept.append(moving) or True)
    drive(node, clock, 0.2)
    assert not kept and node.sent == []  # idle: the other one keeps the car
    if running:
        assert node.play(WALL) == 'Modules is driving.'
        return
    assert node.play(WALL) == ''
    drive(node, clock, 0.2)
    assert kept and node.sent[-1].drive.speed == pytest.approx(0.25)


def test_stop_calls_off_a_start_that_waits(node, monkeypatch):
    monkeypatch.setattr(modulekit.time, 'sleep', lambda s: node.call_off())
    assert node.start(WALL) == '' and not node.starting and not node.runner.running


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
        with pytest.raises(ModuleError, match='State Wait, transition 2: Connect On Button Press'):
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
        shown = {'state': RUNNING, 'blocked': False, 'bouncing': False, 'time': 0.0, 'warning': ''}
        shown |= {'running': 'a', 'switches': []}
        report.update(shown)
        shown = shown | {'time': 2.0, 'blocked': True}
        shown |= {'switches': [{'at': 2.0, 'from': 'a', 'row': 0, 'to': 'b'}]}
        report.update(shown)
        report.update(shown)
        assert capsys.readouterr().out.splitlines() == [
            '   0.00 s  Running: Line Follow',
            '   2.00 s  Line Follow -> Stop  (On Line Loss)',
            '   2.00 s  Safety stop.',
        ]
        for at in (3.0, 3.1, 3.2):  # one line for states that switch all the time
            shown = shown | {'time': at, 'bouncing': True}
            shown |= {'switches': [{'at': at, 'from': 'b', 'row': 0, 'to': 'a'}]}
            prog['states'][1]['transitions'] = prog['states'][0]['transitions']
            report.update(shown)
        assert capsys.readouterr().out.splitlines() == [
            '   3.00 s  Stop -> Line Follow  (On Line Loss)',
            '   3.00 s  The states switch back and forth very fast.',
        ]


class TestController:
    """The Xbox layout of /joy, read as the student library reads it."""

    REST = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]

    def test_at_rest_nothing_is_held(self):
        assert modulekit.read_hands(Joy(axes=self.REST, buttons=[0] * 12)) == behaviors.Hands()
        assert modulekit.read_hands(Joy()) == behaviors.Hands()

    def test_right_and_up_are_positive(self):
        axes = [-0.5, 1.0, -1.0, 0.1, -0.5, 0.0, 0.0, 0.0]
        buttons = [0, 1, 0, 0, 1, 1, 0, 0, 0, 1, 0, 0]
        hands = modulekit.read_hands(Joy(axes=axes, buttons=buttons))
        assert hands.left_stick == (0.5, 1.0) and hands.right_stick == (0.0, -0.5)
        assert (hands.left_trigger, hands.right_trigger) == (1.0, 0.5)
        assert hands.down == {'B', 'left_stick_button'}

    def test_the_stick_reaches_the_car(self, node, clock):
        mux(node)
        assert node.play(program(state('a', 'manual_drive'))) == ''
        node.step(clock.now)
        node._joy_cb(Joy(axes=[0.0, 1.0, 1.0, 1.0, 0.0, 1.0], buttons=[0] * 12))
        clock.now += 0.03
        assert node.step(clock.now) == (0.25, -1.0)


# -- actions --


def does(do, **settings):
    return {'do': do, 'settings': settings}


def act(first, *actions, **more):
    first['actions'] = list(actions)
    return checked({**program(first, state('z', 'stop')), **more})


class FakeRecording:
    def __init__(self):
        self.calls, self.on, self.problem, self.refuses = [], False, '', ''

    def start(self, preset, name, give_up):
        self.calls.append(('start', preset, name))
        self.on = not self.refuses
        return self.refuses

    def follow(self, runs):
        if self.calls[-1] != runs:
            self.calls.append(runs)

    def end(self):
        if self.on:
            self.on = False
            self.calls.append('end')

    def check(self):
        pass

    def wait(self):
        pass


@pytest.fixture
def acting(node, monkeypatch, tmp_path):
    """Return a node whose publishers keep what they send; pictures go to a temporary folder."""
    out = {}
    for name in ('_pub', '_text_pub', '_led_pub'):
        out[name] = []
        setattr(node, name, SimpleNamespace(publish=out[name].append))
    node.captures = modulekit.captures.Captures(lambda: tmp_path)
    node.recording = FakeRecording()
    node.out, node.folder = out, tmp_path
    return node


def test_text_and_pattern_show_while_the_state_runs(acting, clock):
    shown = act(
        state('a', 'stop', when('time', 'z', seconds=1)),
        does('dot_matrix', text='Hello'),
        does('led_strip', pattern='solid', color='#102030'),
    )
    mux(acting, 'manual')
    acting.play(shown)
    drive(acting, clock, 0.5, 'manual')
    assert not acting.out['_text_pub'] and not acting.out['_led_pub']  # RB is not held yet
    drive(acting, clock, 0.5)
    assert acting.out['_text_pub'][-1].data == 'Hello'
    assert bytes(acting.out['_led_pub'][-1].data) == bytes([16, 32, 48]) * 84
    drive(acting, clock, 0.7)
    sent = len(acting.out['_led_pub'])
    assert acting.out['_text_pub'][-1].data == ''  # the next state has no text
    drive(acting, clock, 1.5)
    assert len(acting.out['_led_pub']) == sent


def test_a_text_is_repeated_and_taken_back_on_stop(acting, clock):
    mux(acting)
    acting.play(act(state('a', 'stop'), does('dot_matrix', text='Go')))
    drive(acting, clock, 5)
    assert [m.data for m in acting.out['_text_pub']].count('Go') >= 4
    acting.call_off()
    drive(acting, clock, 0.1)
    assert acting.out['_text_pub'][-1].data == ''


def test_pictures_on_enter_and_on_exit(acting, clock):
    mux(acting)
    acting._scan_cb(scan())
    acting.captures.start('Loop 1')
    acting.play(
        act(
            state('a', 'stop', when('time', 'z', seconds=0.5)),
            does('capture_image', picture='lidar', when='enter'),
            does('capture_image', picture='lidar', when='exit'),
            does('capture_image', picture='depth', when='exit'),
        )
    )
    drive(acting, clock, 0.3)
    acting.captures.finish()
    saved = acting.folder / 'Loop 1' / 'unlabeled'
    assert [f.name for f in saved.iterdir()] == ['u1.jpg']
    drive(acting, clock, 0.4)
    acting.captures.finish()
    assert sorted(f.name for f in saved.iterdir()) == ['u1.jpg', 'u2.jpg']
    view = acting.shown()
    assert view['images'] == 2 and view['warning'] == 'Image not saved. No depth data.'
    assert view['state'] == RUNNING


def test_pictures_do_not_stop_a_program_without_a_camera(acting, clock):
    mux(acting)
    acting.play(act(state('a', 'stop'), does('capture_image', picture='color')))
    drive(acting, clock, 1)
    assert acting.shown()['state'] == RUNNING


def test_the_recording_follows_the_run(acting, clock, monkeypatch):
    whole = act(state('a', 'stop'), record={'preset': 'state'})
    mux(acting)
    assert acting.start(whole, 'Loop 1') == ''
    drive(acting, clock, 0.5)
    drive(acting, clock, 0.5, 'manual')
    acting.play(whole)
    drive(acting, clock, 0.5)
    acting.call_off()
    drive(acting, clock, 0.1)
    assert acting.recording.calls == [
        ('start', 'state', 'Loop 1'),
        True,
        False,
        True,
        False,
        'end',
    ]


def test_play_is_refused_without_the_recording(acting, clock):
    acting.recording.refuses = 'Record Data: Recording by Data Capture.'
    mux(acting)
    wrong = acting.start(act(state('a', 'stop'), record={'preset': 'state'}))
    assert wrong == 'Record Data: Recording by Data Capture.'
    assert not acting.runner.running
