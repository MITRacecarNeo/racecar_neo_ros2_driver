"""Pictures and recordings of a program: scripts/module_recording.py, program_actions.py."""

import importlib.util
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))

import module_recording  # noqa: E402, I100
from racecar_neo_ros2_driver import data_root, program_actions  # noqa: E402


class FakeRecorder:
    def __init__(self, folder):
        self.folder, self.problem, self.on, self.asked = folder, '', False, None

    def start(self, name, topics, min_free):
        self.asked = (name, topics)
        self.on = not self.problem
        return self.on

    def wait_ready(self, topics, give_up):
        pass

    def running(self):
        return self.on

    def stop(self):
        self.on = False


class FakeNode:
    """Keeps the names of the services that were called."""

    def __init__(self):
        self.calls = []

    def create_client(self, kind, name):
        return SimpleNamespace(
            wait_for_service=lambda seconds: True,
            call_async=lambda request: self.calls.append(name.rsplit('/', 1)[1]),
        )


@pytest.fixture
def recording(tmp_path, monkeypatch):
    monkeypatch.setattr(module_recording, 'SETTLE_SEC', 0)
    return module_recording.ProgramRecording(FakeNode(), FakeRecorder(tmp_path))


def preset():
    return module_recording.presets()[0]['id']


def test_it_waits_paused_and_follows_the_program(recording, tmp_path):
    before = time.time()
    assert recording.start(preset(), 'My Tour', lambda: False) == ''
    name, topics = recording._recorder.asked
    assert 'my' in name.lower() and topics
    assert recording._node.calls == ['pause']
    for runs in (True, True, False, False, True):
        recording.follow(runs)
    assert recording._node.calls == ['pause', 'resume', 'pause', 'resume']
    recording.end()
    recording.wait()
    pauses = json.loads((tmp_path / 'pauses.json').read_text())['pauses']
    assert len(pauses) == 2
    assert all(before <= a <= b <= time.time() for a, b in pauses)
    assert not recording._recorder.on
    recording.follow(False)
    assert len(recording._node.calls) == 4, 'a finished recording is left alone'


def test_a_pause_lasts_until_the_end(recording, tmp_path):
    recording.start(preset(), '', lambda: False)
    time.sleep(0.05)
    recording.end()
    recording.wait()
    ((start, end),) = json.loads((tmp_path / 'pauses.json').read_text())['pauses']
    assert end - start >= 0.05


def test_it_says_why_it_cannot_start(recording):
    assert 'no longer on the car' in recording.start('gone', 'x', lambda: False)
    recording._recorder.problem = 'Recording by Planner.'
    assert recording.start(preset(), 'x', lambda: False) == 'Record Data: Recording by Planner.'
    assert not recording.on


def test_a_recorder_that_stops_is_a_problem(recording):
    recording.start(preset(), 'x', lambda: False)
    recording.check()
    assert recording.problem == ''
    recording._recorder.on = False
    recording.check()
    assert recording.problem == 'The recording stopped.'
    assert not recording.on


@pytest.fixture
def actions(tmp_path, monkeypatch):
    monkeypatch.setattr(data_root, 'current', lambda: (tmp_path, ''))
    made = program_actions.ProgramActions('my_tour')
    yield made
    made.close()


def test_the_scan_of_the_library_has_the_nose_up(actions, tmp_path):
    samples = np.zeros(720)
    samples[175:185] = 200  # cm, on the right: the samples run clockwise
    actions.capture('lidar', samples)
    actions.captures.finish()
    assert actions.problem == ''
    (path,) = tmp_path.rglob('*.jpg')
    dots = cv2.imread(str(path)).max(axis=2).astype(int)
    edge = dots.shape[1] * 2 // 5  # the car itself is between the two
    left, right = dots[:, :edge], dots[:, -edge:]
    assert right.max() > 150 > left.max()


def test_no_data_is_a_problem_and_not_an_error(actions, tmp_path):
    actions.capture('depth', None)
    actions.captures.finish()
    assert 'No depth data.' in actions.problem
    assert not list(tmp_path.rglob('*.jpg'))


def test_the_recording_needs_rb_and_the_program(actions):
    seen = []
    actions._recording = SimpleNamespace(
        problem='', check=lambda: None, follow=seen.append, end=lambda: None, wait=lambda: None
    )
    actions._follow()
    actions._mux(SimpleNamespace(data='{"source": "autonomy"}'))
    actions._follow()
    actions.alive()
    actions._follow()
    actions._mux(SimpleNamespace(data='{"source": "idle"}'))
    actions._follow()
    assert seen == [False, False, True, False]


def test_the_name_comes_from_the_file():
    assert program_actions.name_of('/home/racecar/my_tour.py') == 'my_tour'
    assert program_actions.name_of('/x/ipykernel_launcher.py') == ''


def test_analyze_names_the_paused_time(tmp_path):
    spec = importlib.util.spec_from_file_location('racecar_log', SCRIPTS / 'racecar_log.py')
    log = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(log)
    log.write_json(tmp_path / log.PAUSES_FILE, {'pauses': [[100.0, 104.0], [110.0, 130.0]]})
    assert log.read_pauses(tmp_path) == [[100.0, 104.0], [110.0, 130.0]]
    (tmp_path / log.PAUSES_FILE).write_text('{"pauses": 3}')
    assert not log.read_pauses(tmp_path)
