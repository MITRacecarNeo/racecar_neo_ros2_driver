"""Tests for scripts/capture_app.py (Data Capture) and the live topic counts it shows."""

import http.client
from http.server import ThreadingHTTPServer
import json
import struct
import threading
from types import SimpleNamespace

from conftest import load_script
import pytest
from racecar_neo_ros2_driver import record_lease

ca = load_script('capture_app')
rl = load_script('racecar_log')


def record(op, body):
    return struct.pack('<BQ', op, len(body)) + body


def channel(cid, topic):
    name = topic.encode()
    body = struct.pack('<HHI', cid, 1, len(name)) + name
    return record(4, body + struct.pack('<I', 4) + b'cdr\x00' + struct.pack('<I', 0))


def index(cid, n):
    entries = b''.join(struct.pack('<QQ', k, k) for k in range(n))
    return record(7, struct.pack('<HI', cid, len(entries)) + entries)


class TestTopicCounter:
    def test_counts_grow_as_the_file_grows(self, tmp_path):
        bag = tmp_path / 'b'
        bag.mkdir()
        f = bag / 'b_0.mcap'
        head = rl.MCAP_MAGIC + channel(1, '/scan') + channel(2, '/odom')
        first = record(6, b'x' * 100) + index(1, 3) + index(2, 5)
        f.write_bytes(head + first)
        counter = rl.TopicCounter()
        assert counter.counts(bag) == {'/scan': 3, '/odom': 5}
        second = record(6, b'y' * 50) + index(1, 2)
        f.write_bytes(head + first + second[:20])  # a chunk still being written
        assert counter.counts(bag) == {'/scan': 3, '/odom': 5}
        f.write_bytes(head + first + second)
        assert counter.counts(bag) == {'/scan': 5, '/odom': 5}

    @pytest.mark.parametrize('compression', ['', 'lz4'])
    def test_channels_inside_chunks_while_written(self, tmp_path, compression):
        # A file being written has its Channel records inside the chunks only.
        inner = channel(3, '/imu') + record(5, b'm' * 40)
        if compression == 'lz4':
            import lz4.frame

            inner = lz4.frame.compress(inner)
        name = compression.encode()
        body = (struct.pack('<QQQI', 0, 1, 0, 0) + struct.pack('<I', len(name)) + name
                + struct.pack('<Q', len(inner)) + inner)  # fmt: skip
        bag = tmp_path / 'b'
        bag.mkdir()
        (bag / 'b_0.mcap').write_bytes(rl.MCAP_MAGIC + record(6, body) + index(3, 7))
        assert rl.TopicCounter().counts(bag) == {'/imu': 7}

    def test_split_files_add_up(self, tmp_path):
        bag = tmp_path / 'b'
        bag.mkdir()
        for k, n in enumerate((4, 6)):
            (bag / f'b_{k}.mcap').write_bytes(rl.MCAP_MAGIC + channel(1, '/scan') + index(1, n))
        assert rl.TopicCounter().counts(bag) == {'/scan': 10}

    def test_not_an_mcap(self, tmp_path):
        bag = tmp_path / 'b'
        bag.mkdir()
        (bag / 'b_0.mcap').write_bytes(b'garbage')
        assert rl.TopicCounter().counts(bag) == {}

    def test_rates_over_the_window(self, tmp_path):
        rates = rl.TopicRates(window_sec=5.0)
        counts = iter([{'/scan': 0}, {'/scan': 20}, {'/scan': 40, '/x': 1}])
        rates.counter = SimpleNamespace(counts=lambda _bag: next(counts))
        rates.rows(tmp_path, ['/scan', '/imu'], now=0.0)
        rates.rows(tmp_path, ['/scan', '/imu'], now=2.0)
        rows = rates.rows(tmp_path, ['/scan', '/imu'], now=4.0)
        assert [r['topic'] for r in rows] == ['/scan', '/imu', '/x']
        assert rows[0]['messages'] == 40 and rows[0]['hz'] == pytest.approx(10.0)
        assert rows[1]['messages'] == 0


class TestStartArguments:
    def test_choices_become_racecar_log_flags(self):
        argv = ca.start_argv({
            'name': 'lap 3', 'groups': ['lidar', 'terrain'], 'topics': ['/x'],
            'storage': 'mcap', 'compression': 'lz4', 'split_size': '500mb', 'split_time': '',
            'stop_after': '10m', 'stop_size': '2gb', 'exclude': '/camera/.*',
            'notes': 'first  try', 'surface': 'wood floor',
        })  # fmt: skip
        assert argv[:4] == ['start', 'lap-3', '--owner', 'capture']
        first, end = argv.index('--groups') + 1, argv.index('--topics')
        assert argv[first:end] == ['lidar', 'terrain']
        for flag, value in (('--compression', 'lz4'), ('--split-size', '500mb'),
                            ('--stop-after', '10m'), ('--stop-size', '2gb'),
                            ('--exclude', '/camera/.*'), ('--notes', 'first try'),
                            ('--surface', 'wood floor')):  # fmt: skip
            assert argv[argv.index(flag) + 1] == value
        assert '--split-time' not in argv

    def test_odd_values_are_dropped(self):
        argv = ca.start_argv({'groups': ['ok', 'bad id', '../x'], 'topics': ['scan', '/scan']})
        assert argv == ['start', '--owner', 'capture', '--groups', 'ok', '--topics', '/scan']

    def test_messages(self, monkeypatch, tmp_path):
        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        assert record_lease.lease('planner', 'm').take()
        assert ca.start_message('Recording by Planner.') == 'Recording by Planner'
        assert ca.start_message('not enough free space: ...') == 'Not enough free space'
        assert ca.start_message('Traceback') == 'Could not start'


def test_topic_list():
    text = ('/scan [sensor_msgs/msg/LaserScan]\n/rosout [rcl_interfaces/msg/Log]\n'
            '/camera/color [sensor_msgs/msg/Image]\n')  # fmt: skip
    assert ca.parse_topic_list(text) == [
        {'name': '/scan', 'type': 'sensor_msgs/msg/LaserScan', 'mbps': 0.07},
        {'name': '/camera/color', 'type': 'sensor_msgs/msg/Image', 'mbps': 55.0},
    ]


def test_groups_carry_rates():
    groups = {g['id']: g for g in ca.groups_view()}
    assert groups['camera']['mbps'] == 6.5 and groups['terrain']['topics'][0] == '/mux_out'


class TestState:
    def test_idle(self, monkeypatch, tmp_path):
        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        view = ca.state_view()
        assert view['recording'] is None and view['last'] is None
        assert view['defaults'] == {'storage': 'mcap', 'compression': 'none'}
        assert {'free_bytes', 'low', 'sd'} <= set(view['space'])

    def test_calibration_holds_the_lease(self, monkeypatch, tmp_path):
        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        assert record_lease.lease('calibration', 'steer_c0').take()
        rec = ca.state_view()['recording']
        assert rec == {'recording': True, 'owner': 'calibration', 'owner_name': 'Calibration',
                       'name': 'steer_c0', 'lease_only': True}  # fmt: skip

    def test_last_automatic_stop(self, monkeypatch, tmp_path):
        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        rl.write_json(rl.last_file(), {'name': 'a', 'reason': 'time', 'ended': 1.0})
        assert ca.state_view()['last']['reason'] == 'time'
        rl.write_json(rl.last_file(), {'name': 'a', 'reason': 'stopped', 'ended': 1.0})
        assert ca.state_view()['last'] is None


@pytest.fixture
def server(monkeypatch, tmp_path):
    monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
    calls = []

    def fake_log(*args, timeout):
        calls.append(args)
        return 0, ''

    monkeypatch.setattr(ca, 'run_log', fake_log)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), ca.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    srv.calls = calls
    yield srv
    srv.shutdown()
    srv.server_close()


def request(srv, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
    conn.request(
        method, path, body=None if body is None else json.dumps(body), headers=headers or {}
    )
    res = conn.getresponse()
    raw = res.read()
    conn.close()
    is_json = (res.getheader('Content-Type') or '').startswith('application/json')
    return res, json.loads(raw) if raw and is_json else raw


class TestHttp:
    def test_page(self, server):
        res, data = request(server, 'GET', '/')
        assert res.status == 200 and b'<title>RACECAR Neo Data Capture</title>' in data

    def test_state(self, server):
        res, data = request(server, 'GET', '/api/state')
        assert res.status == 200 and data['recording'] is None

    def test_start_runs_racecar_log(self, server):
        res, data = request(server, 'POST', '/api/start', {'groups': ['lidar'], 'name': 'a'})
        assert data == {'ok': True, 'message': ''}
        assert server.calls[-1][:4] == ('start', 'a', '--owner', 'capture')
        assert server.calls[-1][-1] == '--force'

    def test_stop_without_a_recording(self, server):
        _res, data = request(server, 'POST', '/api/stop', {})
        assert data == {'ok': False, 'message': 'Could not stop'}
        assert server.calls == []

    def test_refuses_another_site(self, server):
        res, _ = request(server, 'POST', '/api/start', {}, {'Origin': 'http://evil.test'})
        assert res.status == 403 and server.calls == []


def test_unit_lets_a_recording_outlive_the_app():
    from pathlib import Path

    unit = (Path(ca.__file__).parent / 'racecar-capture.service').read_text()
    assert 'KillMode=process' in unit and 'capture_app.py' in unit
