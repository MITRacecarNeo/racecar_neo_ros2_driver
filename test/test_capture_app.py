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


class TestPresets:
    def test_every_group_has_a_section(self):
        kinds = {g['id']: g['kind'] for g in ca.groups_view()}
        assert set(kinds.values()) == {'preset', 'sensor', 'actuator'}
        assert kinds['state'] == 'preset' and kinds['lidar'] == 'sensor'
        assert kinds['commands'] == 'actuator' and kinds['imu'] == 'sensor'

    def test_save_and_delete(self):
        from racecar_neo_ros2_driver import mission_data

        key = mission_data.save_preset('My  laps', ['/scan', '/odom', '/scan', 'bad'])
        assert key == 'user_my_laps'
        group = mission_data.load_config()['groups'][key]
        assert group == {'name': 'My laps', 'kind': 'preset', 'user': True, 'planner': False,
                         'topics': ['/scan', '/odom']}  # fmt: skip
        assert 'user_my_laps' not in [g['id'] for g in mission_data.groups_view(
            mission_data.load_config())]  # fmt: skip
        assert mission_data.delete_preset(key)
        assert key not in mission_data.load_config()['groups']
        assert not mission_data.delete_preset('state')

    @pytest.mark.parametrize('name, topics', [('', ['/x']), ('---', ['/x']), ('a', []),
                                              ('Car state', ['/x'])])  # fmt: skip
    def test_refused(self, name, topics):
        from racecar_neo_ros2_driver import mission_data

        with pytest.raises(ValueError):
            mission_data.save_preset(name, topics)

    def test_cli(self, capsys):
        assert rl.main(['preset', 'save', 'Quick', '/scan']) == 0
        assert 'racecar log start --groups user_quick' in capsys.readouterr().out
        spec, problem = rl.start_spec(SimpleNamespace(
            groups=['user_quick'], topics=None, exclude=None, storage=None, compression=None,
            split_size=None, split_time=None, stop_size=None, stop_after=None, notes=None,
            surface=None, owner='cli'))  # fmt: skip
        assert problem is None and spec['topics'] == ['/scan']
        assert rl.main(['preset', 'delete', 'Quick']) == 0
        assert rl.main(['preset', 'delete', 'Quick']) == 1


class TestPresetHttp:
    def test_save_and_delete_run_racecar_log(self, server):
        _res, data = request(server, 'POST', '/api/preset', {'name': 'Laps', 'topics': ['/scan']})
        assert data == {'ok': True, 'message': ''}
        assert server.calls[-1] == ('preset', 'save', 'Laps', '/scan')
        _res, data = request(server, 'POST', '/api/preset/delete', {'id': 'user_laps'})
        assert data == {'ok': True} and server.calls[-1] == ('preset', 'delete', 'user_laps')

    def test_only_user_presets_are_deleted(self, server):
        _res, data = request(server, 'POST', '/api/preset/delete', {'id': 'state'})
        assert data == {'ok': False} and server.calls == []

    def test_save_needs_a_name_and_topics(self, server):
        _res, data = request(server, 'POST', '/api/preset', {'name': '', 'topics': ['/scan']})
        assert data['ok'] is False and server.calls == []


@pytest.fixture
def bag_root(tmp_path, monkeypatch):
    root = tmp_path / 'bags'
    root.mkdir()
    monkeypatch.setattr(ca, 'bag_root', lambda: root)
    ca.Handler.bags = ca.Bags()
    return root


class TestRecordings:
    def test_list_and_space(self, server, bag_root):
        (bag_root / '20261215_100000_run').mkdir()
        (bag_root / '20261109_121300_steer_c0').mkdir()
        _res, data = request(server, 'GET', '/api/bags')
        rows = {r['name']: r['calibration'] for r in data['bags']}
        assert rows == {'20261215_100000_run': False, '20261109_121300_steer_c0': True}
        assert {'free_bytes', 'low', 'largest'} <= set(data['space'])

    def test_unknown_names_are_refused(self, server, bag_root):
        for path in ('/api/bag?name=..', '/api/bag?name=nope', '/api/download?name=a/b'):
            res, _ = request(server, 'GET', path)
            assert res.status == 404, path
        _res, data = request(server, 'POST', '/api/delete', {'name': '..'})
        assert data['ok'] is False and server.calls == []

    def test_actions_run_racecar_log(self, server, bag_root):
        (bag_root / 'a').mkdir()
        root = str(bag_root)
        for path, body, argv in (
            ('/api/delete', {}, ('delete', 'a', '--yes')),
            ('/api/bagnote', {'notes': 'lap  two'}, ('note', 'a', 'lap two')),
            ('/api/bagmap', {'map': 'room'}, ('note', 'a', '--map', 'room')),
            ('/api/trim', {'from': 1, 'to': 2.5}, ('trim', 'a', '--from', '1.0', '--to', '2.5')),
            ('/api/split', {'at': [3, 7]}, ('split', 'a', '--at', '3.0,7.0')),
        ):
            _res, data = request(server, 'POST', path, {'name': 'a', **body})
            assert data['ok'] is True, path
            assert server.calls[-1] == (*argv, '--dir', root)

    def test_split_needs_points(self, server, bag_root):
        (bag_root / 'a').mkdir()
        _res, data = request(server, 'POST', '/api/split', {'name': 'a', 'at': []})
        assert data == {'ok': False, 'message': 'Could not split'} and server.calls == []

    def test_summary_is_built_in_the_background(self, bag_root):
        bag = bag_root / 'a'
        bag.mkdir()
        built = []
        jobs = ca.Summaries(build=lambda b: built.append(b) or {'name': b.name})
        assert jobs.get(bag) == {'ready': False}
        for _ in range(50):
            if built:
                break
            threading.Event().wait(0.02)
        assert built == [bag]

    def test_a_failed_summary_says_so(self, bag_root):
        bag = bag_root / 'a'
        bag.mkdir()

        def fail(_bag):
            raise ValueError('bad bag')

        jobs = ca.Summaries(build=fail)
        jobs.get(bag)
        for _ in range(50):
            if jobs.get(bag).get('failed'):
                break
            threading.Event().wait(0.02)
        assert jobs.get(bag) == {'ready': False, 'failed': True}


def test_download_streams_the_package(server, bag_root, monkeypatch):
    pytest.importorskip('rosbag2_py')
    import io
    import zipfile

    import test_bag_review

    monkeypatch.setattr(ca.bag_review, 'firmware_now', lambda timeout=2.0: '0.9.2')
    bag = test_bag_review.write_bag(bag_root / '20261215_100000_run')
    res, data = request(server, 'GET', f'/api/download?name={bag.name}')
    assert res.status == 200 and res.getheader('Content-Type') == 'application/zip'
    z = zipfile.ZipFile(io.BytesIO(data))
    assert z.namelist()[0] == 'manifest.json'
    assert json.loads(z.read('manifest.json'))['firmware_version'] == '0.9.2'


def test_page_lists_pages_and_loading_bar():
    from pathlib import Path

    html = (Path(ca.__file__).parent / 'capture.html').read_text()
    for marker in ('id="lrec"', 'id="lmis"', 'id="lcal"', 'id="pager"', 'const PAGE_SIZE = 10;',
                   'id="maploading" role="progressbar"', 'loading(true);'):  # fmt: skip
        assert marker in html, marker


def test_rows_are_read_again_only_when_a_folder_changes(bag_root, monkeypatch):
    import os

    bag = bag_root / 'a'
    bag.mkdir()
    reads = []
    real = rl.bag_row
    monkeypatch.setattr(ca.racecar_log, 'bag_row', lambda b, c=None: reads.append(b) or real(b, c))
    bags = ca.Bags()
    bags.view(fresh=True)
    bags.view(fresh=True)
    assert len(reads) == 1
    (bag / 'recording.json').write_text('{"notes": "x"}')
    os.utime(bag, (1, 1e10))
    assert bags.view(fresh=True)['bags'][0]['notes'] == 'x'
    assert len(reads) == 2


def test_timeline_window_endpoint(server, bag_root, monkeypatch):
    (bag_root / 'a').mkdir()
    monkeypatch.setattr(
        ca.bag_review, 'window_timeline', lambda b, lo, hi: {'start': lo, 'end': hi}
    )
    _res, data = request(server, 'GET', '/api/timeline?name=a&from=2&to=4')
    assert data == {'start': 2.0, 'end': 4.0}
    res, _ = request(server, 'GET', '/api/timeline?name=a&from=4&to=2')
    assert res.status == 404


def test_page_has_gallery_replay_and_zoom():
    from pathlib import Path

    html = (Path(ca.__file__).parent / 'capture.html').read_text()
    for marker in ('id="ptiles"', 'id="padd"', 'id="psaveall"', 'id="psheet"', 'id="bchart"',
                   'id="bscroll"', 'id="savesheet"', 'id="pplay"', 'id="pscrub"',
                   'id="tlin"', 'id="tlscroll"', 'id="listloading"', 'class="rcn-legend"',
                   'id="topager"', 'id="tlpager"'):  # fmt: skip
        assert marker in html, marker
    # A page class named "line" would hide the charts' own <path class="line">.
    assert '.line {' not in html and 'class="line' not in html


PNG = b'\x89PNG\r\n\x1a\n' + b'x' * 20


def test_plot_images_keeps_only_pngs():
    import base64

    good = base64.b64encode(PNG).decode()
    images = ca.plot_images({'images': [
        {'id': 'speed tracking', 'png': good}, {'id': '', 'png': good},
        {'id': 'x', 'png': base64.b64encode(b'GIF89a').decode()}, {'id': 'y', 'png': '!!'},
    ]})  # fmt: skip
    assert images == [('speed-tracking.png', PNG)]


class TestPlotSave:
    def body(self, keep):
        import base64

        png = base64.b64encode(PNG).decode()
        return {'name': 'a', 'keep': keep, 'images': [{'id': 'speed', 'png': png},
                                                      {'id': 'battery', 'png': png}]}  # fmt: skip

    def test_on_the_car(self, server, bag_root):
        (bag_root / 'a').mkdir()
        _res, data = request(server, 'POST', '/api/plots', self.body(True))
        assert data == {'ok': True, 'saved': ['plots/speed.png', 'plots/battery.png']}
        assert (bag_root / 'a' / 'plots' / 'speed.png').read_bytes() == PNG

    def test_download_is_a_zip(self, server, bag_root):
        import io
        import zipfile

        (bag_root / 'a').mkdir()
        res, data = request(server, 'POST', '/api/plots', self.body(False))
        assert res.getheader('Content-Type') == 'application/zip'
        assert zipfile.ZipFile(io.BytesIO(data)).namelist() == ['speed.png', 'battery.png']
        assert not (bag_root / 'a' / 'plots').exists()

    def test_large_bodies_are_taken(self, server, bag_root):
        import base64

        (bag_root / 'a').mkdir()
        png = base64.b64encode(PNG + b'y' * 300_000).decode()
        body = {'name': 'a', 'keep': True, 'images': [{'id': 'big', 'png': png}]}
        _res, data = request(server, 'POST', '/api/plots', body)
        assert data['ok'] is True


def test_series_window_endpoint(server, bag_root, monkeypatch):
    (bag_root / 'a').mkdir()
    lines = {'speed': [[2.0, 1.0]]}
    monkeypatch.setattr(ca.bag_review, 'window_series',
                        lambda b, plot, lo, hi: lines if plot == 'speed' else None)  # fmt: skip
    _res, data = request(server, 'GET', '/api/series?name=a&plot=speed&from=2&to=4')
    assert data == {'series': lines}
    res, _ = request(server, 'GET', '/api/series?name=a&plot=nope&from=2&to=4')
    assert res.status == 404


def test_a_hidden_panel_leaves_no_gap():
    from pathlib import Path

    html = (Path(ca.__file__).parent / 'capture.html').read_text()
    assert '.rcn-section:not([hidden]) + .rcn-section {' in html
    assert '\n.rcn-section + .rcn-section {' not in html
