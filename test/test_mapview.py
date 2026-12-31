"""Web map viewer: scripts/mapview.py, its data helpers, HTTP endpoints, and idle close."""

import gzip
import http.client
from http.server import ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

from conftest import load_script
import numpy as np
from PIL import Image
import pytest
from racecar_neo_ros2_driver import autonomy as au
import yaml


@pytest.fixture(scope='module')
def mv():
    load_script('sysinfo')
    load_script('features')
    load_script('map_control')
    load_script('webui')
    load_script('labkit')
    return load_script('mapview')


def write_map(folder: Path, name: str, pixels: np.ndarray, origin=(-1.0, -2.0, 0.0)) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    Image.fromarray(pixels).save(folder / f'{name}.pgm')
    meta = {
        'image': f'{name}.pgm',
        'resolution': 0.05,
        'origin': list(origin),
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    (folder / f'{name}.yaml').write_text(yaml.safe_dump(meta))
    return folder / name


def room_pixels() -> np.ndarray:
    # 4 rows x 5 columns: wall along the top row, unknown at the bottom left.
    px = np.full((4, 5), 254, dtype=np.uint8)
    px[0, :] = 0
    px[3, 0] = 205
    return px


@pytest.fixture
def root(tmp_path, monkeypatch):
    maps = tmp_path / 'maps'
    maps.mkdir()
    monkeypatch.setenv('RACECAR_MAP_ROOT', str(maps))
    return maps


def saved_map(root: Path, name: str) -> Path:
    stem = write_map(root / name, name, room_pixels())
    for suffix in ('.posegraph', '.data'):
        (root / name / f'{name}{suffix}').write_text('x')
    return stem


class TestMapsFromDisk:
    def test_occupancy_from_pixels(self, mv):
        grid = mv.occupancy_from_pixels(room_pixels().astype(float), {})
        assert grid[0].tolist() == [100] * 5
        assert grid[3, 0] == -1 and grid[3, 1] == 0

    def test_read_saved_flips_to_map_rows(self, mv, tmp_path):
        info, grid = mv.read_saved(write_map(tmp_path, 'room', room_pixels()))
        assert info == {'width': 5, 'height': 4, 'resolution': 0.05, 'origin': [-1.0, -2.0]}
        assert grid[-1].tolist() == [100] * 5  # the top image row is the last map row
        assert grid[0, 0] == -1
        assert mv.read_saved(tmp_path / 'missing') is None

    def test_saved_stem_prefers_saved_then_autosave(self, mv, root):
        assert mv.saved_stem('none') is None
        saved_map(root, 'a')
        assert mv.saved_stem('a') == root / 'a' / 'a'
        auto = root / 'b' / au.AUTOSAVE_DIR
        write_map(auto, 'b', room_pixels())
        for suffix in ('.posegraph', '.data'):
            (auto / f'b{suffix}').write_text('x')
        assert mv.saved_stem('b') == auto / 'b'

    def test_thumbnail_png(self, mv, tmp_path):
        png = mv.thumbnail_png(write_map(tmp_path, 'room', room_pixels()), max_px=3)
        img = Image.open(io.BytesIO(png))
        assert img.format == 'PNG' and max(img.size) <= 3

    def test_thumbnail_colors_match_page(self, mv, tmp_path):
        png = mv.thumbnail_png(write_map(tmp_path, 'room', room_pixels()), max_px=1000)
        colors = {c for _, c in Image.open(io.BytesIO(png)).convert('RGB').getcolors()}
        assert colors <= set(mv.THUMB_RGB.values())
        page = (Path(mv.__file__).parent / 'mapview.html').read_text()
        for name, (r, g, b) in mv.THUMB_RGB.items():
            assert f'--map-{name}: #{r:02x}{g:02x}{b:02x};' in page


class TestLiveData:
    def test_scan_to_map_places_returns(self, mv):
        # Car at (1, 0) facing +y; laser 0.2 m ahead, facing aft. Beam 0 (the laser's +x)
        # points down -y from the laser at (1, 0.2): 1 m out lands at (1, -0.8).
        pts = mv.scan_to_map(
            [1.0, 0.1], 0.0, math.pi / 2, (1.0, 0.0, math.pi / 2), (0.2, 0.0, math.pi)
        )
        assert pts == [[pytest.approx(1.0), pytest.approx(-0.8)]]

    def test_trail_steps_ages_and_restarts(self, mv):
        t = mv.Trail(step_m=0.1, limit=3)
        for x in (0.0, 0.05, 0.2, 0.4, 0.6):
            t.add(x, 0.0)
        assert [p[0] for p in t.points] == [0.2, 0.4, 0.6] and t.first == 1
        assert t.since(3, t.id) == {'id': t.id, 'from': 3, 'points': [[0.6, 0.0]]}
        assert t.since(0, t.id)['from'] == 1  # aged out: from the oldest kept
        assert t.since(3, t.id + 5)['points'] == t.points  # another id: the whole trail
        t.restart()
        assert t.since(0, -1) == {'id': t.id, 'from': 0, 'points': []}


def test_cpu_meter_reads_busy_share(mv, monkeypatch):
    samples = iter([(100, 400), (160, 500)])  # (busy, total) jiffies
    monkeypatch.setattr(mv.sysinfo, 'read_cpu_times', lambda: next(samples))
    assert mv.CpuMeter().read() == pytest.approx(60.0)


class TestActions:
    @pytest.mark.parametrize(
        'req, argv',
        [
            ({'action': 'save'}, ['save']),
            ({'action': 'stop'}, ['stop']),
            ({'action': 'start', 'name': 'hall'}, ['start', 'hall']),
            (
                {'action': 'start', 'name': 'hall2', 'source': 'hall', 'pose': [1, -2, 0.5]},
                ['start', 'hall2', '--pose=1.000,-2.000,0.5000', '--from', 'hall'],
            ),
            ({'action': 'load', 'name': 'hall'}, ['load', 'hall', '--localizer', 'amcl']),
            (
                {'action': 'load', 'name': 'hall', 'search': True},
                ['load', 'hall', '--global', '--localizer', 'amcl'],
            ),
            ({'action': 'recover', 'name': 'hall'}, ['recover', 'hall']),
            ({'action': 'start', 'name': 'hall', 'replace': True}, ['start', 'hall', '--force']),
            (
                {
                    'action': 'start',
                    'name': 'hall2',
                    'source': 'hall',
                    'pose': [0, 0, 0],
                    'replace': True,
                },
                ['start', 'hall2', '--pose=0.000,0.000,0.0000', '--from', 'hall', '--force'],
            ),
        ],
    )
    def test_action_argv(self, mv, req, argv):
        assert mv.action_argv(req) == argv

    @pytest.mark.parametrize(
        'req',
        [
            {'action': 'rm'},
            {'action': 'start', 'name': '../x'},
            {'action': 'start', 'name': 'a', 'pose': [0, 0, 0]},
            {'action': 'load', 'name': 'a', 'pose': [0, 0, 0], 'search': True},
            {'action': 'load', 'name': 'a', 'localizer': 'other'},
            {'action': 'save', 'pose': [0, 0, 0]},
            {'action': 'load', 'name': 'a', 'replace': True},
            {'action': 'start', 'name': 'a', 'source': 'a', 'pose': [0, 0, 0], 'replace': True},
        ],
    )
    def test_action_argv_refuses(self, mv, req):
        with pytest.raises(ValueError):
            mv.action_argv(req)

    def test_job_runs_one_at_a_time(self, mv):
        code = 'import sys, time; print("hello", sys.argv[1:]); time.sleep(0.3); sys.exit(3)'
        job = mv.Job([sys.executable, '-c', code])
        assert job.start(['x'])
        assert not job.start(['y'])
        deadline = time.monotonic() + 5
        while job.state()['running'] and time.monotonic() < deadline:
            time.sleep(0.05)
        state = job.state()
        assert state['code'] == 3 and state['action'] == 'x'
        assert state['lines'] == ["hello ['x']"]
        link = job.link_state()
        assert link['id'] and link['client'] is None and link['result'] == 'failed'
        assert link['message'] == "hello ['x']"

    def test_job_as_a_simulator_reads_it(self, mv):
        job = mv.Job([sys.executable, '-c', 'import time; time.sleep(0.3)'])
        assert set(job.link_state().values()) == {None, False, ''}
        assert job.start(['save'], 'racecarsim')
        first = job.link_state()
        assert first['running'] and first['result'] is None
        assert (first['action'], first['client']) == ('save', 'racecarsim')
        deadline = time.monotonic() + 5
        while job.running and time.monotonic() < deadline:
            time.sleep(0.05)
        assert job.link_state()['result'] == 'ok' and job.link_state()['id'] == first['id']
        assert job.start(['stop']) and job.link_state()['id'] != first['id']


class FakeViewer:
    def __init__(self):
        self.touched = 0
        self.poses = []
        self.cleared = 0

    def clear_trail(self):
        self.cleared += 1

    def touch(self):
        self.touched += 1

    def car_info(self):
        return {'link_interface': '1.0', 'services': {'simlink': False}}

    def link_state(self):
        self.touch()
        return {'mode': 'mapping', 'link_clients': 1}

    def snapshot(self, trail_from, trail_id):
        return {'status': {'mode': 'localization'}, 'trail': {'from': trail_from, 'id': trail_id}}

    def map_payload(self):
        info = {'width': 2, 'height': 1, 'resolution': 0.05, 'origin': [0, 0], 'version': 4}
        return info, gzip.compress(bytes([0, 100]))

    def set_pose(self, x, y, yaw):
        self.poses.append((x, y, yaw))

    def find_me(self):
        return True, 'searching the whole map; drive slowly'

    def set_cmd(self, fwd, turn):
        self.cmd = (fwd, turn)

    def can_drive(self):
        return False


class BusyJob:
    def start(self, argv):
        self.argv = argv
        return argv[0] != 'save'

    def state(self):
        return {'running': False}

    def link_state(self):
        return {'running': False, 'action': None, 'client': None, 'started': None, 'result': None}


@pytest.fixture
def server(mv, root):
    mv.Handler.viewer = FakeViewer()
    mv.Handler.job = BusyJob()
    mv.Handler.checks = BusyJob()
    mv.Handler.link = mv.link_api.LinkApi(mv.Handler.viewer, mv.Handler.job)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), mv.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv
    srv.shutdown()
    srv.server_close()


def request(srv, method, path, body=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
    conn.request(method, path, body=None if body is None else json.dumps(body))
    res = conn.getresponse()
    data = res.read()
    conn.close()
    return res, data


class TestHttp:
    def test_page(self, server):
        res, data = request(server, 'GET', '/')
        assert res.status == 200 and b'<canvas' in data

    def test_state_touches_viewer(self, mv, server):
        res, data = request(server, 'GET', '/api/state?trail_from=7&trail_id=2')
        state = json.loads(data)
        assert state['trail'] == {'from': 7, 'id': 2} and state['job'] == {'running': False}
        assert mv.Handler.viewer.touched == 1

    def test_map_is_gzip_with_info(self, server):
        res, data = request(server, 'GET', '/api/map')
        assert res.getheader('Content-Encoding') == 'gzip'
        assert json.loads(res.getheader('X-Map-Info'))['version'] == 4
        assert gzip.decompress(data) == bytes([0, 100])

    def test_maps_thumb_and_saved(self, server, root):
        saved_map(root, 'hall')
        res, data = request(server, 'GET', '/api/maps')
        assert [m['name'] for m in json.loads(data)['maps']] == ['hall']
        res, data = request(server, 'GET', '/api/thumb?name=hall')
        assert res.status == 200 and data[:4] == b'\x89PNG'
        res, data = request(server, 'GET', '/api/saved?name=hall')
        info = json.loads(res.getheader('X-Map-Info'))
        assert info['name'] == 'hall' and len(gzip.decompress(data)) == 20
        assert request(server, 'GET', '/api/thumb?name=../etc')[0].status == 404
        assert request(server, 'GET', '/api/saved?name=none')[0].status == 404

    def test_action_validates_and_reports_busy(self, server):
        res, data = request(server, 'POST', '/api/action', {'action': 'load', 'name': 'hall'})
        assert res.status == 200 and json.loads(data)['argv'][:2] == ['load', 'hall']
        res, _ = request(server, 'POST', '/api/action', {'action': 'save'})
        assert res.status == 409
        res, data = request(server, 'POST', '/api/action', {'action': 'rm'})
        assert res.status == 400 and json.loads(data)['message'] == 'Reload the page.'
        res, data = request(server, 'POST', '/api/action', {'action': 'start', 'name': 'a b'})
        assert json.loads(data)['message'] == 'Map names use letters, digits, - and _.'

    def test_pose_and_find(self, mv, server):
        res, _ = request(server, 'POST', '/api/pose', {'x': 1, 'y': 2, 'yaw': 0.5})
        assert res.status == 200 and mv.Handler.viewer.poses == [(1.0, 2.0, 0.5)]
        res, _ = request(server, 'POST', '/api/pose', {'x': 1})
        assert res.status == 400
        res, data = request(server, 'POST', '/api/find', {})
        assert json.loads(data)['ok'] is True

    def test_driving_apps(self, mv, server, monkeypatch):
        monkeypatch.setattr(mv.mc, 'running_driving_apps', lambda: ['Web Teleop'])
        res, data = request(server, 'GET', '/api/driving')
        assert json.loads(data) == {'apps': ['Web Teleop']}

    def test_clear_trail(self, mv, server):
        res, _ = request(server, 'POST', '/api/trail/clear', {})
        assert res.status == 200 and mv.Handler.viewer.cleared == 1

    def test_link_info_answers_while_the_link_is_off(self, mv, server, monkeypatch):
        monkeypatch.setattr(mv.simlink, 'link_on', lambda: False)
        res, data = request(server, 'GET', '/api/v1/info')
        assert res.status == 200 and json.loads(data)['services']['simlink'] is False

    def test_only_the_mapper_answers_a_simulator(self, mv, server, monkeypatch):
        monkeypatch.setattr(mv.Handler, 'link', None)
        assert request(server, 'GET', '/api/v1/info')[0].status == 404
        assert request(server, 'POST', '/api/v1/action', {})[0].status == 404

    def test_link_state_needs_the_link(self, mv, server, monkeypatch):
        monkeypatch.setattr(mv.simlink, 'link_on', lambda: False)
        res, data = request(server, 'GET', '/api/v1/state')
        assert res.status == 503
        assert json.loads(data) == {
            'ok': False,
            'reason': 'link_off',
            'message': 'Sim Link is off',
        }
        assert mv.Handler.viewer.touched == 0
        monkeypatch.setattr(mv.simlink, 'link_on', lambda: True)
        res, data = request(server, 'GET', '/api/v1/state')
        state = json.loads(data)
        assert res.status == 200 and state['mode'] == 'mapping'

    def test_unknown_path(self, server):
        assert request(server, 'GET', '/nope')[0].status == 404
        assert request(server, 'POST', '/nope', {})[0].status == 404


def test_link_mode_is_off_without_the_autonomy_service(mv):
    publishers = 0
    viewer = mv.Viewer.__new__(mv.Viewer)
    viewer._lock = threading.Lock()
    viewer.gate = mv.webui.IdleGate(10.0)
    viewer.node = SimpleNamespace(count_publishers=lambda _topic: publishers)
    viewer.link_clients = 1
    viewer.status, viewer.pose = {'mode': 'mapping', 'map': 'lab', 'localized': 'true'}, (1, 2, 0)
    state = viewer.link_state()
    assert (state['mode'], state['map'], state['pose']) == ('off', None, None)
    assert state['localized'] is False
    publishers = 1
    assert viewer.link_state()['mode'] == 'mapping' and viewer.link_state()['map'] == 'lab'
    viewer.status = {}
    assert viewer.link_state()['mode'] is None


def test_job_result_for_a_simulator(mv):
    job = mv.Job(['true'])
    assert job.link_state()['action'] is None and job.link_state()['result'] is None
    job.argv, job.running, job.started = ['save'], True, 5.0
    assert job.link_state() == {
        'id': None, 'running': True, 'action': 'save', 'client': None, 'started': 5.0,
        'result': None, 'message': '',
    }  # fmt: skip
    job.running, job.code = False, 0
    assert job.link_state()['result'] == 'ok'
    job.code = 1
    assert job.link_state()['result'] == 'failed'


def test_viewer_subscribes_only_while_polled(mv, monkeypatch):
    import rclpy

    monkeypatch.setenv('ROS_DOMAIN_ID', '91')  # away from a running car
    monkeypatch.setattr(mv, 'IDLE_SEC', 0.5)
    monkeypatch.setattr(mv.sysinfo, 'read_throttled', lambda: (0, []))
    rclpy.init()
    try:
        viewer = mv.Viewer()
        assert not viewer.active and viewer.node.get_subscriptions_info_by_topic('/map') == []
        viewer.touch()
        assert viewer.active
        topics = {name for name, _ in viewer.node.get_topic_names_and_types()}
        assert {'/autonomy/status', '/autonomy/pose', '/map', '/scan'} <= topics
        deadline = time.monotonic() + 5
        while viewer.active and time.monotonic() < deadline:
            time.sleep(0.1)
        assert not viewer.active
        viewer.shutdown()
    finally:
        rclpy.try_shutdown()


class TestDriveAndChecks:
    def test_axis(self, mv):
        assert mv.axis(0.5) == 0.5 and mv.axis(7) == 1.0 and mv.axis(-3) == -1.0
        assert mv.axis('x') == 0.0 and mv.axis(float('nan')) == 0.0

    def test_drive_command(self, mv, monkeypatch):
        viewer = mv.Viewer.__new__(mv.Viewer)
        viewer._lock = threading.Lock()
        viewer.gate = mv.webui.IdleGate(10.0)
        viewer.status = {'mode': 'off'}
        viewer.cmd = {'fwd': 0.0, 'turn': 0.0, 'stamp': 0.0}
        viewer.set_cmd(0.5, -0.25, now=100.0)
        assert viewer.drive_command(100.1) is None  # no page open
        viewer.gate.touch()
        assert viewer.drive_command(100.1) is None  # not mapping
        viewer.status = {'mode': 'mapping'}
        assert viewer.drive_command(100.1) == (0.5, -0.25)
        assert viewer.drive_command(100.0 + mv.CMD_TIMEOUT_SEC + 0.1) == (0.0, 0.0)
        # An open page that stopped driving goes quiet, leaving /drive to Nav2.
        assert viewer.drive_command(100.0 + mv.CMD_TIMEOUT_SEC + mv.STOP_SEC + 0.1) is None
        assert viewer.can_drive()

    def test_idle_page_never_publishes(self, mv):
        viewer = mv.Viewer.__new__(mv.Viewer)
        viewer._lock = threading.Lock()
        viewer.gate = mv.webui.IdleGate(10.0)
        viewer.gate.touch()
        viewer.status = {'mode': 'localization'}
        viewer.cmd = {'fwd': 0.0, 'turn': 0.0, 'stamp': 0.0}
        assert viewer.drive_command(500.0) is None

    def test_cmd_route_and_origin(self, mv, server):
        conn = http.client.HTTPConnection('127.0.0.1', server.server_address[1], timeout=5)
        conn.request('POST', '/cmd', body=json.dumps({'fwd': 1, 'turn': 0}),
                     headers={'Origin': 'http://evil.example'})  # fmt: skip
        res = conn.getresponse()
        res.read()
        assert res.status == 403
        res, data = request(server, 'POST', '/cmd', {'fwd': 0.3, 'turn': 0.1})
        assert res.status == 200 and json.loads(data) == {'ok': True, 'drive': False}
        assert mv.Handler.viewer.cmd == (0.3, 0.1)

    def test_checks_routes(self, mv, server, monkeypatch):
        monkeypatch.setattr(mv, 'checks_view', lambda: {'passed': True, 'rows': []})

        class Checks:
            started = 0

            def start(self, argv):
                self.started += 1
                return True

            def state(self):
                return {'running': False}

        monkeypatch.setattr(mv.Handler, 'checks', Checks())
        res, data = request(server, 'GET', '/api/checks')
        assert json.loads(data)['passed'] is True
        res, data = request(server, 'POST', '/api/checks/run', {})
        assert res.status == 200 and mv.Handler.checks.started == 1

    def test_unit_lets_a_recording_outlive_the_page(self):
        scripts = Path(__file__).resolve().parent.parent / 'scripts'
        assert 'KillMode=process' in (scripts / 'racecar-mapview.service').read_text()

    def test_page_has_the_gate_and_drive_panel(self):
        page = (Path(__file__).resolve().parent.parent / 'scripts' / 'mapview.html').read_text()
        assert "'To start mapping, run checks first'" in page
        assert 'ui/override.js' in page and "confirm('Turn on safety override?')" in page
        assert page.index('id="override"') < page.index('id="more"')
        assert "key: 'rcn-mapper-camera'" in page and 'id="override-slot"' in page
        assert 'Run checks' in page and 'id="drivebox"' in page and 'ui/joystick.js' in page
        assert 'drivenote' not in page
