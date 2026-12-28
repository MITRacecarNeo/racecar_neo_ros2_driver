"""/api/v1 for a simulator: recordings, packages, maps, and map and recording commands."""

import hashlib
import http.client
from http.server import ThreadingHTTPServer
import io
import json
import threading
import time
from types import SimpleNamespace
import zipfile

from conftest import load_script
import pytest
from racecar_neo_ros2_driver import autonomy as au, drive_lease, record_lease
from test_bag_review import write_bag
from test_map_control import autosave, saved_map

pytest.importorskip('rosbag2_py')
rl = load_script('racecar_log')
mc = load_script('map_control')
lp = load_script('link_package')
la = load_script('link_api')
webui = load_script('webui')

START = {'action': 'start', 'name': 'room', 'client': 'racecarsim', 'confirm': True}


class FakeViewer:
    def car_info(self):
        return {'link_interface': '1.1'}

    def link_state(self):
        return {'mode': 'mapping'}


class FakeJob:
    def __init__(self):
        self.running, self.id, self.calls = False, None, []

    def start(self, argv, client=None):
        self.calls.append((argv, client))
        self.id = f'j{len(self.calls)}'
        return True

    def link_state(self):
        return {'id': self.id, 'running': self.running}


@pytest.fixture
def car(tmp_path, monkeypatch):
    """Set up an idle car with the link on and its folders under tmp_path."""
    maps, bags, run = (tmp_path / d for d in ('maps', 'bags', 'run'))
    for folder in (maps, bags, run):
        folder.mkdir()
    monkeypatch.setenv('RACECAR_MAP_ROOT', str(maps))
    monkeypatch.setenv('RACECAR_LOG_DIR', str(bags))
    monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(run))
    monkeypatch.setenv(mc.MODE_FILE_ENV, str(tmp_path / 'autonomy.conf'))
    state = SimpleNamespace(maps=maps, bags=bags, link=True, autonomy=False, apps=[],
                            job=FakeJob())  # fmt: skip
    monkeypatch.setattr(la.simlink, 'link_on', lambda: state.link)
    monkeypatch.setattr(mc, 'unit_running', lambda: state.autonomy)
    monkeypatch.setattr(mc, 'running_driving_apps', lambda: state.apps)
    monkeypatch.setattr(la.bag_api, 'BAGS_CACHE_SEC', 0.0)
    monkeypatch.setattr(rl, 'min_free_bytes', lambda: 0.0)
    return state


@pytest.fixture
def server(car, tmp_path):
    api = la.LinkApi(FakeViewer(), car.job)
    api.packages = lp.Packages(tmp_path / 'cache')
    (tmp_path / 'cache').mkdir()

    class Handler(webui.AppHandler):
        def do_GET(self):  # noqa: N802
            api.get(self, self.path)

        def do_POST(self):  # noqa: N802
            api.post(self, self.path)

    srv = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    srv.api = api
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv
    srv.shutdown()
    srv.server_close()


def ask(srv, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=10)
    text = json.dumps(body) if isinstance(body, dict) else body
    conn.request(method, '/api/v1/' + path, body=text, headers=headers or {})
    res = conn.getresponse()
    data = res.read()
    conn.close()
    return res, data


def get(srv, path, **headers):
    return ask(srv, 'GET', path, headers=headers)


def refused(answer, status, reason):
    res, data = answer
    found = json.loads(data)
    assert (res.status, found['reason']) == (status, reason), found
    assert found['ok'] is False and found['message']
    return found['message']


def mapping(car, mode='mapping'):
    mc.write_mode_file({'AUTONOMY_MODE': mode, 'AUTONOMY_MAP': 'hall', 'AUTONOMY_SESSION': 's'})
    car.autonomy = True


class TestLinkOff:
    @pytest.mark.parametrize('path', ['state', 'maps', 'maps/a', 'recordings', 'nope'])
    def test_only_info_answers(self, server, car, path):
        car.link = False
        assert get(server, 'info')[0].status == 200
        refused(get(server, path), 503, 'link_off')

    @pytest.mark.parametrize('path', ['action', 'recording'])
    def test_no_command_runs(self, server, car, path):
        car.link = False
        refused(ask(server, 'POST', path, START), 503, 'link_off')
        assert car.job.calls == []


class TestAction:
    def test_start(self, server, car):
        res, data = ask(server, 'POST', 'action', START)
        assert res.status == 200 and json.loads(data) == {'ok': True, 'job': 'j1'}
        assert car.job.calls == [(['start', 'room', '--if-idle'], 'racecarsim')]
        ask(server, 'POST', 'action', {**START, 'record': 'session'})
        assert car.job.calls[1][0] == ['start', 'room', '--if-idle', '--record']

    def test_its_arguments_are_the_map_command_s(self, server, car):
        ask(server, 'POST', 'action', {**START, 'record': 'session'})
        args = load_script('racecar_map').parser().parse_args(car.job.calls[0][0])
        assert args.record and args.if_idle and not args.force and args.source is None

    @pytest.mark.parametrize(
        'change',
        [
            {'action': 'load'},
            {'action': 'recover'},
            {'action': None},
            {'from': 'other'},
            {'pose': [0, 0, 0]},
            {'replace': True},
            {'record': 'rgbd'},
            {'name': '../x'},
            {'name': 'replaced'},
            {'name': '--force'},
            {'name': 7},
            {'confirm': 'yes'},
            {'confirm': None},
            {'client': ''},
        ],
    )
    def test_invalid(self, server, car, change):
        refused(ask(server, 'POST', 'action', {**START, **change}), 400, 'invalid')
        assert car.job.calls == []

    def test_not_json(self, server):
        refused(ask(server, 'POST', 'action', '[1]'), 400, 'invalid')
        refused(ask(server, 'POST', 'action', '{'), 400, 'invalid')

    def test_busy(self, server, car):
        car.job.running = True
        refused(ask(server, 'POST', 'action', START), 409, 'busy')

    def test_existing_map(self, server, car):
        saved_map(car.maps, 'room')
        refused(ask(server, 'POST', 'action', START), 409, 'exists')

    @pytest.mark.parametrize('mode', ['mapping', 'localization'])
    def test_autonomy_in_use(self, server, car, mode):
        mapping(car, mode)
        message = refused(ask(server, 'POST', 'action', START), 409, 'in_use')
        assert message.lower() == f'{mode} is running'

    def test_driving(self, server, car):
        car.apps = ['Web Teleop']
        message = refused(ask(server, 'POST', 'action', START), 409, 'driving')
        assert message == 'Web Teleop is driving'
        car.apps = []
        lease = drive_lease.DriveLease('program:x', 'A program')
        assert lease.take()
        refused(ask(server, 'POST', 'action', START), 409, 'driving')
        lease.release()
        assert ask(server, 'POST', 'action', START)[0].status == 200

    @pytest.mark.parametrize('action', ['save', 'stop'])
    def test_save_and_stop_a_mapping_run_only(self, server, car, action):
        body = {'action': action, 'client': 'racecarsim', 'confirm': True}
        refused(ask(server, 'POST', 'action', body), 409, 'not_mapping')
        mapping(car, 'localization')
        refused(ask(server, 'POST', 'action', body), 409, 'not_mapping')
        assert car.job.calls == []
        mapping(car)
        assert ask(server, 'POST', 'action', body)[0].status == 200
        assert car.job.calls == [([action], 'racecarsim')]


class TestRecording:
    @pytest.fixture
    def log(self, monkeypatch):
        calls = SimpleNamespace(args=[], code=0, output='', state=None, after=None)

        def run(*args, timeout):
            calls.args.append(args)
            calls.state = calls.after
            return calls.code, calls.output

        monkeypatch.setattr(la.bag_api, 'run_log', run)
        monkeypatch.setattr(rl, 'active_state', lambda: calls.state)
        return calls

    def test_start(self, server, log):
        log.after = {'name': '20261228_a', 'bag': '/b/a'}
        body = {'action': 'start', 'name': 'lap/1', 'notes': '--force', 'client': 'sim'}
        res, data = ask(server, 'POST', 'recording', body)
        assert json.loads(data) == {'ok': True, 'name': '20261228_a'}
        ((*argv,),) = log.args
        args = rl.build_parser().parse_args(argv)
        assert args.test_name == 'lap-1' and args.notes == '--force' and not args.force
        assert args.groups == ['link'] and args.owner == 'simlink'

    def test_start_while_something_records(self, server, log):
        held = record_lease.lease('calibration', 'steer')
        assert held.take()
        body = {'action': 'start', 'client': 'sim'}
        message = refused(ask(server, 'POST', 'recording', body), 409, 'recording')
        assert message == 'Recording by Calibration' and log.args == []

    def test_a_full_drive(self, server, log):
        log.code, log.output = 1, 'not enough free space: 1 GB free'
        body = {'action': 'start', 'client': 'sim'}
        refused(ask(server, 'POST', 'recording', body), 507, 'storage')

    @pytest.mark.parametrize('owner,ok', [('cli', True), ('mapper', True), ('capture', True),
                                          ('simlink', True), ('planner', False)])  # fmt: skip
    def test_stop(self, server, log, owner, ok):
        log.state = {'name': 'a', 'bag': '/b/a', 'owner': owner}
        answer = ask(server, 'POST', 'recording', {'action': 'stop', 'client': 'sim'})
        if ok:
            assert json.loads(answer[1]) == {'ok': True, 'name': 'a'} and log.args == [('stop',)]
        else:
            assert refused(answer, 409, 'in_use') == 'Recording by Planner' and log.args == []

    def test_a_calibration_recording_is_not_stopped(self, server, log):
        assert record_lease.lease('calibration', 'steer').take()
        body = {'action': 'stop', 'client': 'sim'}
        refused(ask(server, 'POST', 'recording', body), 409, 'in_use')

    def test_stop_with_nothing_recording(self, server, log):
        res, data = ask(server, 'POST', 'recording', {'action': 'stop', 'client': 'sim'})
        assert json.loads(data) == {'ok': True, 'name': None}

    def test_invalid(self, server, log):
        refused(ask(server, 'POST', 'recording', {'action': 'start'}), 400, 'invalid')
        body = {'action': 'delete', 'client': 'sim'}
        refused(ask(server, 'POST', 'recording', body), 400, 'invalid')

    def test_state_shows_it(self, server, car, log):
        found = json.loads(get(server, 'state')[1])
        assert found['recording'] is None and found['job']['running'] is False
        (car.bags / 'a').mkdir()
        log.state = {'name': 'a', 'bag': str(car.bags / 'a'), 'owner': 'mapper',
                     'started': time.time() - 5, 'topics': ['/scan']}  # fmt: skip
        found = json.loads(get(server, 'state')[1])['recording']
        assert set(found) == {'name', 'by', 'elapsed_s', 'size_bytes', 'topics'}
        assert (found['name'], found['by'], found['topics']) == ('a', 'Mapper', ['/scan'])
        assert found['elapsed_s'] == pytest.approx(5, abs=1)


class TestMaps:
    def test_list_and_details(self, server, car):
        saved_map(car.maps, 'room', session='20261228-000421', driver_version='0.9.4')
        (car.maps / 'room' / 'room.pgm').write_bytes(b'P5\n200 100\n255\n')
        (car.maps / 'room' / 'room.yaml').write_text('resolution: 0.05\n')
        autosave(car.maps, 'draft')
        bag = car.bags / '20261228_000421_map_room'
        bag.mkdir()
        rl.update_recording(bag, mapping_session='20261228-000421')
        cut = car.bags / '20261228_000421_map_room-trim-1'
        cut.mkdir()
        rl.update_recording(cut, mapping_session='20261228-000421', source=bag.name)
        draft, room = json.loads(get(server, 'maps')[1])['maps']
        assert draft['name'] == 'draft' and not draft['saved'] and draft['autosave']
        assert draft['recording'] is None
        created = room.pop('created')
        assert created.startswith('2026-12-28T00:04:21') and created[19] in '+-'
        assert room == {
            'name': 'room', 'saved': True, 'autosave': False, 'size_m': [10.0, 5.0],
            'resolution': 0.05, 'driver_version': '0.9.4', 'session': False, 'rgbd': False,
            'recording': bag.name,
        }  # fmt: skip
        one = json.loads(get(server, 'maps/room')[1])
        assert one['meta']['session'] == '20261228-000421' and one['name'] == 'room'

    def test_files(self, server, car):
        folder = saved_map(car.maps, 'room')
        (folder / au.LAST_POSE_FILE).write_text('x: 1\n')
        for file in ('room.pgm', 'room.yaml', 'meta.yaml', 'last_pose.yaml'):
            res, data = get(server, f'maps/room/files/{file}')
            assert res.status == 200 and data == (folder / file).read_bytes()
            assert res.getheader('X-Content-SHA256') == hashlib.sha256(data).hexdigest()
        res, data = get(server, 'maps/room/files/last_pose.yaml', Range='bytes=2-')
        assert res.status == 206 and data == b' 1\n'

    def test_an_unsaved_map_gives_its_autosave(self, server, car):
        autosave(car.maps, 'draft')
        assert get(server, 'maps/draft/files/draft.pgm')[1] == b'auto'

    @pytest.mark.parametrize(
        'path',
        [
            'maps/none',
            'maps/..',
            'maps/%2e%2e/files/meta.yaml',
            'maps/room/files/room.posegraph',
            'maps/room/files/..%2f..%2fsecret',
            'maps/room/files/autosave',
            'maps/room/files/last_pose.yaml',
            'maps/room/other',
        ],
    )
    def test_nothing_else_is_served(self, server, car, path):
        saved_map(car.maps, 'room')
        (car.maps / 'secret').write_text('no')
        refused(get(server, path), 404, 'not_found')


def package(srv, name, tries=150):
    """Ask for a package until it is built; return the last answer."""
    for _ in range(tries):
        res, data = get(srv, f'recordings/{name}/package')
        if res.status != 409 or json.loads(data)['reason'] != 'building':
            break
        time.sleep(0.1)
    return res, data


class TestRecordings:
    NAME = '20261215_100000_run'

    @pytest.fixture
    def bag(self, car):
        return write_bag(car.bags / self.NAME)

    def test_list(self, server, car, bag):
        write_bag(car.bags / '20261216_100000_mission_a')
        (car.bags / '20261216_100000_mission_a' / 'events.jsonl').write_text('')
        (car.bags / '.hidden').mkdir()
        rl.update_recording(bag, notes='lap', surface='tile', map='room')
        first, second = json.loads(get(server, 'recordings')[1])['recordings']
        assert first['name'] == '20261216_100000_mission_a'
        start = second.pop('start')
        assert start[10] == 'T' and start[-6] in '+-'
        assert second.pop('size_bytes') > 0 and second.pop('duration_s') == pytest.approx(5.9)
        assert second == {
            'name': self.NAME, 'kind': 'recording', 'map': 'room', 'notes': 'lap',
            'surface': 'tile',
            'package': {'state': 'none', 'progress': None, 'size_bytes': None, 'sha256': None},
        }  # fmt: skip

    def test_package(self, server, bag):
        refused(get(server, f'recordings/{self.NAME}/package'), 409, 'building')
        row = json.loads(get(server, 'recordings')[1])['recordings'][0]['package']
        assert row['state'] == 'building' and 0 <= row['progress'] <= 1
        res, data = package(server, self.NAME)
        assert res.status == 200, data
        sha = hashlib.sha256(data).hexdigest()
        assert res.getheader('X-Content-SHA256') == sha
        doc = json.loads(zipfile.ZipFile(io.BytesIO(data)).read('manifest.json'))
        assert doc['recording']['name'] == self.NAME
        row = json.loads(get(server, 'recordings')[1])['recordings'][0]['package']
        assert row == {'state': 'ready', 'progress': 1.0, 'size_bytes': len(data), 'sha256': sha}
        path = f'recordings/{self.NAME}/package'
        res, rest = get(server, path, Range='bytes=1000-')
        assert res.status == 206 and rest == data[1000:]
        assert get(server, path, Range=f'bytes={len(data)}-')[0].status == 416

        # Gone from the cache: built again to the same bytes.
        for file in server.api.packages.folder.iterdir():
            file.unlink()
        res, again = package(server, self.NAME)
        assert res.getheader('X-Content-SHA256') == sha and again == data

        # New notes make a new package.
        rl.update_recording(bag, notes='second look')
        refused(get(server, path), 409, 'building')
        res, data = package(server, self.NAME)
        assert res.status == 200 and res.getheader('X-Content-SHA256') != sha

    def test_still_recording(self, server, bag):
        assert record_lease.lease('cli', self.NAME).take()
        refused(get(server, f'recordings/{self.NAME}/package'), 409, 'recording')

    @pytest.mark.parametrize('name', ['none', '..', '.hidden', '%2e%2e%2fmaps', 'a%20b'])
    def test_other_names(self, server, car, name):
        (car.bags / '.hidden').mkdir()
        refused(get(server, f'recordings/{name}/package'), 404, 'not_found')

    def test_an_unreadable_recording_says_so_and_can_be_tried_again(self, server, car):
        (car.bags / 'broken').mkdir()
        res, data = package(server, 'broken')
        assert res.status in (400, 500) and json.loads(data)['ok'] is False
        refused(get(server, 'recordings/broken/package'), 409, 'building')


class TestPackages:
    def test_no_space(self, car, tmp_path, monkeypatch, capsys):
        bag = write_bag(car.bags / 'a')
        monkeypatch.setattr(rl, 'min_free_bytes', lambda: 1e18)
        assert lp.build(bag, tmp_path) == lp.EXIT_NO_SPACE
        assert capsys.readouterr().out.strip() == lp.NO_SPACE
        assert not list(tmp_path.glob('a.*'))

    def test_the_newest_are_kept(self, tmp_path):
        import os

        for k in range(5):
            for suffix in ('zip', 'json'):
                (tmp_path / f'b{k}.{suffix}').write_text('{}')
            os.utime(tmp_path / f'b{k}.zip', (1000 + k, 1000 + k))
        lp.prune(tmp_path)
        assert sorted(p.name for p in tmp_path.iterdir()) == [
            'b2.json', 'b2.zip', 'b3.json', 'b3.zip', 'b4.json', 'b4.zip']  # fmt: skip
