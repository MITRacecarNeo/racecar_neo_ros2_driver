"""
Path, log, program files and routes of the Modules page.

Runs without a ROS graph; test_modulekit.py covers the drive loop.
"""

import gzip
import http.client
import json
import math
from pathlib import Path
import re
import threading
from types import SimpleNamespace

from conftest import load_dashboard
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import pytest
from racecar_neo_ros2_driver.module_program import checked, ModuleError, SUFFIX
from racecar_neo_ros2_driver.step_runner import DONE, PAUSED, RUNNING, STOPPED
from sensor_msgs.msg import LaserScan
from test_module_code import steps
from test_module_program import program, state, when

f = load_dashboard('modules')
HTML = (Path(f.__file__).parent / 'modules.html').read_text()
SHIPPED = 'Stop and Go'
TWO = program(
    state('a', 'wall_follow', when('time', 'b', seconds=1), name='Walls'),
    state('b', 'stop', when('time', 'c', seconds=1), name='Wait'),
    state('c', 'end'),
)


@pytest.fixture(autouse=True)
def folders(monkeypatch, tmp_path):
    monkeypatch.setattr(f.LOG, 'dir', tmp_path / 'logs')
    monkeypatch.setattr(f, 'programs_dir', lambda: tmp_path)
    f._marks.clear()
    f.LOG.rows.clear()
    return tmp_path


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(f.modulekit.Node, '__init__', lambda self, name: None)
    publisher = SimpleNamespace(publish=lambda msg: None)
    for name, made in (
        ('create_publisher', lambda self, *a: publisher),
        ('create_subscription', lambda self, kind, topic, *a: topic),
        ('destroy_subscription', lambda self, topic: None),
        ('create_timer', lambda self, *a: None),
    ):
        monkeypatch.setattr(f.ModulesNode, name, made, raising=False)
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(f.modulekit.time, 'monotonic', lambda: clock.now)
    n = f.ModulesNode()
    n.clock, n.x = clock, 0.0
    return n


def drive(node, seconds, source='autonomy', page=True, mps=0.6):
    """Run the loop, the car moving ahead whenever it is told to."""
    for _ in range(round(seconds * 30)):
        node.clock.now += 1 / 30
        if page:
            node.page_at = node.clock.now
        sent = getattr(node, 'sent', (0.0, 0.0))[0]
        node.x += mps / 30 if sent else 0.0
        odom = Odometry()
        odom.pose.pose.position.x, odom.pose.pose.orientation.w = node.x, 1.0
        odom.twist.twist.linear.x = mps if sent else 0.0
        node._odom_cb(odom)
        scan = LaserScan(angle_min=-math.pi, angle_increment=math.tau / 360, range_max=12.0)
        scan.range_min, scan.ranges = 0.05, [3.0] * 360
        node._scan_cb(scan)
        node._mux_cb(SimpleNamespace(data=json.dumps({'source': source})))
        node.sent = node.step(node.clock.now)


class TestRun:
    def play(self, node, what=TWO):
        drive(node, 0.1)
        assert node.play(what) == ''

    def test_path_and_a_mark_where_each_state_began(self, node):
        self.play(node)
        drive(node, 1.5)
        shown = node.shown()
        assert shown['state'] == RUNNING and shown['running'] == 'b'
        assert [m[2] for m in shown['entered']] == ['a', 'b']
        assert shown['entered'][0][:2] == [0, 0]
        assert shown['entered'][1][0] == pytest.approx(0.6, abs=0.05)
        assert shown['pose'][0] == pytest.approx(node.x, abs=0.05) and len(shown['path']) > 2
        assert shown['held'] == pytest.approx(0.5, abs=0.1)
        json.dumps(shown)
        drive(node, 1)
        assert node.shown()['state'] == DONE and node.shown()['held'] is None

    def test_no_setpoint_while_the_car_is_held(self, node):
        self.play(node)
        drive(node, 0.5)
        assert node.shown()['setpoint'] > 0
        drive(node, 0.1, source='manual')
        assert node.shown()['state'] == PAUSED and node.shown()['setpoint'] == 0

    def test_closed_page_ends_the_run(self, node):
        self.play(node, program(state('a', 'wall_follow')))
        drive(node, 0.5)
        drive(node, f.PAGE_GONE_SEC + 0.2, page=False)
        shown = node.shown()
        assert (shown['state'], shown['message']) == (STOPPED, 'No page was open.')

    def test_reset_clears_the_run_and_play_counts_up(self, node):
        self.play(node)
        drive(node, 0.5)
        node.stop()
        assert node.shown()['path'] and node.shown()['number'] == 1
        node.reset()
        shown = node.shown()
        assert (shown['path'], shown['pose'], shown['entered']) == (None, None, [])
        assert shown['running'] is None and shown['switches'] == []
        self.play(node)
        assert node.shown()['number'] == 2

    def test_play_after_a_pause_keeps_the_path(self, node):
        self.play(node)
        drive(node, 0.5)
        node.pause()
        assert node.play(TWO) == ''
        drive(node, 0.1)
        assert node.shown()['number'] == 1 and node.shown()['pose'][0] > 0.2

    def test_log_rows_match_the_header(self, node):
        self.play(node)
        drive(node, 1.5)
        rows = [r.strip().split(',') for r in f.LOG.rows]
        assert rows and {len(r) for r in rows} == {len(f.LOG.header.strip().split(','))}
        assert {r[1] for r in rows} == {'1', '2'}  # the states' places in the program

    def test_sensors_are_dropped_after_the_run(self, node):
        node.listen({'lidar'})
        self.play(node)
        drive(node, 3)
        assert node._subs
        drive(node, f.LISTEN_SEC + 0.5)
        assert not node._subs


class TestDisplay:
    def show(self, node, kind, module, **more):
        return node.show(kind, state('a', module, **more), 0.25)['key']

    def test_sensors_only_while_the_display_asks(self, node):
        drive(node, 0.1)
        key = self.show(node, 'camera', 'line_follow')
        drive(node, 0.1)
        assert not node._subs  # nothing asked for the picture yet
        node.view_of(key)
        drive(node, 0.1)
        assert set(node._subs) == {'camera'}
        node.view_of(self.show(node, 'lidar', 'wall_follow'))
        drive(node, 1)
        assert set(node._subs) == {'camera', 'lidar'}
        drive(node, f.VIEW_SEC)
        assert not node._subs

    def test_a_run_keeps_its_sensors_beside_the_display(self, node):
        node.listen({'lidar'})
        drive(node, 0.1)
        assert node.play(TWO) == ''
        node.view_of(self.show(node, 'camera', 'line_follow'))
        drive(node, 0.5)
        assert set(node._subs) == {'camera', 'lidar'}
        drive(node, 0.5 + f.VIEW_SEC)
        assert set(node._subs) == {'lidar'}

    def test_only_the_newest_views_are_kept(self, node):
        keys = [self.show(node, 'camera', 'line_follow', speed=n) for n in range(20)]
        assert len(node._views) == f.MAX_VIEWS
        assert node.view_of(keys[0]) is None and node.view_of(keys[-1]) is not None

    def test_steps_and_the_one_being_run(self, node):
        given = steps((1, 0.5, 0), (1, 1, 1))
        rows = node.show('steps', state('a', 'instruction_follow', settings=given), 0.5)['steps']
        assert [r['time'] for r in rows] == [1, 1] and rows[1]['mps'] > rows[0]['mps']
        drive(node, 0.1)
        run = program(
            state('a', 'instruction_follow', when('finished'), settings=given), state('b')
        )
        assert node.play(run) == ''
        drive(node, 1.5)
        index, left = node.shown()['step']
        assert index == 1 and left == pytest.approx(0.5, abs=0.1)


def on_map(node, name='hall', localized=True, pose=(2.0, 1.0, 0.0), mode='localization'):
    values = {'mode': mode, 'map': name, 'localized': str(localized).lower()}
    pairs = [KeyValue(key=k, value=v) for k, v in values.items()]
    node._map_cb(DiagnosticStatus(values=pairs))
    msg = PoseWithCovarianceStamped()
    msg.pose.pose.position.x, msg.pose.pose.position.y = pose[:2]
    msg.pose.pose.orientation.z = math.sin(pose[2] / 2)
    msg.pose.pose.orientation.w = math.cos(pose[2] / 2)
    node._pose_cb(msg)


class TestMap:
    def test_the_path_is_on_the_map(self, node):
        drive(node, 0.1)
        on_map(node)
        assert node.play(TWO) == ''
        for n in range(10):
            on_map(node, pose=(2 + n / 10, 1.0, 0.0))
            drive(node, 0.1)
        shown = node.shown()
        assert shown['map']['name'] == 'hall' and shown['map']['path'] is True
        assert shown['path'][0] == [2.0, 1.0] and shown['path'][-1][0] > 2.5
        assert shown['entered'][0][:2] == [2.0, 1.0]
        assert shown['map']['pose'] == [2.9, 1.0, 0.0]
        json.dumps(shown)

    def test_the_scan_is_drawn_on_a_loaded_map(self, node):
        msg = LaserScan(
            angle_min=-math.pi, angle_increment=math.tau / 360, range_max=12.0, ranges=[2.0] * 360
        )
        node.page_at = f.time.monotonic()
        node.step(f.time.monotonic())
        assert 'lidar' not in node._subs
        on_map(node, pose=(3.0, 1.0, 0.0))
        node.step(f.time.monotonic())
        assert 'lidar' in node._subs
        node._scan_cb(msg)
        dots = node.shown()['map']['scan']
        assert len(dots) == 360
        assert all(math.dist(p, (3.0, 1.0)) == pytest.approx(2.0, abs=0.35) for p in dots)
        node.page_at -= 10
        node.step(f.time.monotonic())
        assert 'lidar' not in node._subs

    def test_without_a_map_it_starts_at_the_car(self, node):
        drive(node, 0.1)
        on_map(node, mode='mapping')
        assert node.play(TWO) == ''
        drive(node, 0.3)
        shown = node.shown()
        assert shown['path'][0] == [0.0, 0.0] and shown['map']['path'] is False
        assert shown['map']['name'] == '' and shown['map']['mapping']

    def test_load(self, node, monkeypatch):
        started = []
        monkeypatch.setattr(node.maps, 'names', lambda: ['hall'])
        monkeypatch.setattr(node.maps.job, 'start', lambda argv: started.append(argv) or True)
        assert node.load_map('attic') == 'The map is no longer on the car.'
        assert node.load_map('../x') == 'The map is no longer on the car.'
        on_map(node, mode='mapping')
        assert 'mapping run' in node.load_map('hall')
        on_map(node)
        drive(node, 0.1)
        node.play(TWO)
        assert node.load_map('hall') == 'Stop the program first.'
        node.stop()
        assert node.load_map('hall') == ''
        assert started == [['load', 'hall', '--localizer', 'amcl']]

    def test_the_picture_is_the_map_as_the_page_reads_it(self, node):
        assert node.maps.picture() is None
        grid = OccupancyGrid(data=[0, 100, -1, 0, 0, 0])
        grid.info.width, grid.info.height, grid.info.resolution = 3, 2, 0.05
        node.maps._map_cb(grid)
        info, packed = node.maps.picture()
        assert info['width'] == 3 and info['version'] == 1 == node.shown()['map']['version']
        assert np.frombuffer(gzip.decompress(packed), np.int8).tolist() == [0, 100, -1, 0, 0, 0]

    def test_a_failed_load_is_told(self, node):
        job = node.maps.job
        job.argv, job.lines, job.code = ['load', 'hall'], ['x', 'racecar map: teleop is off.'], 1
        assert node.maps.shown()['failed'][1] == 'teleop is off.'
        job.running = True
        assert node.maps.shown() == {'version': 0, 'loading': 'hall', 'failed': None}


class TestFiles:
    def test_draft_round_trip(self):
        draft = program(state('a', 'stop', when('time', None), at=[10, 20]))
        text = f.file_text({'program': draft})
        assert f.opened(text)['program']['states'][0]['at'] == [10, 20]

    @pytest.mark.parametrize(
        'text', ['', 'x', '[]', '{}', '[' * 100000, None, json.dumps({**TWO, 'states': 5})]
    )
    def test_damaged_file(self, text):
        with pytest.raises(ModuleError):
            f.opened(text)

    def test_drive_programs_fit_instruction_follow(self):
        name = f.STEPS.listed()[0]['name']
        settings = f.steps(name)['settings']
        assert settings['name'] == name
        checked(
            program(state('a', 'instruction_follow', when('finished', 'a'), settings=settings))
        )
        with pytest.raises(ModuleError):
            f.steps('no such program')

    def test_catalog_has_the_saved_settings_of_every_behavior(self):
        for name, module in f.catalog()['modules'].items():
            fresh = program(state('a', name, settings=module['saved']))
            checked(fresh, draft=True)

    def test_catalog_has_the_presets_and_no_single_sensor(self):
        presets = {p['id']: p['name'] for p in f.catalog()['presets']}
        assert presets['state'] == 'Car state' and 'camera' not in presets

    def test_no_detection_model_leaves_only_all_classes(self, monkeypatch):
        monkeypatch.setattr(f.detection_model, 'model_files', lambda: [])
        assert f.classes() == []


class TestPage:
    def test_sliders_stay_inside_the_limits_of_the_file(self):
        offered = f.catalog()
        groups = [m['settings'] for m in offered['modules'].values()]
        groups += [t['settings'] for t in offered['transitions'].values()]
        groups += offered['finders'].values()
        groups += [a['settings'] for a in offered['actions'].values()]
        block = HTML.split('const SLIDERS = {')[1].split('\n};')[0]
        found = re.findall(r'^  (\w+): \{ min: (-?[\d.]+), max: (-?[\d.]+)', block, re.M)
        assert len(found) > 15
        for key, low, high in found:
            if key in ('safety_area', 'speed', 'heading'):  # shown in other units, or with none
                continue
            specs = [g[key] for g in groups if key in g]
            assert specs, f'{key} is no setting'
            for s in specs:
                assert s['low'] <= float(low) and float(high) <= s['high'], key

    def test_every_action_has_an_icon_and_every_choice_a_name(self):
        offered = f.catalog()
        icons = HTML.split('const DOES = {')[1].split('}')[0]
        assert set(re.findall(r'(\w+):', icons)) == {*offered['actions'], 'record'}
        names = HTML.split('const NAMED = {')[1].split('}')[0]
        choices = {
            c
            for a in offered['actions'].values()
            for s in a['settings'].values()
            for c in s.get('choices', ())
        }
        assert set(re.findall(r'(\w+):', names)) == choices

    def test_every_behavior_has_an_icon(self):
        icons = dict(
            re.findall(r"(\w+): '([\w-]+)'", HTML.split('const ICONS = {')[1].split('}')[0])
        )
        assert set(icons) == set(f.catalog()['modules'])
        symbols = (Path(f.__file__).parents[2] / 'web' / 'icons.svg').read_text()
        for icon in icons.values():
            assert f'id="{icon}"' in symbols, icon

    def test_every_state_is_in_a_group_of_the_palette(self):
        looks = re.search(r'const LOOK = \{(.*?)\}', HTML).group(1)
        groups = re.search(r'const GROUPS = \[(.*)\];', HTML).group(1)
        for look in re.findall(r": '(\w+)'", looks):
            assert f"', '{look}']" in groups, look


class TestRoutes:
    @pytest.fixture
    def ask(self, node):
        f.Handler.node = node
        server = f.webui.ThreadingHTTPServer(('127.0.0.1', 0), f.Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        def ask(path, body=None, headers=None):
            c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            text = None if body is None else json.dumps(body)
            c.request('GET' if body is None else 'POST', path, text, headers or {})
            r = c.getresponse()
            data = r.read()
            return r.status, json.loads(data) if data[:1] in (b'{', b'[') else data

        yield ask
        server.shutdown()
        server.server_close()

    def test_page_and_state(self, ask, node):
        assert b'state_graph.js?v=' in ask('/')[1]
        assert node.page_at is None
        assert ask('/state')[1]['state'] == 'idle' and node.page_at is not None
        assert ask('/nothing')[0] == 404

    def test_check_names_the_state_and_the_row(self, ask):
        code, got = ask('/check', {'program': program(state('a', 'stop', when('time', None)))})
        assert code == 200
        assert got == {
            'ok': False,
            'message': 'Connect On Time Elapsed to a state.',
            'state': 'a',
            'row': 0,
        }
        good = ask('/check', {'program': TWO})[1]
        assert good['ok'] and 'modules.wall_follow()' in good['code']
        assert ask('/check', {})[1]['ok'] is False

    def test_display(self, ask, node):
        body = {'kind': 'camera', 'state': state('a', 'line_follow'), 'max_speed': 0.25}
        got = ask('/view', body)[1]
        assert got['ok'] and got['empty'] == '' and got['steps'] == []
        assert ask(f'/frame?{got["key"]}') == (503, {'ok': False, 'message': 'No camera data.'})
        node.latest['camera'] = (node.clock.now, np.zeros((480, 640, 3), np.uint8))
        code, picture = ask(f'/frame?{got["key"]}')
        assert code == 200 and picture[:2] == b'\xff\xd8'
        node.clock.now += 1
        assert ask(f'/frame?{got["key"]}')[0] == 503
        scan = ask('/view', {**body, 'kind': 'lidar'})[1]['key']
        assert ask(f'/lidar?{scan}')[1]['message'] == 'No lidar data.'
        drive(node, 0.1)
        assert len(ask(f'/lidar?{scan}')[1]['scan']) == 120
        assert ask('/frame?nothing')[0] == ask('/lidar?nothing')[0] == 404

    def test_a_damaged_view(self, ask):
        good = {'kind': 'camera', 'state': state('a', 'stop'), 'max_speed': 0.25}
        for bad in ({'kind': 'x'}, {'state': None}, {'max_speed': 'x'}, {'max_speed': 3}):
            assert ask('/view', {**good, **bad})[0] == 400

    def test_files(self, ask, folders):
        body = {'program': TWO, 'name': 'Mine', 'replace': False}
        assert ask('/programs/save', body)[1]['ok']
        assert (folders / f'Mine{SUFFIX}').is_file()
        assert ask('/programs/save', body)[1]['message'] == 'exists'
        assert ask('/programs/save', {**body, 'replace': True})[1]['ok']
        assert not ask('/programs/save', {**body, 'name': '../x'})[1]['ok']
        assert not ask('/programs/save', {**body, 'name': SHIPPED})[1]['ok']
        assert [p['name'] for p in ask('/programs')[1]] == ['Mine', SHIPPED]
        text = ask('/export', body)[1]['text']
        assert ask('/import', {'text': text})[1] == ask('/programs/Mine')[1]
        assert ask('/import', {'text': 'x'})[0] == 400
        assert not ask('/programs/delete', {'name': SHIPPED})[1]['ok']
        assert ask('/programs/delete', {'name': 'Mine'})[1]['ok']
        assert ask('/programs/Mine')[0] == 404

    def test_map(self, ask, node, monkeypatch):
        assert ask('/map')[0] == 204
        node.maps._map_cb(OccupancyGrid(data=[0, 100]))
        assert ask('/map')[0] == 200
        monkeypatch.setattr(node.maps, 'names', lambda: ['hall'])
        assert ask('/maps') == (200, ['hall'])
        monkeypatch.setattr(node.maps.job, 'start', lambda argv: True)
        assert ask('/map/load', {'name': 'hall'})[1]['ok']
        assert ask('/map/load', {'name': 'attic'})[0] == 409

    def test_pose(self, ask, node, monkeypatch):
        put = []
        monkeypatch.setattr(node.maps, 'set_pose', lambda *pose: put.append(pose))
        pose = {'x': 1, 'y': 2.5, 'yaw': 0.1}
        assert ask('/pose', pose) == (200, {'ok': True}) and put == [(1.0, 2.5, 0.1)]
        for bad in ({}, {**pose, 'yaw': None}, {**pose, 'x': 'nan'}):
            assert ask('/pose', bad)[0] == 400
        drive(node, 0.1)
        node.play(TWO)
        assert ask('/pose', pose)[1]['message'] == 'Stop the program first.'
        assert len(put) == 1

    def test_missions(self, ask, node, monkeypatch):
        assert ask('/missions') == (200, [])
        monkeypatch.setattr(node, 'on_map', lambda now: 'hall')
        point = {'x': 1.0, 'y': 2.0, 'heading_deg': None, 'radius_m': 0.5, 'speed_mps': 1.0}
        monkeypatch.setattr(f.missions, 'listing', lambda name: [{'name': 'loop'}])
        monkeypatch.setattr(f.mapkit.missions, 'load', lambda *names: {'waypoints': [point]})
        assert ask('/missions')[1] == ['loop']
        want = [{'x': 1.0, 'y': 2.0, 'heading': None, 'radius': 0.5}]
        assert ask('/missions/loop')[1] == {'ok': True, 'points': want}

        def gone(*names):
            raise FileNotFoundError

        monkeypatch.setattr(f.mapkit.missions, 'load', gone)
        assert ask('/missions/loop')[0] == 400

    def test_detections(self, ask, monkeypatch):
        asked = []
        monkeypatch.setattr(f.followkit, 'feature', lambda name: {'state': 'inactive'})
        monkeypatch.setattr(f.followkit, 'set_feature', lambda *a: asked.append(a) or '')
        assert ask('/detections')[1] == {'state': 'inactive'}
        assert ask('/detections', {'on': True})[1]['ok'] and asked == [('detections', True)]

    def test_another_site_cannot_drive(self, ask, node, monkeypatch):
        monkeypatch.setattr(node, 'start', lambda program, name: pytest.fail('it drove'))
        monkeypatch.setattr(node, 'reset', lambda: pytest.fail('it reset'))
        monkeypatch.setattr(node, 'load_map', lambda name: pytest.fail('it loaded a map'))
        monkeypatch.setattr(node.maps, 'set_pose', lambda *pose: pytest.fail('it moved'))
        for path in ('/play', '/reset', '/map/load', '/pose'):
            assert ask(path, {'program': TWO}, {'Origin': 'http://elsewhere.net'})[0] == 403

    def test_play_and_running(self, ask, node, monkeypatch):
        assert ask('/running')[1] == {'program': None}
        monkeypatch.setattr(node, 'start', lambda program, name: 'No lidar data.')
        assert ask('/play', {'program': TWO})[1] == {'ok': False, 'message': 'No lidar data.'}
        drive(node, 0.1)
        node.play(TWO)
        assert [s['id'] for s in ask('/running')[1]['program']['states']] == ['a', 'b', 'c']
        assert ask('/stop', {})[1]['ok'] and node.shown()['state'] == STOPPED
