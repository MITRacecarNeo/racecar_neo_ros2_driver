"""Saving, reading and loading calibration files."""

from http.server import ThreadingHTTPServer
import json
import threading
import urllib.error
import urllib.request

from conftest import load_script
import pytest
import yaml

IMU = {
    'accelerometer.bias': [0.1, -0.05, 0.2],
    'accelerometer.scale': [1.0, 1.01, 0.99],
    'gyroscope.bias': [0.01, 0.0, -0.02],
}


@pytest.fixture
def cal(car_profile_dir, tmp_path, monkeypatch):
    cal = load_script('calibrate')
    (car_profile_dir / 'params').mkdir(parents=True, exist_ok=True)
    (car_profile_dir / 'car.yaml').write_text('name: cartwo\n')
    monkeypatch.setattr(cal, 'teleop_active', lambda: False)
    folder = tmp_path / 'saved'
    folder.mkdir()
    monkeypatch.setattr(cal.values_file, 'folder', lambda: folder)
    monkeypatch.setattr(cal.values_file, 'car_name', lambda: 'cartwo')
    return cal


@pytest.fixture
def vf(cal):
    return cal.values_file


@pytest.fixture
def full(cal, vf):
    """Give the car a value for every step."""
    cal.use_stock([s for s in cal.STEPS if cal.stock.values(s.key)])
    cal.stock.write({'lsm9ds1_cal': IMU}, '')
    return vf.text()


class TestRead:
    def test_round_trip(self, cal, vf, full):
        loaded = vf.read(full)
        assert loaded.car == 'cartwo' and not loaded.problems and not loaded.unknown
        assert set(loaded.steps) == {'imu', 'lidar', 'camera', 'odom', 'steering', 'dynamics'}
        assert vf.changed(loaded) == []
        before = vf.current()
        for path in cal.car_profile.params_dir().glob('*.yaml'):
            path.unlink()
        vf.write(loaded, list(loaded.steps))
        assert vf.current() == before

    def test_profile_and_stock_files(self, cal, vf, full):
        frames = vf.read(cal.car_profile.param_path('frames').read_text())
        assert set(frames.steps) == {'lidar', 'camera'}
        imu = vf.read(cal.car_profile.param_path('lsm9ds1_cal').read_text())
        assert vf.flat(imu.steps['imu']) == IMU
        assert not vf.read(cal.stock.STOCK.read_text()).problems

    @pytest.mark.parametrize(
        'text,why',
        [
            ('a: [1, 2', 'not readable YAML'),
            ('\x00\x01', 'not readable YAML'),
            ('', 'no calibration values'),
            ('just words', 'no calibration values'),
            ('speed: 3', 'no calibration values'),
            ('a: &x [1]\nb: *x', 'not a calibration file'),
            ('laser_yaw_deg: 180\n' + '#' * 40000, 'too large'),
        ],
    )
    def test_unusable_files(self, vf, text, why):
        with pytest.raises(ValueError, match=why):
            vf.read(text)

    @pytest.mark.parametrize(
        'values,why',
        [
            ({'laser_yaw_deg': 'left'}, 'not a number'),
            ({'laser_yaw_deg': True}, 'not a number'),
            ({'laser_yaw_deg': float('nan')}, 'not a number'),
            ({'laser_yaw_deg': 90}, 'outside'),
            ({**IMU, 'gyroscope.bias': [0.0, 0.0]}, 'needs 3 numbers'),
            ({'gyroscope.bias': [0.0, 0.0, 0.0]}, 'missing'),
            ({'steering_table.command': [-1, 0, 1]}, 'needs commands and curvatures'),
            (
                {
                    'steering_table.command': [-1, 0, 1],
                    'steering_table.curvature_per_m': [-2, 0],
                },
                'needs one curvature for each command',
            ),
        ],
    )
    def test_bad_values(self, vf, values, why):
        loaded = vf.read(yaml.safe_dump(values))
        (step,) = loaded.steps
        assert why in [p['why'] for p in loaded.problems[step]]
        with pytest.raises(ValueError):
            vf.write(loaded, [step])

    def test_falling_table(self, vf):
        table = {
            'steering_table.command': [-1, -0.5, 0, 0.5, 1],
            'steering_table.curvature_per_m': [-2, -1, 0, -1, 2],
        }
        assert 'steering' in vf.read(yaml.safe_dump(table)).problems

    def test_warning_and_unknown_key(self, vf):
        loaded = vf.read('laser_yaw_deg: 177.5\nnotes: {today: rain}')
        assert loaded.warnings['lidar'][0]['limits'] == [178.5, 181.5]
        assert loaded.unknown == ['notes.today']


class TestCommand:
    def test_save_and_load_one_step(self, cal, vf, full, tmp_path):
        path = tmp_path / 'old.yaml'
        assert cal.main(['save', str(path)]) == 0
        cal.stock.write({'frames': {'laser_yaw_deg': 181.0, 'camera_pitch_deg': 1.0}}, '')
        assert cal.main(['load', str(path), 'lidar', '--yes']) == 0
        now = vf.current()
        assert vf.flat(now['lidar'])['laser_yaw_deg'] == 179.619
        assert vf.flat(now['camera'])['camera_pitch_deg'] == 1.0
        states = {k: s for k, s, _ in cal.status_rows(path.parent)}
        assert states['lidar'] == 'calibrated'

    def test_unchanged_steps_keep_their_check(self, cal, full, car_profile_dir, tmp_path):
        cal.record_result('lidar', 'PASS', 'checked')
        path = tmp_path / 'same.yaml'
        path.write_text(full)
        assert cal.main(['load', str(path), '--yes']) == 0
        state = yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['calibration']
        assert state['lidar']['result'] == 'PASS'

    def test_refusals(self, cal, vf, tmp_path, monkeypatch):
        path = tmp_path / 'f.yaml'
        path.write_text('laser_yaw_deg: 90\n')
        assert cal.main(['load', str(path), '--yes']) == 1
        assert cal.main(['load', str(path), 'imu', '--yes']) == 2
        assert cal.main(['load', str(tmp_path / 'none.yaml')]) == 1
        path.write_text('laser_yaw_deg: 180\n')
        monkeypatch.setattr(cal, 'ask', lambda prompt: '')
        assert cal.main(['load', str(path)]) == 1
        assert vf.current() == {}


class TestServer:
    @pytest.fixture
    def server(self, cal, full, monkeypatch, tmp_path):
        pa = load_script('profile_app')
        monkeypatch.setattr(pa, 'load_calibrate', lambda: cal)
        monkeypatch.setattr(pa, 'load_values_file', lambda: cal.values_file)
        monkeypatch.setattr(pa, 'progress_path', lambda: tmp_path / 'progress')
        started = []

        class Job:
            running = False

            def start(self, argv, label, env=None):
                started.append((argv, label))
                return True

        monkeypatch.setattr(pa.Handler, 'job', Job())
        srv = ThreadingHTTPServer(('127.0.0.1', 0), pa.Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        url = f'http://127.0.0.1:{srv.server_address[1]}'

        def call(path, body=None, origin=None):
            data = None if body is None else json.dumps(body).encode()
            req = urllib.request.Request(url + path, data, {'Origin': origin or url})
            try:
                with urllib.request.urlopen(req, timeout=10) as r:
                    return r.status, r.read().decode(), r.headers
            except urllib.error.HTTPError as exc:
                return exc.code, exc.read().decode(), exc.headers

        call.started = started
        yield call
        srv.shutdown()
        srv.server_close()

    def test_save_list_and_download(self, server, vf):
        code, text, _ = server('/api/calibration/save', {})
        name = json.loads(text)['name']
        assert code == 200 and name.startswith('cartwo_calibration_')
        view = json.loads(server('/api/calibration/values')[1])
        assert [f['name'] for f in view['files']] == [name]
        code, text, headers = server(f'/api/calibration/file?name={name}')
        assert code == 200 and name in headers['Content-Disposition']
        assert vf.changed(vf.read(text)) == []

    def test_only_saved_files_are_served(self, server):
        assert server('/api/calibration/file?name=../car.yaml')[0] == 404
        assert server('/api/calibration/read', {'name': '../car.yaml'})[0] == 400

    def test_another_cars_sensor_offsets_start_unselected(self, server, full):
        text = full.replace('car: cartwo', 'car: bill').replace('179.619', '180.5')
        text = text.replace('- 0.2', '- 0.3').replace('-0.05, 0.2]', '-0.05, 0.3]')
        steps = json.loads(server('/api/calibration/read', {'text': text})[1])['steps']
        got = {s['key']: (s['changed'], s['chosen']) for s in steps}
        assert got['imu'] == (True, False) and got['lidar'] == (True, True)
        assert got['camera'] == (False, True)

    def test_load_runs_the_command(self, server):
        body = {'text': 'laser_yaw_deg: 180.5\n', 'file': '../../my file.yaml', 'steps': ['lidar']}
        assert server('/api/calibration/load', body)[0] == 200
        ((argv, label),) = server.started
        assert label == 'load:values' and argv[-2:] == ['lidar', '--yes']
        assert argv[-3].endswith('/racecar-cal-load/my-file.yaml')

    def test_refused_loads_start_nothing(self, server):
        for body in (
            {'text': 'laser_yaw_deg: 90\n', 'steps': ['lidar']},
            {'text': 'laser_yaw_deg: 180.5\n', 'steps': []},
            {'text': 'laser_yaw_deg: 180.5\n', 'steps': ['imu']},
        ):
            assert server('/api/calibration/load', body)[0] == 400
        body = {'text': 'laser_yaw_deg: 180.5\n', 'steps': ['lidar']}
        assert server('/api/calibration/load', body, origin='http://evil.test')[0] == 403
        assert server('/api/calibration/save', {}, origin='http://evil.test')[0] == 403
        assert server.started == [] and json.loads(
            server('/api/calibration/values')[1]
        )['files'] == []  # fmt: skip
