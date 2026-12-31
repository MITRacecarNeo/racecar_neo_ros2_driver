"""Calibration page support: expected ranges, progress events, calibrate --verify."""

import json
from pathlib import Path
import subprocess
import sys

from conftest import load_script
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def ex():
    return load_script('expected')


@pytest.fixture
def pg():
    return load_script('progress')


class TestExpected:
    def test_every_range_is_ordered(self, ex):
        for key, rule in ex.ranges().items():
            fail, warn = rule['fail'], rule.get('warn')
            assert fail[0] < fail[1], key
            if warn:
                assert fail[0] <= warn[0] < warn[1] <= fail[1], key

    def test_rate(self, ex):
        assert ex.rate('laser_yaw_deg', 179.6)['verdict'] == ex.OK
        assert ex.rate('laser_yaw_deg', 178.0)['verdict'] == ex.WARN
        assert ex.rate('laser_yaw_deg', 170.0)['verdict'] == ex.FAIL
        assert ex.rate('accelerometer.scale', [1.0, 1.0, 1.2])['verdict'] == ex.FAIL
        assert ex.rate('no_such_key', 1.0) is None

    def test_require_refuses_a_fail(self, ex):
        assert ex.require({'laser_yaw_deg': 180.1})[0]['verdict'] == ex.OK
        with pytest.raises(ex.NotSaved, match='laser_yaw_deg 90'):
            ex.require({'laser_yaw_deg': 90})

    def test_bill_values_pass(self, ex):
        # The reference car's calibrations, 2026-11-20.
        bill = {
            'accelerometer.bias': [-0.294, -0.032, 0.144],
            'accelerometer.scale': [0.9997, 1.0058, 1.0040],
            'gyroscope.bias': [0.0345, -0.0012, -0.0949],
            'realsense_accel_bias': [0.288, 0.602, 0.164],
            'realsense_accel_scale': [1.0127, 1.0215, 1.0176],
            'laser_yaw_deg': 179.619,
            'camera_pitch_deg': 2.07,
            'camera_roll_deg': -1.27,
            'camera_bottom_z_mm': 101.5,
            'odometry.speed_scale': 0.92873,
            'odometry.yaw_rate_scale': 1.00212,
            'steering_trim': 0.0225,
        }
        assert all(r['verdict'] != ex.FAIL for r in ex.verdicts(bill))


class TestProgress:
    def test_off_without_the_file(self, pg, monkeypatch, tmp_path):
        monkeypatch.delenv(pg.PROGRESS_FILE, raising=False)
        pg.emit('stage', index=0)
        assert not pg.enabled()

    def test_lines(self, pg, monkeypatch, tmp_path):
        path = tmp_path / 'p.jsonl'
        monkeypatch.setenv(pg.PROGRESS_FILE, str(path))
        pg.emit('stage', index=1, total=6)
        pg.plot('t', [{'name': 'a', 'points': [[i, i] for i in range(1000)]}], x='x', y='y')
        events = [json.loads(line) for line in path.read_text().splitlines()]
        assert events[0]['kind'] == 'stage' and events[0]['total'] == 6
        points = events[1]['series'][0]['points']
        assert len(points) == pg.MAX_POINTS and points[-1] == [999, 999]

    def test_spread(self, pg):
        assert pg.spread([[1.0, 0.0], [3.0, 0.0]]) == pytest.approx([1.41421356, 0.0])
        assert pg.spread([[1.0, 2.0]]) == [0.0, 0.0]


def test_still_reading_skips_images():
    cc = load_script('calibrate_common')
    assert len(cc.still_reading([[0.0] * 6, [1.0] * 6])) == 6
    assert cc.still_reading([[[0.0] * 10] * 10]) == []
    assert cc.still_reading([]) == []


class TestVerify:
    @pytest.fixture
    def cal(self, car_profile_dir, monkeypatch):
        cal = load_script('calibrate')
        (car_profile_dir / 'params').mkdir(parents=True)
        (car_profile_dir / 'car.yaml').write_text('name: bill\n')
        monkeypatch.setattr(cal, 'restart_teleop', lambda: True)
        return cal

    def fake_tool(self, cal, monkeypatch, write, verdict):
        def run(argv, **kw):
            if '--check' in argv:
                report = Path(argv[argv.index('--report') + 1])
                report.write_text(json.dumps({'overall': verdict, 'criteria': []}))
            elif write is not None:
                cal.car_profile.param_path('frames').write_text(write)
            return subprocess.CompletedProcess(argv, 0)

        monkeypatch.setattr(cal.subprocess, 'run', run)

    def step(self, cal):
        return next(s for s in cal.STEPS if s.key == 'lidar')

    def state(self, car_profile_dir):
        return yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['calibration']['lidar']

    def test_pass_keeps_the_new_values(self, cal, car_profile_dir, monkeypatch):
        self.fake_tool(cal, monkeypatch, 'laser_yaw_deg: 180.1\n', 'PASS')
        assert cal.verify_step(self.step(cal)) == 0
        assert '180.1' in cal.car_profile.param_path('frames').read_text()
        assert self.state(car_profile_dir)['result'] == 'PASS'

    def test_result_keeps_what_warned(self, cal, car_profile_dir):
        rows = [
            cal.Criterion('spin heading', '1.4%', 'within 1%', 'WARN', 'run it again'),
            cal.Criterion('drive distance', '0.2%', 'within 2%', 'PASS'),
        ]
        cal.record_result('lidar', 'WARN', 'checked', criteria=rows)
        assert [r['name'] for r in self.state(car_profile_dir)['reasons']] == ['spin heading']
        cal.record_result('lidar', 'PASS', 'checked', criteria=rows[1:])
        assert 'reasons' not in self.state(car_profile_dir)

    @pytest.fixture
    def failed(self, cal, car_profile_dir, monkeypatch):
        """Prepare a calibration whose check fails, on a car with a good earlier one."""
        cal.car_profile.param_path('frames').write_text('laser_yaw_deg: 179.6\n')
        cal.record_result('lidar', 'PASS', 'checked', 'measured')
        self.fake_tool(cal, monkeypatch, 'laser_yaw_deg: 181.0\n', 'FAIL')

        def answers(*given):
            left = list(given)
            monkeypatch.setattr(cal, 'ask', lambda prompt: left.pop(0))
            return left

        return answers

    def yaw(self, cal):
        return cal.step_values(self.step(cal))['laser_yaw_deg']

    @pytest.mark.parametrize('answer', ['p', 'q'])
    def test_keep_previous_restores_values_and_result(self, cal, car_profile_dir, failed, answer):
        failed(answer)
        assert cal.verify_step(self.step(cal)) == 1
        assert self.yaw(cal) == 179.6
        # The earlier check still applies to the earlier values.
        assert self.state(car_profile_dir)['result'] == 'PASS'
        assert self.state(car_profile_dir)['values'] == cal.fingerprint('lidar')

    def test_use_new_values_keeps_the_failed_state(self, cal, car_profile_dir, failed):
        failed('u')
        assert cal.verify_step(self.step(cal)) == 1
        assert self.yaw(cal) == 181.0
        assert self.state(car_profile_dir)['result'] == 'FAIL'

    def test_check_again_does_not_calibrate_again(self, cal, failed, monkeypatch):
        left = failed('x', 'c', 'p')
        runs = []
        monkeypatch.setattr(cal, 'run_tool', lambda step, args: runs.append(args) or 0)
        cal.car_profile.param_path('frames').write_text('laser_yaw_deg: 179.6\n')
        previous = cal.Previous(self.step(cal))
        monkeypatch.setattr(previous, 'changed', lambda: True)
        assert cal.calibrate_and_check(self.step(cal), previous) == 1
        assert runs == [[]] and left == []

    def test_stock_replaces_missing_previous_values(self, cal, car_profile_dir, failed):
        cal.car_profile.param_path('frames').unlink()
        failed('p', 's')  # p is not offered without earlier values
        assert cal.verify_step(self.step(cal)) == 1
        assert self.yaw(cal) == cal.stock.values('lidar')['laser_yaw_deg']
        assert self.state(car_profile_dir)['source'] == 'stock'

    def test_stopping_restores_the_previous_values(self, cal, failed, monkeypatch):
        def stop(prompt):
            raise SystemExit(143)

        failed()
        restarts = []
        monkeypatch.setattr(cal, 'ask', stop)
        monkeypatch.setattr(cal.subprocess, 'Popen', lambda argv, **kw: restarts.append(argv))
        with pytest.raises(SystemExit):
            cal.verify_step(self.step(cal))
        assert self.yaw(cal) == 179.6 and len(restarts) == 1

    def test_redo_covers_only_what_failed(self, cal):
        def fail(*names):
            return [cal.Criterion(n, '', '', 'FAIL') for n in names]

        assert cal.redo_args('odom', fail('drive distance')) == ['--only', 'drive']
        assert cal.redo_args('odom', fail('drive distance', 'spin heading')) == []
        assert cal.redo_args('steering', fail('table -0.5 forward', 'table -0.5 reverse')) == [
            '--redo', '-0.5'
        ]  # fmt: skip
        assert cal.redo_args('steering', fail('straight drift'))[1:] == ['-0.125', '0', '0.125']
        assert cal.check_unmeasured(fail('drive scan match'))
        assert not cal.check_unmeasured(fail('drive scan match', 'drive distance'))

    def test_redo_arguments_are_accepted_by_the_tools(self, cal, monkeypatch):
        for name, args in (
            ('calibrate_steering', ['--redo', '-0.125', '0', '0.125', '-0.5']),
            ('calibrate_odom', ['--only', 'drive']),
        ):
            tool = load_script(name)
            cls = 'SteeringCalibrator' if 'steering' in name else 'OdomCalibrator'
            given = []

            class Fake:
                def __init__(self, *a, given=given):
                    given.extend(a)

                def run(self):
                    return 0

            monkeypatch.setattr(tool, cls, Fake)
            if hasattr(tool, 'run_calibrator'):
                monkeypatch.setattr(tool, 'run_calibrator', lambda make: make().run())
            monkeypatch.setattr(sys, 'argv', [name, *args])
            assert tool.main() == 0
            assert [-0.125, 0, 0.125, -0.5] in given or 'drive' in given

    def test_nothing_written_fails(self, cal, car_profile_dir, monkeypatch):
        self.fake_tool(cal, monkeypatch, None, 'PASS')
        assert cal.verify_step(self.step(cal)) == 1
        # An earlier result stays: the values it rates are still in use.
        assert 'calibration' not in yaml.safe_load((car_profile_dir / 'car.yaml').read_text())

    def test_steering_restores_its_table_too(self, cal):
        assert cal.EXTRA_FILES['steering'] == ('steering_table',)


class TestStock:
    @pytest.fixture
    def cal(self, car_profile_dir, monkeypatch):
        cal = load_script('calibrate')
        (car_profile_dir / 'params').mkdir(parents=True)
        (car_profile_dir / 'car.yaml').write_text('name: cartwo\n')
        monkeypatch.setattr(cal, 'teleop_active', lambda: False)
        return cal

    def states(self, cal):
        return {key: state for key, state, _ in cal.status_rows(ROOT / 'config')}

    def test_every_step_with_stock_values(self, cal):
        assert cal.main(['stock', '--yes']) == 0
        got = self.states(cal)
        assert {k for k, v in got.items() if v == 'stock'} == {
            'lidar', 'camera', 'odom', 'steering', 'dynamics'
        }  # fmt: skip
        assert {got['imu'], got['mag'], got['realsense']} == {'default'}
        table = cal.steering.load()
        assert table is not None and len(table.command) == 13

    def test_one_step_leaves_the_others(self, cal):
        cal.car_profile.param_path('frames').write_text('camera_pitch_deg: 1.0\n')
        assert cal.main(['stock', 'lidar', '--yes']) == 0
        assert cal.read_values(cal.car_profile.param_path('frames'))['camera_pitch_deg'] == 1.0
        assert self.states(cal)['camera'] == 'calibrated'

    def test_asks_first(self, cal, monkeypatch):
        monkeypatch.setattr(cal, 'ask', lambda prompt: '')
        assert cal.main(['stock', 'lidar']) == 1
        assert self.states(cal)['lidar'] == 'default'

    def test_none_for_the_imu(self, cal):
        assert cal.main(['stock', 'imu', '--yes']) == 2

    def test_measured_values_end_the_stock_state(self, cal):
        cal.main(['stock', 'lidar', '--yes'])
        cal.car_profile.param_path('frames').write_text('laser_yaw_deg: 180.4\n')
        assert self.states(cal)['lidar'] == 'calibrated'


class TestPage:
    @pytest.fixture
    def pa(self):
        return load_script('profile_app')

    def test_tile_state(self, pa):
        assert pa.tile_state('default', 'x', None) == 'open'
        assert pa.tile_state('calibrated', '2026-11-20 10:00', None) == 'unchecked'
        old = {'result': 'PASS', 'time': '2026-11-19 10:00'}
        assert pa.tile_state('calibrated', '2026-11-20 10:00', old) == 'unchecked'
        new = {'result': 'PASS', 'time': '2026-11-20 10:05'}
        assert pa.tile_state('calibrated', '2026-11-20 10:00', new) == 'valid'
        assert (
            pa.tile_state('calibrated', '2026-11-20 10:00', {**new, 'result': 'FAIL'}) == 'failed'
        )

    def test_tile_follows_the_values_not_the_file_time(self, pa):
        # Lidar and camera share a file, so its time says nothing about one of them.
        result = {'result': 'PASS', 'time': '2026-11-19 10:00', 'values': 'aa'}
        assert pa.tile_state('calibrated', '2026-11-20 10:00', result, 'aa') == 'valid'
        assert pa.tile_state('calibrated', '2026-11-18 10:00', result, 'bb') == 'unchecked'

    def test_stock_tile(self, pa):
        result = {'result': 'STOCK', 'time': '2026-11-19 10:00', 'values': 'aa'}
        assert pa.tile_state('stock', '', result, 'aa') == 'stock'
        assert pa.tile_state('stock', '', {**result, 'result': 'PASS'}, 'aa') == 'stock-valid'
        assert pa.checked_at('x', result) == ''
        # Vehicle dynamics has no check to pass.
        assert pa.tile_state('stock', '', result, 'aa', check=False) == 'stock-valid'
        assert pa.tile_state('stock', '', {**result, 'result': 'FAIL'}, 'aa') == 'failed'

    def test_every_step_is_on_the_page(self, pa):
        assert set(pa.CALIBRATIONS) == set(pa.load_calibrate().STEP_KEYS)
        assert list(pa.CALIBRATIONS)[:2] == ['imu', 'realsense']
        icons = (ROOT / 'scripts' / 'web' / 'icons.svg').read_text()
        for about in pa.CALIBRATIONS.values():
            assert f'id="{about.icon}"' in icons

    def test_argv(self, pa):
        assert pa.calibration_argv('imu', 'calibrate')[-2:] == ['imu', '--verify']
        assert pa.calibration_argv('lidar', 'check')[-2:] == ['check', 'lidar']
        assert pa.calibration_argv('lidar', 'stock')[-3:] == ['stock', 'lidar', '--yes']
        with pytest.raises(ValueError):
            pa.calibration_argv('imu', 'stock')
        with pytest.raises(ValueError):
            pa.calibration_argv('dynamics', 'check')
        with pytest.raises(ValueError):
            pa.calibration_argv('nope', 'calibrate')

    def test_read_progress(self, pa, tmp_path):
        path = tmp_path / 'p.jsonl'
        path.write_text('{"kind": "stage"}\nnot json\n{"kind": "plot"}\n')
        got = pa.read_progress(0, path)
        assert [e['kind'] for e in got['events']] == ['stage', 'plot'] and got['next'] == 3
        assert pa.read_progress(2, path)['events'] == [{'kind': 'plot'}]
        assert pa.read_progress(0, tmp_path / 'none')['next'] == 0

    def test_every_tool_emits_a_plot(self):
        tools = ROOT / 'scripts' / 'calibration'
        for name in ('calibrate_mag', 'calibrate_lidar', 'calibrate_camera', 'calibrate_odom',
                     'calibrate_steering', 'calibrate_dynamics', 'calibrate_common'):  # fmt: skip
            assert 'progress.plot(' in (tools / f'{name}.py').read_text(), name


def test_page_gives_the_reasons_of_the_stored_values_only():
    pa = load_script('profile_app')
    row = {'name': 'reverse drift', 'measured': '+7.20 deg/m (left)', 'limit': 'within 5 deg/m',
           'status': 'WARN', 'advice': 'Run the check again'}  # fmt: skip
    result = {'values': 'a', 'reasons': [row]}
    assert pa.check_reasons(result, 'a') == [
        {
            'text': 'Reverse drift: +7.20 deg/m (left)',
            'limit': 'within 5 deg/m',
            'status': 'WARN',
            'advice': 'Run the check again',
        }
    ]
    assert pa.check_reasons(result, 'b') == [] and pa.check_reasons(None, 'a') == []
    assert pa.check_reasons({'values': 'a'}, 'a') == []
    bare = {'values': 'a', 'reasons': [{**row, 'advice': 'racecar calibrate lidar'}]}
    assert pa.check_reasons(bare, 'a')[0]['advice'] == ''
