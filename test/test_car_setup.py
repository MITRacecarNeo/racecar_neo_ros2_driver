"""scripts/car_setup.py: the guided first setup (`racecar setup car`)."""

import json
from pathlib import Path
import subprocess

from conftest import load_script
import pytest
import yaml

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'


@pytest.fixture
def cs():
    return load_script('car_setup')


def write_car(path, data):
    path.mkdir(parents=True, exist_ok=True)
    (path / 'car.yaml').write_text(yaml.safe_dump(data))


class FakeCar:
    """The car state a check reads, set per test."""

    def __init__(self, cs, **kw):
        self.real = cs.Car()
        self.values = kw

    def __getattr__(self, name):
        if name in self.values:
            value = self.values[name]
            return lambda: value
        return getattr(self.real, name)


class TestIdentity:
    def test_needs_name_number_and_hostname(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        assert not cs.check_identity(cs.Car()).done
        write_car(car_profile_dir, {'name': 'bill', 'id': 0})
        car = FakeCar(cs, static_hostname='racecar-neo')
        assert 'not set to racecar-neo-0' in cs.check_identity(car).detail
        car = FakeCar(cs, static_hostname='racecar-neo-0')
        assert cs.check_identity(car).done
        write_car(car_profile_dir, {'name': 'bill', 'nickname': 'Bill', 'id': 0})
        assert cs.check_identity(FakeCar(cs, static_hostname='racecar-neo-0')).detail == (
            'bill (Bill), number 0, racecar-neo-0'
        )

    def test_run_writes_name_number_and_sets_the_hostname(self, cs, car_profile_dir, monkeypatch):
        answers = iter(['racecar-neo-10', 'Diana', '99', '10'])
        monkeypatch.setattr('builtins.input', lambda prompt='': next(answers))
        calls = []

        def run(argv, **kw):
            calls.append(argv)
            return subprocess.CompletedProcess(argv, 0, '', '')

        monkeypatch.setattr(cs.subprocess, 'run', run)
        monkeypatch.setattr(cs, 'read_text', lambda path: '127.0.0.1\tlocalhost\n')
        assert cs.run_identity(cs.Car()) == 0
        info = yaml.safe_load((car_profile_dir / 'car.yaml').read_text())
        assert info['name'] == 'racecar-neo-10' and info['nickname'] == 'Diana'
        assert info['id'] == 10
        assert ['sudo', 'hostnamectl', 'set-hostname', 'racecar-neo-10'] in calls
        assert ['sudo', 'tee', '/etc/hosts'] in calls


class TestChecks:
    def test_access_point_needs_this_cars_number_and_the_connection(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill', 'id': 0})
        car = FakeCar(cs, networking={'RACECAR_AP_ID': '3'}, active_connections=[])
        assert cs.check_access_point(car).detail == 'set for car 3'
        car = FakeCar(cs, networking={}, active_connections=[])
        assert cs.check_access_point(car).detail == 'not set up'
        car = FakeCar(cs, networking={'RACECAR_AP_ID': '0'}, active_connections=[])
        assert cs.check_access_point(car).detail == 'not running'
        car = FakeCar(cs, networking={'RACECAR_AP_ID': '0'}, active_connections=['racecar-neo-ap'])
        assert cs.check_access_point(car).done

    def test_reboot_waits_for_a_new_hostname(self, cs, car_profile_dir, monkeypatch):
        flag = car_profile_dir / 'reboot_needed'
        monkeypatch.setattr(cs.data_root, 'REBOOT_FILE', flag)
        monkeypatch.setattr(cs, 'read_text', lambda path: '')
        car = FakeCar(cs, static_hostname='racecar-neo-10', hostname='racecar-neo', data_root='')
        assert cs.check_reboot(car).detail == 'needed for the new hostname'
        car = FakeCar(cs, static_hostname='racecar-neo-10', hostname='racecar-neo-10')
        assert cs.check_reboot(car).done
        flag.parent.mkdir(parents=True, exist_ok=True)
        flag.touch()
        assert cs.check_reboot(car).detail == 'needed for the NVMe drive'

    def test_firmware_against_the_pin(self, cs, car_profile_dir, monkeypatch):
        monkeypatch.setattr(cs, 'pinned', lambda: {'teensy': {'version': '0.9.2'}})
        assert cs.check_firmware(FakeCar(cs, about={'firmware': '0.9.2'})).done
        assert cs.check_firmware(FakeCar(cs, about={'firmware': '0.9.1'})).detail == (
            '0.9.1 installed, 0.9.2 needed'
        )
        assert 'teleop' in cs.check_firmware(FakeCar(cs, about={})).detail
        monkeypatch.setattr(cs, 'pinned', lambda: {})
        assert 'racecar build' in cs.check_firmware(FakeCar(cs, about={})).detail

    def test_esc_and_record_need_their_fields(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'record': {'esc_model': 'x'}})
        assert cs.check_esc(cs.Car()).detail == 'not recorded'
        full = {key: 'v' for key, _, _ in cs.RECORD_FIELDS}
        write_car(car_profile_dir, {'record': full})
        assert cs.check_esc(cs.Car()) == cs.Result(True, 'recorded, throttle calibration v')
        assert cs.check_record(cs.Car()).done

    def test_health_needs_power_and_link(self, cs, car_profile_dir, tmp_path, monkeypatch):
        from racecar_neo_ros2_driver import data_root

        health = tmp_path / 'health'
        monkeypatch.setattr(data_root, 'data_dir', lambda sub=None: health)
        monkeypatch.setattr(cs.sysinfo, 'installed_at', lambda: '')

        def report(stamp, *checks):
            run = health / stamp
            run.mkdir(parents=True)
            rows = [{'group': g, 'status': status} for g, status in checks]
            (run / 'report.json').write_text(json.dumps({'time': stamp, 'checks': rows}))

        assert cs.check_health(cs.Car()).detail == 'power and link not run'
        report('1', ('power', 'WARN'))
        assert cs.check_health(cs.Car()).detail == 'link not run'
        report('2', ('link', 'OK'))
        assert cs.check_health(cs.Car()).done
        report('3', ('poke', 'FAIL'))
        assert cs.check_health(cs.Car()) == cs.Result(True, 'passed 1')
        report('4', ('power', 'FAIL'))
        assert cs.check_health(cs.Car()).detail == 'power failed (4)'
        report('5', ('power', 'OK'))
        assert cs.check_health(cs.Car()) == cs.Result(True, 'passed 2')


class TestState:
    def test_passing_check_records_and_a_failing_one_clears(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        step = cs.Step('nvme', 'NVMe', lambda car: cs.Result(True, 'ok'), lambda car: 0)
        assert cs.evaluate(cs.Car(), step)[0]
        assert yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['setup']['nvme']
        step = cs.Step('nvme', 'NVMe', lambda car: cs.Result(False, 'gone'), lambda car: 0)
        assert not cs.evaluate(cs.Car(), step)[0]
        assert 'nvme' not in (yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['setup'])

    def test_marked_done_stays_done(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        cs.mark(cs.Car(), 'esc', 'user')
        step = cs.Step('esc', 'ESC', lambda car: cs.Result(False, 'not recorded'), lambda car: 0)
        done, by, detail = cs.evaluate(cs.Car(), step)
        assert done and by == 'user' and detail == 'marked done'

    def test_complete_only_with_every_step(self, cs):
        setup = {k: {'done': 'now', 'by': 'user'} for k in cs.STEP_KEYS}
        assert cs.setup_complete({'setup': setup})
        setup.pop('record')
        assert not cs.setup_complete({'setup': setup})
        assert cs.open_steps({'setup': setup}) == ['Car record']

    def test_other_car_yaml_keys_survive(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill', 'terminal': {'allow_lan': True}})
        cs.update_car({'record': {'motor': 'm'}})
        cs.update_car({'record': {'servo': 's'}})
        info = yaml.safe_load((car_profile_dir / 'car.yaml').read_text())
        assert info['terminal'] == {'allow_lan': True}
        assert info['record'] == {'motor': 'm', 'servo': 's'}


class TestMeasurements:
    def test_stock_kept_writes_nothing(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        monkeypatch.setattr('builtins.input', lambda prompt='': '')
        assert cs.run_measurements(cs.Car()) == 0
        assert not (car_profile_dir / 'params' / 'frames.yaml').exists()
        assert (
            yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['setup']['measurements'][
                'note'
            ]
            == 'stock'
        )

    def test_changed_values_written(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        answers = iter(['n', '240', '', '', '', '', ''])
        monkeypatch.setattr('builtins.input', lambda prompt='': next(answers))
        cs.run_measurements(cs.Car())
        frames = yaml.safe_load((car_profile_dir / 'params' / 'frames.yaml').read_text())
        assert frames == {'laser_x_mm': 240.0}


def test_racecar_setup_car_dispatches():
    tool = (SCRIPTS / 'racecar-tool.sh').read_text()
    assert 'python3 "$pkg_dir/scripts/car_setup.py" "$@"' in tool
    assert 'compgen -W "all car services' in tool


@pytest.mark.parametrize(
    'car_id, address',
    [('0', '192.168.52.200/24'), ('7', '192.168.52.207/24'), ('54', '192.168.52.254/24'),
     ('55', '192.168.52.200/24'), ('', '192.168.52.200/24')],
)  # fmt: skip
def test_eth_address_from_the_car_number(car_id, address):
    script = f'source "{SCRIPTS / "setup_lib.sh"}"; eth_static_default "{car_id}"'
    out = subprocess.run(['bash', '-c', script], capture_output=True, text=True)
    assert out.stdout.strip() == address


def test_both_networking_scripts_use_it():
    for name in ('setup_networking.sh', 'setup_eth.sh'):
        text = (SCRIPTS / name).read_text()
        assert 'eth_static_default "${RACECAR_AP_ID:-}"' in text, name


class TestOutput:
    def test_checklist_rows_like_racecar_status(self, cs, car_profile_dir, capsys, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        steps = (
            cs.Step('a', 'Hardware connection check', lambda car: cs.Result(True, ''), None),
            cs.Step('b', 'Car record', lambda car: cs.Result(False, '4 fields empty'), None),
        )
        monkeypatch.setattr(cs, 'STEPS', steps)
        monkeypatch.setattr(cs, 'use_color', lambda: False)
        cs.checklist(cs.Car())
        assert capsys.readouterr().out.splitlines() == [
            '  [DONE]  Hardware connection check',
            '  [OPEN]  Car record                 4 fields empty',
        ]

    def test_prompt_uses_the_calibration_wording(self, cs):
        calibrate = load_script('calibrate')
        assert calibrate.RUN_PROMPT == 'Press Enter to run, s to skip, and q to stop: '
        assert cs.STEP_PROMPT == (
            'Press Enter to run or confirm a step, d to mark done, s to skip, and q to stop'
        )

    def test_no_detail_repeats_its_step_name(self, cs):
        names = {s.title.lower() for s in cs.STEPS}
        assert 'hardware connection check' in names
        assert all('every device answers' not in n for n in names)


class TestUnknownAndOptional:
    def test_unreadable_check_keeps_a_done_step(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        cs.mark(cs.Car(), 'firmware', 'check')
        step = cs.Step(
            'firmware',
            'Teensy firmware',
            lambda car: cs.Result(False, 'no read', unknown=True),
            None,
        )
        assert not cs.evaluate(cs.Car(), step)[0]
        assert 'firmware' in yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['setup']

    def test_idle_current_optional_and_count_wording(self, cs, car_profile_dir):
        record = {key: 'v' for key, _, _ in cs.RECORD_FIELDS}
        record['idle_current'] = ''
        write_car(car_profile_dir, {'record': record})
        assert cs.check_record(cs.Car()).done
        record['motor'] = ''
        write_car(car_profile_dir, {'record': record})
        assert cs.check_record(cs.Car()).detail == '1 field empty'


def test_failed_step_prints_its_handbook_link(cs, car_profile_dir, capsys, monkeypatch):
    write_car(car_profile_dir, {'name': 'bill'})
    step = cs.Step(
        'nvme', 'NVMe data drive', lambda car: cs.Result(False, 'no drive found'), lambda car: 0
    )
    monkeypatch.setattr(cs.Car, 'hostname', lambda self: 'racecar-neo-0')
    monkeypatch.setattr(cs, 'STEPS', (step,))
    monkeypatch.setattr(cs, 'lock_path', lambda: car_profile_dir / 'setup.lock')
    cs.run_step(cs.Car(), step)
    out = capsys.readouterr().out
    assert 'Handbook: http://racecar-neo-0.local:8088/handbook/installation#nvme' in out


class TestPageSupport:
    def test_set_answers_replace_prompts(self, cs, monkeypatch, capsys):
        monkeypatch.setattr(cs, 'ANSWERS', {'name': 'bill'})
        monkeypatch.setattr('builtins.input', lambda prompt='': pytest.fail('asked'))
        assert cs.ask('Car name', 'x', 'name') == 'bill'
        assert 'Car name: bill' in capsys.readouterr().out

    def test_bad_preset_number_stops(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        monkeypatch.setattr(cs, 'ANSWERS', {'name': 'b', 'nickname': '', 'id': '99'})
        assert cs.run_identity(cs.Car()) == 2

    def test_main_parses_set(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        monkeypatch.setattr(cs, 'ANSWERS', {})
        monkeypatch.setattr(cs, 'run_step', lambda car, step: 0)
        assert cs.main(['record', '--set', 'motor=M', '--set', 'note=a=b']) == 0
        assert cs.ANSWERS == {'motor': 'M', 'note': 'a=b'}

    def test_step_lock(self, cs, tmp_path):
        path = tmp_path / 'lock'
        with cs.step_lock('nvme', path):
            assert 'nvme' in path.read_text()
            with pytest.raises(cs.Busy, match='nvme'):
                with cs.step_lock('firmware', path):
                    pass
        with cs.step_lock('firmware', path):
            pass

    def test_firmware_release_and_checksum(self, cs):
        name, hex_url, sums_url = cs.firmware_release('v0.9.2')
        assert name == 'racecar-pit-firmware-v0.9.2-teensy41.hex'
        assert hex_url.endswith('/releases/download/v0.9.2/' + name)
        assert sums_url.endswith('/v0.9.2/SHA256SUMS')
        import hashlib

        data = b':10000000'
        sums = f'{hashlib.sha256(data).hexdigest()}  {name}\n'
        assert cs.checksum_ok(data, sums, name)
        assert not cs.checksum_ok(data + b'x', sums, name)
        assert not cs.checksum_ok(data, sums, 'other.hex')

    def test_groups_follow_the_step_order(self, cs):
        assert [k for _, _, group in cs.STEP_GROUPS for k in group] == cs.STEP_KEYS
        assert all(k in cs.STEP_TIME for k in cs.STEP_KEYS)

    def test_a_step_waits_only_for_earlier_ones(self, cs):
        order = cs.STEP_KEYS.index
        assert all(order(n) < order(k) for k, needs in cs.NEEDS.items() for n in needs)

    def test_fields(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill', 'id': 3, 'record': {'motor': 'M'}})
        car = cs.Car()
        assert [f['key'] for f in cs.step_fields(car, 'identity')] == ['name', 'nickname', 'id']
        record = {f['key']: f['value'] for f in cs.step_fields(car, 'record')}
        assert record['motor'] == 'M' and 'esc_model' not in record
        assert [f['key'] for f in cs.step_fields(car, 'esc')] == list(cs.ESC_FIELDS)
        assert cs.step_fields(car, 'measurements')[0]['kind'] == 'yes-no'

    def test_reboot_only_with_the_answer(self, cs, monkeypatch):
        calls = []
        monkeypatch.setattr(
            cs.subprocess,
            'run',
            lambda argv, **kw: calls.append(argv) or subprocess.CompletedProcess(argv, 0),
        )
        monkeypatch.setattr(cs, 'ANSWERS', {})
        cs.run_reboot(cs.Car())
        assert calls == []
        monkeypatch.setattr(cs, 'ANSWERS', {'reboot': 'yes'})
        cs.run_reboot(cs.Car())
        assert calls == [['sudo', 'reboot']]


class TestDrive:
    @pytest.fixture
    def make(self, cs, monkeypatch, tmp_path):
        disk = load_script('racecar_disk')
        monkeypatch.setattr(cs.data_root, 'fallback', lambda: tmp_path / 'home_data')

        def car(state, root=''):
            part = disk.Partition('/dev/nvme0n1p1', 'ntfs', 'Photos', size=499 * 10**9)
            drive = disk.Drive('/dev/nvme0n1', 500 * 10**9, 'CT500', 'ABC', [part])
            found = None if state == 'none' else drive
            return FakeCar(cs, drive=found, drive_state=state, data_root=root)

        return car

    def test_check(self, cs, make):
        assert cs.check_nvme(make('ready', '/mnt/nvme/data')).done
        for state, detail in cs.DRIVE_STATES.items():
            result = cs.check_nvme(make(state, '/home/racecar/data'))
            assert (result.done, result.detail) == (False, detail)

    def test_only_other_data_asks_for_the_erase(self, cs, make):
        kinds = {
            state: [(f['key'], f['kind']) for f in cs.step_fields(make(state), 'nvme')]
            for state in cs.DRIVE_STATES
        }
        serial = ('serial', 'hidden')
        assert kinds['none'] == []
        assert kinds['blank'] == kinds['ours'] == kinds['ready'] == [serial]
        assert kinds['other'] == [serial, ('erase', 'must')]
        note = cs.step_note(make('other'), 'nvme')
        assert note == 'CT500, 500.0 GB. Contents: Photos (ntfs, 499.0 GB)'

    def test_copy_offered_when_the_card_has_data(self, cs, make, tmp_path):
        (tmp_path / 'home_data' / 'maps').mkdir(parents=True)
        assert 'copy' in [f['key'] for f in cs.step_fields(make('blank'), 'nvme')]
        assert 'copy' not in [f['key'] for f in cs.step_fields(make('ready'), 'nvme')]

    @pytest.mark.parametrize(
        'answers, argv',
        [
            ({}, ('disk', 'setup')),
            ({'serial': 'A'}, ('disk', 'setup', '--yes')),
            ({'serial': 'A', 'erase': 'n', 'copy': 'y'}, ('disk', 'setup', '--yes', '--copy')),
            ({'serial': 'A', 'erase': 'y'}, ('disk', 'setup', '--yes', '--erase=A')),
        ],
    )
    def test_run(self, cs, monkeypatch, answers, argv):
        calls = []
        monkeypatch.setattr(cs, 'shell', lambda *a: calls.append(a) or 0)
        monkeypatch.setattr(cs, 'ANSWERS', answers)
        assert cs.run_nvme(cs.Car()) == 0 and calls == [argv]


class TestCalibrationStep:
    def test_optional_dynamics_and_stock(self, cs):
        steps = [s.key for s in cs.load_calibrate().STEPS]
        done = dict.fromkeys(steps, 'calibrated')
        car = FakeCar(cs, calibrations={**done, 'dynamics': 'default'})
        assert cs.check_calibration(car).done and cs.stock_choices(car) == ['dynamics']
        car = FakeCar(cs, calibrations={**done, 'steering': 'stock'})
        assert cs.check_calibration(car).detail == 'stock values: steering'
        assert cs.step_fields(car, 'calibration') == []
        car = FakeCar(cs, calibrations={**done, 'imu': 'default'})
        assert not cs.check_calibration(car).done and cs.stock_choices(car) == []

    def test_page_run_sets_the_stock_values_only(self, cs, monkeypatch):
        calls = []
        monkeypatch.setattr(cs, 'shell', lambda *a: calls.append(a) or 0)
        monkeypatch.setattr(cs, 'ANSWERS', {'stock': 'y'})
        car = FakeCar(cs, calibrations={'imu': 'default', 'steering': 'default'})
        assert cs.run_calibration(car) == 0
        assert calls == [('calibrate', 'stock', 'steering', '--yes')]


@pytest.mark.parametrize('present', [True, False])
def test_extras_installs_a_missing_car_model_and_goes_on_without_it(
    cs, monkeypatch, tmp_path, present
):
    calls = []
    monkeypatch.setattr(cs, 'shell', lambda *a: calls.append(a) or 1)
    monkeypatch.setattr(cs, 'student_library', lambda: tmp_path)
    monkeypatch.setattr(cs, 'realsense_firmware', lambda: '')
    monkeypatch.setattr(cs.car_model, 'model_path', lambda: tmp_path if present else None)
    assert cs.run_extras(FakeCar(cs)) == 0
    assert calls == ([] if present else [('setup', 'model')])


@pytest.mark.parametrize(
    'have,flash',
    [
        ('5.16.0.1', True),
        ('5.9.0.9', True),
        ('5.17.0.9', False),
        ('5.17.0.10', False),
        ('', False),
    ],
)
def test_extras_updates_only_an_older_camera(cs, monkeypatch, tmp_path, have, flash):
    calls = []
    monkeypatch.setattr(cs, 'shell', lambda *a: calls.append(a) or 0)
    monkeypatch.setattr(cs, 'student_library', lambda: tmp_path)
    monkeypatch.setattr(cs, 'realsense_firmware', lambda: have)
    monkeypatch.setattr(cs, 'pinned', lambda: {'realsense': {'version': '5.17.0.9'}})
    monkeypatch.setattr(cs.car_model, 'model_path', lambda: tmp_path)
    assert cs.check_extras(FakeCar(cs)).done is not flash
    assert cs.run_extras(FakeCar(cs)) == 0
    assert calls == ([('setup', 'realsense')] if flash else [])


def test_health_ignores_another_cars_and_older_reports(cs, monkeypatch, tmp_path):
    monkeypatch.setattr(cs.sysinfo, 'board_id', lambda: 'mine')
    monkeypatch.setattr(cs.sysinfo, 'installed_at', lambda: '2026-12-01 00:00:00')
    reports = [
        ('1', {'time': '2026-12-02 00:00:00', 'board': 'mine'}, 'power'),
        ('2', {'time': '2026-12-03 00:00:00', 'board': 'other'}, 'link'),
        ('3', {'time': '2026-11-03 00:00:00', 'board': 'mine'}, 'link'),
        ('4', {'time': '2026-11-04 00:00:00'}, 'link'),
        ('5', {'time': '2026-12-04 00:00:00'}, 'nvme'),
    ]
    for name, head, group in reports:
        (tmp_path / name).mkdir()
        body = {**head, 'checks': [{'group': group, 'status': 'OK'}]}
        (tmp_path / name / 'report.json').write_text(json.dumps(body))
    assert set(cs.newest_health(tmp_path)) == {'power', 'nvme'}


def test_setup_installs_the_flashing_tool():
    assert 'teensy-loader-cli' in (SCRIPTS / 'setup_dev_tools.sh').read_text()
    assert '00-teensy.rules' in (SCRIPTS / 'setup_udev.sh').read_text()
    assert (SCRIPTS / 'udev' / '00-teensy.rules').read_text().count('16c0') >= 4
