"""The recording engine behind `racecar log`: record lease, options, status, supervisor."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

from conftest import load_script, SCRIPTS
import pytest
from racecar_neo_ros2_driver import mission_data, record_lease

rl = load_script('racecar_log')
sup = load_script('log_supervisor')

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def lease_dir(tmp_path, monkeypatch):
    where = tmp_path / 'run'
    where.mkdir()
    monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(where))
    return where


def start_args(**over):
    args = {
        'groups': None, 'topics': None, 'exclude': None, 'storage': None,
        'compression': None, 'split_size': None, 'split_time': None, 'stop_size': None,
        'stop_after': None, 'notes': None, 'surface': None, 'owner': 'cli',
        'map': None, 'mapping_session': None,
    }  # fmt: skip
    args.update(over)
    return SimpleNamespace(**args)


class TestRecordLease:
    def test_one_recorder_at_a_time(self, lease_dir):
        first = record_lease.lease('capture', 'a')
        second = record_lease.lease('planner', 'b')
        assert first.take()
        assert not second.take()
        found = record_lease.holder()
        assert found.name == 'Data Capture'
        assert record_lease.kind_of(found.owner) == 'capture'
        assert record_lease.refused(found) == 'Recording by Data Capture.'
        first.release()
        assert second.take()

    def test_same_kind_is_not_the_same_holder(self, lease_dir):
        assert record_lease.lease('cli', 'a').take()
        assert not record_lease.lease('cli', 'b').take()

    def test_stale_holder_is_free(self, lease_dir):
        clock = [100.0]
        old = record_lease.lease('cli', 'a', clock=lambda: clock[0])
        assert old.take()
        clock[0] += 5.0
        assert record_lease.holder(now=clock[0]) is None
        assert record_lease.lease('capture', 'b', clock=lambda: clock[0]).take()

    def test_separate_from_the_drive_lease(self, lease_dir):
        from racecar_neo_ros2_driver.drive_lease import DriveLease

        assert DriveLease('webteleop', 'Web Teleop').take()
        assert record_lease.lease('cli', 'a').take()

    def test_heartbeat_keeps_and_releases(self, lease_dir):
        beat = record_lease.Heartbeat(record_lease.lease('calibration', 'x'), period=0.05)
        assert beat.lease.take()
        beat.start()
        time.sleep(1.3)
        assert record_lease.holder() is not None and not beat.lost
        beat.stop()
        assert record_lease.holder() is None


class TestOptions:
    @pytest.mark.parametrize(
        'text,kind,value',
        [('90', 'time', 90), ('90s', 'time', 90), ('10m', 'time', 600), ('1h', 'time', 3600),
         ('500mb', 'size', 5e8), ('2G', 'size', 2e9), ('1.5gb', 'size', 1.5e9),
         ('750M', 'size', 7.5e8)],
    )  # fmt: skip
    def test_amounts(self, text, kind, value):
        assert rl.parse_amount(text, kind) == pytest.approx(value)

    @pytest.mark.parametrize(
        'text,kind',
        [
            ('', 'time'),
            ('-1', 'time'),
            ('5x', 'time'),
            ('10', 'size'),
            ('0mb', 'size'),
            ('3h', 'size'),
        ],
    )
    def test_bad_amounts(self, text, kind):
        with pytest.raises(ValueError):
            rl.parse_amount(text, kind)

    def test_split_and_storage_config(self):
        argv = rl.build_record_argv('/b', ['/scan'], split_bytes=5e8, split_sec=300,
                                    storage_config='/p/log.storage.yaml')  # fmt: skip
        assert argv[argv.index('--max-bag-size') + 1] == '500000000'
        assert argv[argv.index('--max-bag-duration') + 1] == '300'
        assert argv[argv.index('--storage-config-file') + 1] == '/p/log.storage.yaml'

    def test_compression_is_lz4_or_none(self):
        assert rl.COMPRESSIONS == ('none', 'lz4')
        assert rl.storage_config_text('lz4') == 'compression: "Lz4"\n'
        assert rl.storage_config_text('none') is None

    def test_groups_and_topics(self):
        args = start_args(groups=['lidar,commands'], topics=['/x', '/scan'])
        spec, problem = rl.start_spec(args)
        assert problem is None
        assert spec['groups'] == ['lidar', 'commands']
        assert spec['topics'][0] == '/scan' and spec['topics'][-1] == '/x'
        assert spec['topics'].count('/scan') == 1

    def test_unknown_group(self):
        spec, problem = rl.start_spec(start_args(groups=['gone']))
        assert spec is None and 'no such group: gone' in problem

    def test_exclude_filters_a_topic_list(self):
        args = start_args(topics=['/tf', '/tf_static', '/scan'], exclude=['/tf.*'])
        spec, problem = rl.start_spec(args)
        assert problem is None and spec['topics'] == ['/scan']
        # rosbag2 exits at once on --exclude-regex beside --topics.
        assert '--exclude-regex' not in rl.build_record_argv('/b', spec['topics'], spec['exclude'])
        assert '--exclude-regex' in rl.build_record_argv('/b', [], ['/tf.*'])

    @pytest.mark.parametrize('pattern, problem', [('/', 'no topics left to record'),
                                                  ('(', "not a pattern: '('")])  # fmt: skip
    def test_exclude_problems(self, pattern, problem):
        assert rl.start_spec(start_args(topics=['/scan'], exclude=[pattern])) == (None, problem)

    def test_a_recorder_that_quits_is_not_a_start(self, tmp_path, lease_dir, monkeypatch, capsys):
        quits = [sys.executable, '-c', "print('bad argument'); raise SystemExit(2)"]
        monkeypatch.setattr(rl, 'build_record_argv', lambda *a, **k: quits)
        monkeypatch.setattr(rl, 'min_free_bytes', lambda: 0)
        path = os.pathsep.join([str(ROOT), str(SCRIPTS), os.getenv('PYTHONPATH', '')])
        monkeypatch.setenv('PYTHONPATH', path)
        assert rl.main(['start', 'x', '--topics', '/scan', '--dir', str(tmp_path / 'b')]) == 1
        err = capsys.readouterr().err
        assert 'could not start the recorder' in err and 'bad argument' in err
        assert rl.read_state() is None

    def test_lz4_needs_mcap(self):
        _spec, problem = rl.start_spec(start_args(storage='sqlite3', compression='lz4'))
        assert problem == 'lz4 compression needs mcap storage'

    def test_limits(self):
        spec, _ = rl.start_spec(start_args(split_size='1gb', stop_after='10m', stop_size='2g'))
        assert spec['limits'] == {'split_bytes': 1e9, 'stop_sec': 600, 'stop_bytes': 2e9}
        _spec, problem = rl.start_spec(start_args(stop_after='soon'))
        assert problem == "not a time: 'soon'"


class TestTerrainGroup:
    def test_terrain_is_a_group_but_not_in_the_planner(self):
        config = mission_data.load_config(ROOT / 'config')
        assert 'terrain' in config['groups']
        assert 'terrain' not in [g['id'] for g in mission_data.groups_view(config)]
        topics = mission_data.topics(config, ['terrain'])
        assert topics[:3] == ['/mux_out', '/motor', '/encoder/speed']
        assert '/imu/lsm9ds1/raw' in topics and '/map' in topics
        assert not [t for t in topics if t.startswith('/camera')]


def test_link_group_holds_what_a_simulator_replays():
    config = mission_data.load_config(ROOT / 'config')
    assert 'link' not in [g['id'] for g in mission_data.groups_view(config)]
    topics = mission_data.topics(config, ['link'])
    assert {'/mux/state', '/odom/integrated', '/autonomy/pose', '/map', '/scan', '/tf',
            '/tf_static', '/racecar/info'} <= set(topics)  # fmt: skip
    assert not [t for t in topics if t.startswith('/camera')]


def bag_with(tmp_path, name='20261209_100000_run', files=1, meta=None):
    bag = tmp_path / name
    bag.mkdir(parents=True)
    for k in range(files):
        (bag / f'{name}_{k}.mcap').write_bytes(b'x' * 1000)
    if meta is not None:
        (bag / 'recording.json').write_text(json.dumps(meta))
    return bag


class TestStatusRecord:
    def test_fields(self, tmp_path):
        bag = bag_with(tmp_path, files=2, meta={'notes': 'lap', 'surface': 'wood floor'})
        log = tmp_path / 'r.log'
        log.write_text("Subscribed to topic '/scan'\nSubscribed to topic '/odom'\n")
        state = {'bag': str(bag), 'name': bag.name, 'owner': 'capture', 'pid': 1,
                 'started': time.time() - 10, 'topics': ['/scan', '/odom', '/imu'],
                 'groups': ['lidar'], 'stdout': str(log), 'limits': {'stop_sec': 60}}  # fmt: skip
        rec = rl.status_record(state, min_free=0)
        assert rec['owner_name'] == 'Data Capture'
        assert rec['files'] == 2 and rec['size_bytes'] == rl.dir_size(bag)
        assert (rec['subscribed'], rec['asked']) == (2, 3)
        assert rec['notes'] == 'lap' and rec['surface'] == 'wood floor'
        assert rec['limits'] == {'stop_sec': 60}
        assert rec['elapsed_sec'] == pytest.approx(10, abs=1)

    def test_all_topics(self, tmp_path):
        bag = bag_with(tmp_path)
        rec = rl.status_record({'bag': str(bag), 'started': time.time(), 'topics': []})
        assert rec['topics'] == 'all' and rec['asked'] is None and rec['owner'] == 'cli'

    def test_stop_reasons(self):
        rec = {'free_bytes': 5e9, 'size_bytes': 1e9, 'elapsed_sec': 30}
        assert sup.stop_reason(rec, {'min_free': 2e9}) is None
        assert sup.stop_reason({**rec, 'free_bytes': 1e9}, {'min_free': 2e9}) == 'storage'
        assert sup.stop_reason(rec, {'limits': {'stop_bytes': 1e9}}) == 'size'
        assert sup.stop_reason(rec, {'limits': {'stop_sec': 30}}) == 'time'
        assert sup.stop_reason(rec, {'limits': {'stop_sec': 31}}) is None


class TestBags:
    def test_rows(self, tmp_path):
        plain = bag_with(tmp_path, '20261209_100000_run', meta={'owner': 'capture', 'notes': 'n'})
        (plain / 'metadata.yaml').write_text(
            'rosbag2_bagfile_information:\n  duration: {nanoseconds: 12500000000}\n'
            '  message_count: 40\n  storage_identifier: mcap\n'
            '  topics_with_message_count: [{}, {}]\n'
        )
        cal = bag_with(tmp_path, '20261109_121300_steer_c0')
        mission = bag_with(tmp_path, '20261125_155456_mission_apt')
        (mission / 'events.jsonl').write_text('')
        row = rl.bag_row(plain, recording=str(plain))
        assert row['duration_sec'] == 12.5 and row['messages'] == 40 and row['topics'] == 2
        assert row['owner'] == 'capture' and row['notes'] == 'n' and row['recording']
        assert not row['calibration'] and not row['mission']
        assert rl.bag_row(cal)['calibration']
        assert rl.bag_row(mission)['mission']
        assert rl.bag_row(bag_with(tmp_path, 'x', meta={'owner': 'calibration'}))['calibration']

    def test_list_json(self, tmp_path, capsys):
        bag_with(tmp_path, 'a')
        assert rl.main(['list', '--dir', str(tmp_path), '--json']) == 0
        assert [r['name'] for r in json.loads(capsys.readouterr().out)] == ['a']

    def test_space_report(self, tmp_path, monkeypatch):
        for k in range(7):
            bag = bag_with(tmp_path, f'b{k}')
            (bag / 'big').write_bytes(b'x' * (k * 100))
        usage = SimpleNamespace(total=100e9, free=5e9)
        monkeypatch.setattr(rl.shutil, 'disk_usage', lambda _p: usage)
        report = rl.space_report(tmp_path)
        assert report['low'] and report['used'] == pytest.approx(0.95)
        assert [r['name'] for r in report['largest']] == ['b6', 'b5', 'b4', 'b3', 'b2']
        usage.free = 50e9
        assert not rl.space_report(tmp_path)['low']


class TestNoteAndDelete:
    def test_note(self, tmp_path):
        bag = bag_with(tmp_path, 'a')
        argv = ['note', 'a', 'second lap', '--surface', 'tile', '--dir', str(tmp_path)]
        assert rl.main(argv) == 0
        assert rl.read_recording(bag) == {'notes': 'second lap', 'surface': 'tile'}
        assert rl.main(['note', 'gone', 'x', '--dir', str(tmp_path)]) == 1
        assert rl.main(['note', 'a', '--dir', str(tmp_path)]) == 1

    def test_delete(self, tmp_path, monkeypatch):
        bag = bag_with(tmp_path, 'a')
        (tmp_path / 'a.record.log').write_text('')
        monkeypatch.setattr(rl.sys.stdin, 'isatty', lambda: False)
        assert rl.main(['delete', 'a', '--dir', str(tmp_path)]) == 1
        assert bag.exists()
        assert rl.main(['delete', 'a', '--yes', '--dir', str(tmp_path)]) == 0
        assert not bag.exists() and not (tmp_path / 'a.record.log').exists()

    @pytest.mark.parametrize('name', ['..', '.', 'a/b', '', 'gone'])
    def test_delete_refuses_other_paths(self, tmp_path, name):
        (tmp_path / 'a' / 'b').mkdir(parents=True)
        assert rl.main(['delete', name, '--yes', '--dir', str(tmp_path / 'a')]) == 1
        assert (tmp_path / 'a' / 'b').exists()

    def test_delete_refuses_the_running_bag(self, tmp_path, lease_dir):
        bag_with(tmp_path, 'a')
        assert record_lease.lease('calibration', 'a').take()
        assert rl.main(['delete', 'a', '--yes', '--dir', str(tmp_path)]) == 1
        assert (tmp_path / 'a').exists()


FAKE_RECORDER = """
import os, signal, sys, time
out = sys.argv[1]
os.makedirs(out, exist_ok=True)
print("Subscribed to topic '/scan'", flush=True)
def stop(*_):
    open(os.path.join(out, 'metadata.yaml'), 'w').write('finalized')
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
while True:
    with open(os.path.join(out, 'x_0.mcap'), 'ab') as f:
        f.write(b'x' * 1000)
    time.sleep(0.05)
"""


def run_supervisor(tmp_path, **spec_over):
    bag = tmp_path / 'bags' / 'rec'
    bag.parent.mkdir()
    fake = tmp_path / 'fake_recorder.py'
    fake.write_text(FAKE_RECORDER)
    spec = {'name': 'rec', 'bag': str(bag), 'stdout': str(tmp_path / 'rec.record.log'),
            'argv': [sys.executable, str(fake), str(bag)], 'owner': 'capture',
            'topics': ['/scan'], 'groups': ['lidar'], 'min_free': 0, 'limits': {},
            'notes': 'first', 'surface': 'wood floor', **spec_over}  # fmt: skip
    path = os.pathsep.join([str(ROOT), str(SCRIPTS), os.environ.get('PYTHONPATH', '')])
    env = {**os.environ, 'PYTHONPATH': path}
    out = open(spec['stdout'], 'wb')
    proc = subprocess.Popen([sys.executable, str(SCRIPTS / 'log_supervisor.py'), json.dumps(spec)],
                            stdout=out, stderr=subprocess.STDOUT, env=env,
                            start_new_session=True)  # fmt: skip
    end = time.time() + 10
    while time.time() < end and rl.read_state() is None and proc.poll() is None:
        time.sleep(0.05)
    return proc, bag


class TestMappingWatch:
    @pytest.fixture
    def watch(self, monkeypatch):
        mc = load_script('map_control')
        car = SimpleNamespace(session='s1', running=True)
        monkeypatch.setattr(mc, 'read_mode_file', lambda: {'AUTONOMY_SESSION': car.session})
        monkeypatch.setattr(mc, 'unit_running', lambda: car.running)
        return car, sup.MappingWatch('s1')

    def test_a_short_stop_keeps_the_recording(self, watch):
        car, w = watch
        assert not w.ended(0)
        car.running = False
        assert not w.ended(1) and not w.ended(15)
        car.running = True
        assert not w.ended(16)
        car.running = False
        assert not w.ended(17) and not w.ended(31.9) and w.ended(32)

    def test_another_session_ends_it_at_once(self, watch):
        car, w = watch
        car.session = 's2'
        assert w.ended(0)


class TestSupervisor:
    def test_stop_finalizes_and_records_why(self, tmp_path, lease_dir):
        proc, bag = run_supervisor(tmp_path)
        state = rl.read_state()
        assert state['pid'] == proc.pid and state['owner'] == 'capture'
        assert record_lease.holder().name == 'Data Capture'
        time.sleep(1.5)
        status = rl.read_json(rl.status_file())
        assert status['owner'] == 'capture' and status['subscribed'] == 1 and status['files'] == 1
        rl.stop_running(rl.active_state(), timeout=10)
        assert proc.wait(timeout=5) == 0
        assert (bag / 'metadata.yaml').read_text() == 'finalized'
        meta = rl.read_recording(bag)
        assert meta['ended_reason'] == 'stopped' and meta['owner'] == 'capture'
        assert meta['notes'] == 'first' and meta['surface'] == 'wood floor'
        assert rl.read_state() is None and not rl.status_file().exists()
        assert record_lease.holder() is None
        assert rl.read_json(rl.last_file())['reason'] == 'stopped'

    def test_time_limit(self, tmp_path, lease_dir):
        proc, bag = run_supervisor(tmp_path, limits={'stop_sec': 1})
        assert proc.wait(timeout=10) == 0
        assert rl.read_recording(bag)['ended_reason'] == 'time'
        assert (bag / 'metadata.yaml').exists()

    def test_storage_floor(self, tmp_path, lease_dir):
        proc, bag = run_supervisor(tmp_path, min_free=1e18)
        assert proc.wait(timeout=10) == 0
        assert rl.read_recording(bag)['ended_reason'] == 'storage'

    def test_ends_with_its_mapping_run(self, tmp_path, lease_dir, monkeypatch):
        conf = tmp_path / 'autonomy.conf'
        conf.write_text('AUTONOMY_SESSION=s1\n')
        monkeypatch.setenv('RACECAR_AUTONOMY_CONF', str(conf))
        # Answers `is-active UNIT` for the supervisor.
        monkeypatch.setenv('RACECAR_SYSTEMCTL', 'echo active')
        proc, bag = run_supervisor(tmp_path, owner='mapper', map='room', mapping_session='s1')
        time.sleep(2.5)
        assert proc.poll() is None and rl.read_state()['mapping_session'] == 's1'
        conf.write_text('AUTONOMY_SESSION=s2\n')
        assert proc.wait(timeout=10) == 0
        meta = rl.read_recording(bag)
        assert meta['ended_reason'] == 'map' and 'map' in rl.ENDINGS
        assert (meta['map'], meta['mapping_session']) == ('room', 's1')
        assert (bag / 'metadata.yaml').read_text() == 'finalized'

    def test_refused_while_another_records(self, tmp_path, lease_dir):
        assert record_lease.lease('planner', 'other').take()
        proc, _bag = run_supervisor(tmp_path)
        assert proc.wait(timeout=5) == 3
        assert rl.read_state() is None

    def test_status_and_stop_of_a_calibration_recording(self, lease_dir, capsys):
        assert record_lease.lease('calibration', 'steer').take()
        assert rl.main(['status']) == 0
        assert capsys.readouterr().out.strip() == 'recording by Calibration'
        assert rl.main(['stop']) == 1
        assert 'Recording by Calibration.' in capsys.readouterr().out

    def test_start_is_refused_by_name(self, lease_dir, capsys):
        assert record_lease.lease('planner', 'm').take()
        assert rl.main(['start', 'x', '--topics', '/scan']) == 1
        assert 'Recording by Planner.' in capsys.readouterr().err
