"""Tests for scripts/bag_review.py: summary, data package, trim and split, on a real bag."""

import io
import json
import math
import zipfile

from conftest import load_script
import pytest

rosbag2_py = pytest.importorskip('rosbag2_py')
rl = load_script('racecar_log')  # bag_review imports it by name
br = load_script('bag_review')

T0 = 1_796_800_000 * 10**9
SEC = 10**9


def write_bag(path, seconds=6, hz=10):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float32

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))  # fmt: skip
    for name, kind in (('/battery/voltage', 'std_msgs/msg/Float32'),
                       ('/odom', 'nav_msgs/msg/Odometry'),
                       ('/odom/integrated', 'nav_msgs/msg/Odometry')):  # fmt: skip
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=name, type=kind, serialization_format='cdr'))  # fmt: skip
    for k in range(seconds * hz):
        t = T0 + k * SEC // hz
        writer.write('/battery/voltage', serialize_message(Float32(data=8.0 - k * 0.01)), t)
        odom = Odometry()
        odom.pose.pose.position.x = k * 0.1
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = 1.0
        writer.write('/odom', serialize_message(odom), t)
        writer.write('/odom/integrated', serialize_message(odom), t)
    writer.close()
    return path


@pytest.fixture
def bag(tmp_path):
    return write_bag(tmp_path / 'bags' / '20261215_100000_run')


class TestSummary:
    def test_reads_the_bag(self, bag):
        data = br.summary(bag)
        assert data['version'] == br.SUMMARY_VERSION
        assert data['messages'] == 180 and math.isclose(data['duration_sec'], 5.9)
        assert [t['name'] for t in data['topics']] == [
            '/battery/voltage', '/odom', '/odom/integrated']  # fmt: skip
        assert data['topics'][0]['count'] == 60 and data['chunk_compression'] == 'none'
        assert sum(data['timeline']['topics']['/odom']) == 60
        assert data['track']['frame'] == 'odom' and data['track']['points'][0][:3] == [0, 0, 0]
        assert data['series']['volts'][0] == [0.0, 8.0] and 'speed_odom' in data['series']
        assert (bag / br.SUMMARY_FILE).exists()

    def test_a_pause_does_not_count_in_the_rates(self, bag):
        start = br.summary(bag)['start']
        full = br.summary(bag)['topics'][0]['mean_rate_hz']
        pauses = [[start - 5, start + 1], [start + 3, start + 4]]
        rl.write_json(bag / rl.PAUSES_FILE, {'pauses': pauses})
        data = br.summary(bag, rebuild=True)
        assert data['pauses'] == [[0, 1], [3, 4]]
        assert math.isclose(data['topics'][0]['mean_rate_hz'], full * 5.9 / 3.9, rel_tol=1e-3)
        out = br.cut(bag, [(2.0, 5.0)], [f'{bag.name}_part'])[0]
        assert br.summary(out)['pauses'] == [[1, 2]]

    def test_cached_until_the_bag_changes(self, bag, monkeypatch):
        br.summary(bag)
        monkeypatch.setattr(br, 'build_summary', lambda b: pytest.fail('rebuilt'))
        rl.update_recording(bag, notes='later')
        assert br.summary(bag)['notes'] == 'later'

    def test_lists_only_the_charts_its_topics_support(self, bag):
        # Voltage and odometry alone: no current, commands, IMU, pose, plan or scan.
        data = br.summary(bag)
        assert data['plots'] == [] and 'volts' in data['series']

    def test_chart_names_are_not_frozen_in_a_saved_summary(self, bag):
        br.summary(bag)
        path = bag / br.SUMMARY_FILE
        data = json.loads(path.read_text())
        path.write_text(json.dumps({**data, 'plots': [{'id': 'old', 'title': 'Old name'}]}))
        assert br.summary(bag)['plots'] == data['plots']

    def test_zoomed_series_come_at_full_rate(self, bag, monkeypatch):
        monkeypatch.setattr(br, 'SERIES_POINTS', 5)
        assert len(br.summary(bag)['series']['speed_odom']) == 5
        lines = br.window_series(bag, 'speed', 1.0, 1.35)
        assert [p[0] for p in lines['speed_odom']] == [1.0, 1.1, 1.2, 1.3]
        assert br.window_series(bag, 'nope', 0, 1) is None


class TestPackage:
    def test_zip_and_manifest(self, bag):
        buf = io.BytesIO()
        br.write_package(bag, buf, firmware_now='0.9.2')
        z = zipfile.ZipFile(io.BytesIO(buf.getvalue()))
        names = z.namelist()
        assert names[0] == 'manifest.json'
        assert f'{bag.name}/metadata.yaml' in names
        assert any(n.endswith('.mcap') for n in names)
        assert not any(n.endswith(br.SERIES_FILE) for n in names)
        m = json.loads(z.read('manifest.json'))
        assert m['schema'] == 'racecar-data-package' and m['schema_version'] == 1
        assert m['recording']['name'] == bag.name and m['recording']['start'].endswith('Z')
        assert m['bag'] == {'path': bag.name, 'storage': 'mcap', 'chunk_compression': 'none'}
        assert m['firmware_version'] == '0.9.2' and m['time_base'] == 'ros_epoch'
        assert m['map'] is None
        cal = m['calibration']
        assert {'frames', 'steering_trim', 'wheel_radius_m', 'encoder_scale',
                'odometry_speed_scale', 'odometry_yaw_rate_scale'} <= set(cal)  # fmt: skip
        assert cal['wheel_radius_m'] is None and cal['encoder_scale'] is None
        assert m['topics'][1] == {'name': '/odom', 'type': 'nav_msgs/msg/Odometry', 'count': 60,
                                  'mean_rate_hz': pytest.approx(10.169, abs=0.01)}  # fmt: skip
        assert 'surface' not in m

    def test_the_same_recording_packages_to_the_same_bytes(self, bag):
        import os

        blocks = []
        first, second = io.BytesIO(), io.BytesIO()
        br.write_package(bag, first, progress=blocks.append)
        for path in bag.iterdir():
            os.utime(path, (1.8e9, 1.8e9))
        br.write_package(bag, second)
        assert first.getvalue() == second.getvalue()
        z = zipfile.ZipFile(first)
        assert z.testzip() is None and len({i.date_time for i in z.infolist()}) == 1
        assert sum(blocks) == sum(i.file_size for i in z.infolist() if '/' in i.filename)

    def test_notes_and_surface_go_in(self, bag):
        rl.update_recording(bag, notes='wood, two laps', surface='wood floor')
        m = br.manifest(bag, br.summary(bag))
        assert m['notes'] == 'wood, two laps' and m['surface'] == 'wood floor'

    def test_saved_map_goes_in(self, bag, tmp_path, monkeypatch):
        folder = tmp_path / 'maps' / 'room'
        folder.mkdir(parents=True)
        for f in ('room.pgm', 'room.yaml'):
            (folder / f).write_text('x')
        (folder / 'meta.yaml').write_text('frames: {laser_x_mm: 238.3}\n')
        monkeypatch.setenv('RACECAR_MAP_ROOT', str(tmp_path / 'maps'))
        rl.update_recording(bag, map='room')
        buf = io.BytesIO()
        br.write_package(bag, buf)
        z = zipfile.ZipFile(io.BytesIO(buf.getvalue()))
        assert {'map/room.pgm', 'map/room.yaml', 'map/meta.yaml'} <= set(z.namelist())
        m = json.loads(z.read('manifest.json'))
        assert m['map'] == {
            'pgm': 'map/room.pgm',
            'yaml': 'map/room.yaml',
            'meta': 'map/meta.yaml',
        }
        assert m['calibration']['frames'] == {'laser_x_mm': 238.3}

    def test_zstd_is_refused(self, bag, monkeypatch):
        monkeypatch.setattr(br, 'chunk_compression', lambda b: 'zstd')
        with pytest.raises(br.PackageError, match='zstd'):
            br.write_package(bag, io.BytesIO(), firmware_now='')


class TestCut:
    def test_trim(self, bag):
        rl.update_recording(bag, notes='n')
        (out,) = br.cut(bag, [(1.0, 3.0)], [f'{bag.name}_trim'])
        data = br.summary(out)
        assert data['messages'] == 60 and data['topics'][0]['count'] == 20
        assert rl.read_recording(out)['source'] == bag.name
        assert rl.read_recording(out)['range_sec'] == [1.0, 3.0]
        assert rl.read_recording(out)['notes'] == 'n'

    def test_split_keeps_every_message(self, bag):
        outs = br.cut(bag, [(0, 2), (2, 7)], ['a', 'b'])
        assert [br.summary(o)['messages'] for o in outs] == [60, 120]

    def test_only_some_topics(self, bag):
        (out,) = br.cut(bag, [(1.0, 3.0)], ['v'], ['/battery/voltage'])
        assert [(t['name'], t['count']) for t in br.summary(out)['topics']] == [
            ('/battery/voltage', 20)]  # fmt: skip
        with pytest.raises(br.PackageError):
            br.cut(bag, [(1.0, 3.0)], ['w'], ['/nope'])

    def test_existing_names_are_refused(self, bag):
        (bag.parent / 'taken').mkdir()
        with pytest.raises(br.PackageError):
            br.cut(bag, [(0, 1)], ['taken'])

    def test_cli(self, bag, capsys):
        root = str(bag.parent)
        assert rl.main(['trim', bag.name, '--from', '1', '--to', '2', '--dir', root]) == 0
        assert rl.main(['trim', bag.name, '--from', '1', '--to', '2', '--dir', root]) == 0
        assert (bag.parent / f'{bag.name}_trim').is_dir()
        assert (bag.parent / f'{bag.name}_trim2').is_dir()
        argv = ['trim', bag.name, '--from', '1', '--to', '2', '--as', 'corner one', '--dir', root]
        assert rl.main([*argv, '--topics', '/odom']) == 0
        assert br.message_counts(bag.parent / f'{bag.name}_corner-one') == {'/odom': 10}
        assert rl.main(['split', bag.name, '--at', '2,4', '--dir', root]) == 0
        assert len(list(bag.parent.glob(f'{bag.name}_part*'))) == 3
        assert rl.main(['trim', bag.name, '--from', '3', '--to', '1', '--dir', root]) == 1

    def test_export_cli(self, bag, tmp_path, monkeypatch):
        monkeypatch.setattr(br, 'firmware_now', lambda timeout=2.0: '0.9.2')
        out = tmp_path / 'out'
        out.mkdir()
        argv = ['export', bag.name, '--to', str(out), '--dir', str(bag.parent)]
        assert rl.main(argv) == 0
        assert zipfile.is_zipfile(out / f'{bag.name}.zip')
        assert rl.main(argv) == 1


def test_csv_cli(tmp_path, capsys):
    import test_bag_sensors

    bag = test_bag_sensors.write_bag(tmp_path / 'bags' / '20261215_100000_run')
    out, root = tmp_path / 'tilt.csv', str(bag.parent)
    assert rl.main(['csv', bag.name, '--dir', root]) == 0
    assert 'tilt' in capsys.readouterr().out
    argv = ['csv', bag.name, 'tilt', '--from', '1', '--to', '2', '--out', str(out), '--dir', root]
    assert rl.main(argv) == 0
    lines = out.read_text(encoding='utf-8-sig').splitlines()
    assert lines[0].startswith('time (s),Roll') and len(lines) == 7
    assert rl.main(argv) == 1  # never over a file
    assert rl.main(['csv', bag.name, 'nope', '--dir', root]) == 1


def test_parse_cuts():
    assert br.parse_cuts('75, 30') == [30.0, 75.0]
    with pytest.raises(ValueError):
        br.parse_cuts('0,5')


def test_window_timeline(bag):
    full = br.summary(bag)['timeline']
    win = br.window_timeline(bag, 1.0, 2.0, bins=10)
    assert win['start'] == 1.0 and win['end'] == 2.0 and win['bins'] == 10
    assert sum(win['topics']['/odom']) == 10  # 10 Hz for one second
    assert sum(full['topics']['/odom']) == 60


def test_mission_waypoints(bag):
    assert br.summary(bag)['waypoints'] == []
    (bag / 'mission.yaml').write_text('waypoints:\n- {x: 1, y: 2}\n- {x: 3.5, y: -1}\n- {y: 0}\n')
    assert br.mission_waypoints(bag) == [[1.0, 2.0], [3.5, -1.0]]
