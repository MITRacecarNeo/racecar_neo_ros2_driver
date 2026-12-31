"""Tests for scripts/review_app.py (Data Review)."""

import http.client
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import threading

from conftest import load_script
import pytest

ra = load_script('review_app')
SCRIPTS = Path(ra.__file__).parent


@pytest.fixture
def bag_root(tmp_path, monkeypatch):
    root = tmp_path / 'bags'
    root.mkdir()
    monkeypatch.setattr(ra.bag_api, 'bag_root', lambda: root)
    monkeypatch.setattr(ra.Handler, 'bags', ra.bag_api.Bags())
    monkeypatch.setattr(ra.Handler, 'frames', ra.bag_sensors.Frames())
    return root


@pytest.fixture
def server(monkeypatch, tmp_path):
    monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
    calls = []

    def fake_log(*args, timeout):
        calls.append(args)
        return 0, f'wrote {args[1]}_{args[0]} (1.0 MB)\n' if args[0] == 'trim' else ''

    monkeypatch.setattr(ra.bag_api, 'run_log', fake_log)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), ra.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    srv.calls = calls
    yield srv
    srv.shutdown()
    srv.server_close()


def request(srv, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=10)
    conn.request(
        method, path, body=None if body is None else json.dumps(body), headers=headers or {}
    )
    res = conn.getresponse()
    raw = res.read()
    conn.close()
    is_json = (res.getheader('Content-Type') or '').startswith('application/json')
    return res, json.loads(raw) if raw and is_json else raw


def test_page(server):
    res, data = request(server, 'GET', '/')
    assert res.status == 200 and b'<title>RACECAR Neo Data Review</title>' in data


def test_refuses_another_site(server):
    res, _ = request(server, 'POST', '/api/delete', {}, {'Origin': 'http://evil.test'})
    assert res.status == 403 and server.calls == []


def test_page_controls():
    html = (SCRIPTS / 'review.html').read_text()
    for marker in ('id="btopics"', 'id="bdisplays"', 'id="expand"', 'id="pplay"', 'id="track"',
                   'id="rangesheet"', 'id="pngsheet"', "['sensors', 'Sensors']",
                   'All topics', 'Only this view', "'CSV'"):  # fmt: skip
        assert marker in html, marker
    # Topics are a dropdown on the tab line, not a tab.
    assert "['topics', 'Topics']" not in html.split('const TABS')[1].split(';')[0]


def test_the_page_asks_only_for_endpoints_the_server_has():
    import re

    html = (SCRIPTS / 'review.html').read_text() + (SCRIPTS / 'web' / 'bags.js').read_text()
    code = (SCRIPTS / 'review_app.py').read_text()
    asked = set(re.findall(r"['`](api/[a-z.]+)", html))
    assert {'api/frame', 'api/body', 'api/csv', 'api/trim'} <= asked
    assert [p for p in asked if f"'/{p}'" not in code] == []


def test_car_model(server, bag_root, monkeypatch):
    import test_car_model

    monkeypatch.setattr(ra.car_model, 'model_path', lambda: None)
    assert request(server, 'GET', '/api/car.glb')[0].status == 404
    source = Path(ra.bag_api.bag_root()) / 'car.glb'
    source.write_bytes(test_car_model.grid_glb())
    monkeypatch.setattr(ra.car_model, 'model_path', lambda: source)
    res, data = request(server, 'GET', '/api/car.glb')
    assert res.status == 200 and data.startswith(b'glTF')
    again = {'If-None-Match': res.getheader('ETag')}
    assert request(server, 'GET', '/api/car.glb', headers=again)[0].status == 304


def test_the_3d_car_is_optional():
    # Loaded by the pane that needs it; the drawn shape stands in when it fails.
    html = (SCRIPTS / 'review.html').read_text()
    body = (SCRIPTS / 'web' / 'body3d.js').read_text()
    assert "import('./car3d.js?v={{asset}}')" in body and '.catch(() => false)' in body
    assert 'model === false ? CAR : []' in body and 'ui/body3d.js' in html
    assert html.index('type="importmap"') < html.index('ui/charts.js')


def test_unit():
    unit = (SCRIPTS / 'racecar-review.service').read_text()
    assert 'review_app.py' in unit and 'EnvironmentFile=-/run/racecar/environment' in unit


class TestActions:
    def test_list_and_space(self, server, bag_root):
        (bag_root / '20261215_100000_run').mkdir()
        (bag_root / '20261109_121300_steer_c0').mkdir()
        _res, data = request(server, 'GET', '/api/bags')
        rows = {r['name']: r['calibration'] for r in data['bags']}
        assert rows == {'20261215_100000_run': False, '20261109_121300_steer_c0': True}
        assert {'free_bytes', 'low', 'largest'} <= set(data['space'])

    def test_unknown_names_are_refused(self, server, bag_root):
        for path in (
            '/api/bag?name=..',
            '/api/bag?name=nope',
            '/api/frame?name=nope&sensor=color',
            '/api/download?name=a/b',
        ):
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
        jobs = ra.Summaries(build=lambda b: built.append(b) or {'name': b.name})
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

        jobs = ra.Summaries(build=fail)
        jobs.get(bag)
        for _ in range(50):
            if jobs.get(bag).get('failed'):
                break
            threading.Event().wait(0.02)
        assert jobs.get(bag) == {'ready': False, 'failed': True}

    def test_a_saved_range_can_hold_some_topics_and_a_name(self, server, bag_root):
        (bag_root / 'a').mkdir()
        body = {'name': 'a', 'from': 1, 'to': 2, 'topics': ['/scan', 'bad'], 'as': 'corner one'}
        _res, data = request(server, 'POST', '/api/trim', body)
        assert data == {'ok': True, 'message': '', 'wrote': ['a_trim']}
        assert server.calls[-1] == (
            'trim', 'a', '--from', '1.0', '--to', '2.0', '--topics', '/scan', '--as', 'corner one',
            '--dir', str(bag_root))  # fmt: skip


def test_download_streams_the_package(server, bag_root, monkeypatch):
    pytest.importorskip('rosbag2_py')
    import io
    import zipfile

    import test_bag_review

    monkeypatch.setattr(ra.bag_review, 'firmware_now', lambda timeout=2.0: '0.9.2')
    bag = test_bag_review.write_bag(bag_root / '20261215_100000_run')
    res, data = request(server, 'GET', f'/api/download?name={bag.name}')
    assert res.status == 200 and res.getheader('Content-Type') == 'application/zip'
    z = zipfile.ZipFile(io.BytesIO(data))
    assert z.namelist()[0] == 'manifest.json'
    assert json.loads(z.read('manifest.json'))['firmware_version'] == '0.9.2'


def test_timeline_window_endpoint(server, bag_root, monkeypatch):
    (bag_root / 'a').mkdir()
    monkeypatch.setattr(
        ra.bag_review, 'window_timeline', lambda b, lo, hi: {'start': lo, 'end': hi}
    )
    _res, data = request(server, 'GET', '/api/timeline?name=a&from=2&to=4')
    assert data == {'start': 2.0, 'end': 4.0}
    res, _ = request(server, 'GET', '/api/timeline?name=a&from=4&to=2')
    assert res.status == 404


PNG = b'\x89PNG\r\n\x1a\n' + b'x' * 20


def test_plot_images_keeps_only_pngs():
    import base64

    good = base64.b64encode(PNG).decode()
    images = ra.plot_images({'images': [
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
    monkeypatch.setattr(ra.bag_review, 'window_series',
                        lambda b, plot, lo, hi: lines if plot == 'speed' else None)  # fmt: skip
    _res, data = request(server, 'GET', '/api/series?name=a&plot=speed&from=2&to=4')
    assert data == {'series': lines}
    res, _ = request(server, 'GET', '/api/series?name=a&plot=nope&from=2&to=4')
    assert res.status == 404


def test_rows_are_read_again_only_when_a_folder_changes(bag_root, monkeypatch):
    import os

    bag = bag_root / 'a'
    bag.mkdir()
    reads = []
    real = ra.racecar_log.bag_row
    monkeypatch.setattr(
        ra.bag_api.racecar_log, 'bag_row', lambda b, c=None: reads.append(b) or real(b, c)
    )
    bags = ra.bag_api.Bags()
    bags.view(fresh=True)
    bags.view(fresh=True)
    assert len(reads) == 1
    (bag / 'recording.json').write_text('{"notes": "x"}')
    os.utime(bag, (1, 1e10))
    assert bags.view(fresh=True)['bags'][0]['notes'] == 'x'
    assert len(reads) == 2


class TestSensors:
    """The Sensors tab on a real bag with a scan, a color frame and an IMU."""

    @pytest.fixture
    def bag(self, bag_root):
        pytest.importorskip('rosbag2_py')
        import test_bag_sensors

        return test_bag_sensors.write_bag(bag_root / '20261215_100000_run')

    def test_an_image_with_its_times(self, server, bag):
        res, data = request(server, 'GET', f'/api/frame?name={bag.name}&sensor=color&t=1.05')
        assert res.status == 200 and res.getheader('Content-Type') == 'image/jpeg'
        assert data.startswith(b'\xff\xd8')
        assert float(res.getheader('X-Frame-Time')) == pytest.approx(1.0)
        assert float(res.getheader('X-Next-Time')) == pytest.approx(1.2)

    def test_scan_points_with_the_car(self, server, bag):
        _res, data = request(server, 'GET', f'/api/frame?name={bag.name}&sensor=lidar&t=1')
        assert len(data['points']) > 10 and len(data['body']) == 4

    def test_no_frame(self, server, bag):
        for query, status in (('sensor=color&t=-1', 204), ('sensor=depth&t=1', 404),
                              ('sensor=nope&t=1', 404), ('sensor=color&t=nan', 404)):  # fmt: skip
            res, _ = request(server, 'GET', f'/api/frame?name={bag.name}&{query}')
            assert res.status == status, query

    def test_attitude_and_csv(self, server, bag):
        ra.bag_review.summary(bag)
        _res, data = request(server, 'GET', f'/api/body?name={bag.name}')
        assert len(data['body'][0]) == len(ra.bag_review.bag_plots.BODY_COLUMNS)
        res, data = request(server, 'GET', f'/api/csv?name={bag.name}&plot=tilt&from=0&to=1')
        assert res.status == 200 and 'attachment' in res.getheader('Content-Disposition')
        assert data.decode('utf-8-sig').splitlines()[0].startswith('time (s),Roll')
        res, _ = request(server, 'GET', f'/api/csv?name={bag.name}&plot=nope&from=0&to=1')
        assert res.status == 404
