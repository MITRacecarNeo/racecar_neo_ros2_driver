"""
Marker detection, target choice and page of markerfollow.py.

The controller and the stops are followkit.py's; test_dashboard_carfollow.py
covers them. Runs without a ROS graph or a camera, as that file does.
"""

import http.client
import json
import threading
from types import SimpleNamespace

from conftest import load_dashboard
import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors

mf = load_dashboard('markerfollow')
W, H = 640, 480


@pytest.fixture(autouse=True)
def params(monkeypatch, tmp_path):
    monkeypatch.setattr(mf.TUNING, 'path', tmp_path / 'markerfollow.yaml')
    monkeypatch.setattr(mf.LOG, 'dir', tmp_path / 'logs')
    mf._params.clear()
    mf._marks.clear()
    mf.LOG.rows.clear()
    mf.LOG.hist.clear()
    mf.TUNING.load()
    yield mf._params


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(mf.followkit.Node, '__init__', lambda self, name: None)
    for name in ('create_publisher', 'create_subscription', 'create_timer'):
        monkeypatch.setattr(mf.MarkerFollowNode, name, lambda self, *a, **k: None, raising=False)
    n = mf.MarkerFollowNode()
    n._scan_at = 1e12  # the lidar is fresh and clear unless a test says otherwise
    return n


def picture(*markers, kind='5x5'):
    """Return a camera picture with markers (id, center x, side) at mid height."""
    img = np.full((H, W, 3), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(behaviors.MARKER_TYPES[kind])
    make = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    for number, x, side in markers:
        x0, y0 = x - side // 2, H // 2 - side // 2
        rows, cols = slice(y0, y0 + side), slice(x0, x0 + side)
        img[rows, cols] = make(dictionary, number, side)[:, :, None]
    return img


class TestSettings:
    def test_shipped_file_cannot_drive_and_follows_every_marker(self, params):
        assert params['speed'] == 0.0 and params['target_marker'] == ''
        assert params['marker_type'] == '5x5'
        assert (params['safety_area'] * W * H) ** 0.5 == pytest.approx(100, abs=0.5)

    @pytest.mark.parametrize(
        'sent,kept', [('7', '7'), ('0', '0'), ('249', '249'), ('250', ''), ('-1', ''), ('x', '')]
    )
    def test_only_an_id_of_the_marker_type(self, params, sent, kept):
        mf.TUNING.update({'target_marker': sent})
        assert params['target_marker'] == kept

    def test_an_unknown_type_is_the_shipped_one(self, params):
        mf.TUNING.update({'marker_type': '4x4'})
        assert params['marker_type'] == '5x5'

    def test_the_marker_is_saved_and_loaded(self, params):
        mf.TUNING.update({'marker_type': '6x6', 'target_marker': '12', 'safety_area': 0.002})
        mf.TUNING.save()
        params.clear()
        mf.TUNING.load()
        assert (params['marker_type'], params['target_marker']) == ('6x6', '12')
        assert params['safety_area'] == 0.002


class TestFindMarkers:
    def test_position_id_and_size(self):
        (m,) = behaviors.find_markers(picture((7, 480, 120)), '5x5')
        assert m['label'] == '7'
        assert (m['cx'], m['cy']) == pytest.approx((480, 240), abs=1.5)
        assert m['w'] == m['h'] == pytest.approx(120, abs=2)

    def test_the_other_type_is_not_found(self):
        assert behaviors.find_markers(picture((7, 320, 120), kind='6x6'), '5x5') == []
        assert behaviors.find_markers(picture((7, 320, 120), kind='6x6'), '6x6')[0]['label'] == '7'

    def test_nothing_and_a_gray_picture(self):
        assert behaviors.find_markers(np.full((H, W, 3), 128, np.uint8), '5x5') == []
        gray = cv2.cvtColor(picture((3, 320, 100)), cv2.COLOR_BGR2GRAY)
        assert behaviors.find_markers(gray, '5x5')[0]['label'] == '3'

    def test_a_marker_seen_from_the_side_keeps_its_size(self):
        img = picture((7, 320, 160))
        narrow = cv2.resize(img, (W // 2, H), interpolation=cv2.INTER_AREA)
        (m,) = behaviors.find_markers(narrow, '5x5')
        assert m['w'] == pytest.approx(160, abs=3)


class TestTarget:
    def test_the_largest_or_the_chosen_id(self, params):
        found = behaviors.find_markers(picture((1, 150, 80), (2, 450, 140)), '5x5')
        assert behaviors.pick_marker(found, params)['label'] == '2'
        params['target_marker'] = '1'
        assert behaviors.pick_marker(found, params)['label'] == '1'
        params['target_marker'] = '9'
        assert behaviors.pick_marker(found, params) is None


class TestDrive:
    def _run(self, node, frame, seconds=3.0, t0=100.0):
        t = t0
        for _ in range(round(seconds * 15)):
            node.look(frame, t)
            node.step(t)
            t += 1 / 15
        return t

    def test_toward_the_marker_and_slower_near_it(self, node, params):
        params['speed'] = 0.4
        self._run(node, picture((7, 480, 50)))
        assert node.follower.steer == pytest.approx(0.5, abs=0.02)  # right
        assert node.follower.speed == pytest.approx(0.3, abs=0.01)
        assert mf._state['state'] == 'following' and mf._state['target'] == '7'
        assert mf._state['ids'] == [7]

    def test_stops_at_the_stop_size(self, node, params):
        params['speed'] = 0.4
        self._run(node, picture((7, 320, 130)))
        assert node.follower.speed == 0.0 and mf._state['state'] == 'at_stop_size'

    def test_another_marker_is_not_followed(self, node, params):
        params.update(speed=0.4, target_marker='8')
        self._run(node, picture((7, 320, 60)))
        assert node.follower.speed == 0.0 and mf._state['state'] == 'no_target'
        assert mf._state['ids'] == [7]  # still listed to choose from

    def test_an_obstacle_stops_the_car(self, node, params):
        params.update(speed=0.4, stop_distance=0.5)
        node._ahead = 0.3
        self._run(node, picture((7, 320, 60)))
        assert node.follower.speed == 0.0 and mf._state['state'] == 'too_close'

    def test_a_silent_camera_stops_the_car(self, node, params):
        params['speed'] = 0.4
        t = self._run(node, picture((7, 320, 60)))
        node.step(t + 1)
        node.step(t + 1.1)
        assert (node.follower.speed, node.follower.steer) == (0.0, 0.0)
        assert mf._state['state'] == 'no_camera' and mf._state['ids'] == []

    def test_a_camera_picture_is_searched_and_drawn(self, node):
        frame = picture((7, 320, 100))
        msg = SimpleNamespace(width=W, height=H, encoding='bgr8', step=W * 3, data=frame.tobytes())
        node._image_cb(msg)
        assert node.follower.target['label'] == '7'
        shown = cv2.imdecode(np.frombuffer(node.preview, np.uint8), cv2.IMREAD_COLOR)
        assert shown.shape[1] == 480


class TestPreview:
    def test_target_others_and_stop_size_are_drawn(self):
        found = behaviors.find_markers(picture((1, 150, 60), (2, 450, 90)), '5x5')
        img = np.zeros((240, 320, 3), np.uint8)
        target = max(found, key=lambda d: d['w'])
        mf.viewkit.draw_markers(img, 0.5, found, target)
        mf.viewkit.draw_stop_size(img, 0.5, target, 0.05)
        colors = {tuple(int(v) for v in c) for c in img.reshape(-1, 3)}
        assert {mf.viewkit.ORANGE, mf.viewkit.GOLD, mf.viewkit.GRAY} <= colors


class TestServer:
    @pytest.fixture
    def ask(self, monkeypatch):
        self.asked = []

        def home(path, body=None):
            self.asked.append((path, body))
            if body is not None:
                return {'ok': True}
            on = {'state': 'active', 'wanted': True}
            return {'items': [{'id': 'camera', **on}, {'id': 'detections', **on}]}

        monkeypatch.setattr(mf.followkit, 'home_page', home)
        mf.Handler.node = SimpleNamespace(preview=b'')
        server = mf.webui.ThreadingHTTPServer(('127.0.0.1', 0), mf.Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        def request(method, path, body=None, origin=None):
            c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            c.request(method, path, body, {'Origin': origin} if origin else {})
            r = c.getresponse()
            return r.status, r.read()

        yield request
        server.shutdown()
        server.server_close()

    def test_page_state_and_picture(self, ask):
        code, body = ask('GET', '/')
        assert code == 200 and b'data-app="Marker Follow"' in body
        assert json.loads(ask('GET', '/state')[1])['params']['marker_type'] == '5x5'
        assert ask('GET', '/frame')[0] == 503 and ask('GET', '/models')[0] == 404

    def test_the_camera_switch(self, ask):
        view = json.loads(ask('GET', '/camera')[1])
        assert view['state'] == 'active' and view['on'] == ['camera', 'detections']
        assert json.loads(ask('POST', '/camera', b'{"on": false}')[1])['ok']
        assert self.asked[-1] == ('/api/feature', {'feature': 'camera', 'on': False})

    def test_another_site_changes_nothing(self, ask, params):
        site = 'http://elsewhere.test'
        assert ask('POST', '/params', b'{"speed": 1}', site)[0] == 403
        assert ask('POST', '/camera', b'{"on": false}', site)[0] == 403
        assert params['speed'] == 0.0 and self.asked == []
