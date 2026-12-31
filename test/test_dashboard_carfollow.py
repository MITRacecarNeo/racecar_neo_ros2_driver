"""
Controller, model list and upload tests for carfollow.py.

Runs without a ROS graph, a camera or an Edge TPU: Node.__init__ and the
create_* factories are stubbed, so the real CarFollowNode.__init__ still sets
every field.
"""

import http.client
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace

from conftest import load_dashboard
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors, car_profile, detection_model
from racecar_neo_ros2_driver.lidar_path import distance_ahead
from sensor_msgs.msg import LaserScan
import yaml

BASE = Path(__file__).resolve().parents[1] / 'scripts' / 'dashboards' / 'carfollow_dashboard'
cf = load_dashboard('carfollow')
followkit = cf.followkit
W, H = 640, 480
TICK = 1 / 15


@pytest.fixture(autouse=True)
def params(monkeypatch, tmp_path):
    monkeypatch.setattr(cf.TUNING, 'path', tmp_path / 'carfollow.yaml')
    monkeypatch.setattr(cf.LOG, 'dir', tmp_path / 'logs')
    monkeypatch.setattr(cf, 'MODELS', cf.Models())
    cf._params.clear()
    cf._marks.clear()
    cf.LOG.rows.clear()
    cf.LOG.hist.clear()
    cf.TUNING.load()
    yield cf._params


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(cf.followkit.Node, '__init__', lambda self, name: None)
    monkeypatch.setattr(cf, 'AsyncParameterClient', lambda *a: None)
    for name in ('create_publisher', 'create_subscription', 'create_timer'):
        monkeypatch.setattr(cf.CarFollowNode, name, lambda self, *a, **k: None, raising=False)
    n = cf.CarFollowNode()
    n._scan_at = 1e12  # the lidar is fresh and clear unless a test says otherwise
    return n


def det(x=0.5, size=0.05, score=0.9, label='car'):
    """Return a detection centered at x (part of the width), its box `size` of the image."""
    side = (size * W * H) ** 0.5
    return {'cx': x * W, 'cy': H / 2, 'w': side, 'h': side, 'score': score, 'label': label}


def run(node, found, seconds=2.0, t0=100.0):
    """Feed detections and timer ticks; return the time after them."""
    t = t0
    for _ in range(round(seconds / TICK)):
        node.detected(list(found), t)
        node.step(t)
        t += TICK
    return t


class TestSettings:
    def test_shipped_file_cannot_drive_and_follows_every_class(self, params):
        assert params['speed'] == 0.0 and params['target_class'] == ''

    def test_neoracer_defaults(self, params):
        kept = {k: params[k] for k in ('speed_kp', 'safety_area', 'angle_kp', 'angle_kd',
                                       'score_threshold', 'max_detections')}  # fmt: skip
        assert kept == {'speed_kp': 1.0, 'safety_area': 0.15, 'angle_kp': 1.0, 'angle_kd': 0.1,
                        'score_threshold': 0.5, 'max_detections': 5}  # fmt: skip

    def test_updates_are_clamped(self, params):
        cf.TUNING.update({'speed': 5, 'safety_area': 0, 'max_detections': 0, 'target_hold': -1})
        assert params['speed'] == 1.0 and params['safety_area'] == 0.01
        assert params['max_detections'] == 1 and params['target_hold'] == 0.0

    def test_the_class_is_saved_and_loaded(self, params):
        cf.TUNING.update({'target_class': 'traffic light', 'speed': 0.2})
        cf.TUNING.save()
        text = cf.TUNING.path.read_text()
        assert 'target_class: "traffic light"' in text and '# class to follow' in text
        params.clear()
        cf.TUNING.load()
        assert params['target_class'] == 'traffic light' and params['speed'] == 0.2


class TestTarget:
    def test_the_largest_of_the_best(self, params):
        params['max_detections'] = 2
        big_but_third = det(size=0.3, score=0.6)
        kept, target = behaviors.pick_object(
            [big_but_third, det(size=0.02, score=0.9), det(size=0.04, score=0.8)], params
        )
        assert len(kept) == 2 and target['score'] == 0.8

    def test_low_scores_and_other_classes_do_not_count(self, params):
        params['target_class'] = 'car'
        found = [det(size=0.5, label='person'), det(size=0.4, score=0.45), det(size=0.01)]
        kept, target = behaviors.pick_object(found, params)
        assert kept == [found[2]] and target is found[2]

    def test_none(self, params):
        assert behaviors.pick_object([], params) == ([], None)


class TestSteering:
    def test_toward_the_target(self, node):
        run(node, [det(x=0.75)])
        assert node.follower.steer == pytest.approx(0.5)  # right, angle_kp 1
        run(node, [det(x=0.25)], t0=200)
        assert node.follower.steer == pytest.approx(-0.5)

    def test_the_damper_does_not_depend_on_the_detection_rate(self, node, params):
        params.update(angle_kp=0.0, angle_kd=1.0)
        steer = []
        for rate in (15, 30):
            for i in range(10):  # the target crosses at a steady 0.5 per second
                node.detected([det(x=0.5 + 0.25 * i / rate)], 1000.0 * rate + i / rate)
            steer.append(node.follower.steer)
        assert steer[0] == pytest.approx(0.5 / 15) and steer[1] == pytest.approx(steer[0])

    def test_no_jerk_when_the_target_returns_elsewhere(self, node, params):
        params['angle_kd'] = 4.0
        t = run(node, [det(x=0.1)])
        node.detected([det(x=0.6)], t + 5)
        assert node.follower.steer == pytest.approx(0.2)


class TestSpeed:
    def test_slows_as_the_target_grows_and_stops_at_the_stop_size(self, node, params):
        params['speed'] = 0.4
        run(node, [det(size=0.05)], 4)
        assert node.follower.speed == pytest.approx(0.4 * 2 / 3, abs=0.01)
        run(node, [det(size=0.15)], 4, t0=300)
        assert node.follower.speed == 0.0 and cf._state['state'] == 'at_stop_size'

    def test_without_the_gain_the_speed_is_constant_until_the_stop_size(self, node, params):
        params.update(speed=0.4, speed_kp=0.0)
        for size in (0.01, 0.1, 0.149):
            run(node, [det(size=size)], 4)
            assert node.follower.speed == pytest.approx(0.4, abs=0.001)
        node.detected([det(size=0.151)], 500)
        node.step(500)
        assert node.follower.speed == 0.0

    def test_half_the_gain_slows_half_as_much(self, node, params):
        params.update(speed=0.4, speed_kp=0.5)
        run(node, [det(size=0.075)], 4)
        assert node.follower.speed == pytest.approx(0.3, abs=0.001)

    def test_speeding_up_is_eased_and_slowing_is_immediate(self, node, params):
        params['speed'] = 0.5
        node.detected([det(size=0.0001)], 100)
        node.step(100)
        assert 0 < node.follower.speed <= 0.1
        run(node, [det(size=0.0001)], 4)
        node.detected([det(size=0.12)], 200)
        node.step(200)
        assert node.follower.speed == pytest.approx(0.1, abs=0.01)

    def test_the_stop_button_is_immediate(self, node, params):
        params['speed'] = 0.5
        t = run(node, [det()])
        params['speed'] = 0.0
        node.step(t)
        assert node.follower.speed == 0.0


class TestStops:
    def test_a_lost_target_is_held_then_the_car_stops(self, node, params):
        params.update(speed=0.4, target_hold=0.7)
        t = run(node, [det(x=0.75)])
        speed, steer = node.follower.speed, node.follower.steer
        run(node, [], 0.5, t0=t)
        assert cf._state['state'] == 'holding'
        assert (node.follower.speed, node.follower.steer) == (speed, steer) and speed > 0
        run(node, [], 0.5, t0=t + 0.5)
        assert cf._state['state'] == 'no_target'
        assert (node.follower.speed, node.follower.steer) == (0.0, 0.0)

    def test_silent_detections_stop_the_car_too(self, node, params):
        params.update(speed=0.4, target_hold=0.7)
        t = run(node, [det()])
        node.step(t + 0.4)
        assert node.follower.speed > 0
        node.step(t + 0.9)
        assert node.follower.speed == 0.0 and cf._state['state'] == 'detections_off'

    def test_an_obstacle_stops_the_car_whatever_the_model_sees(self, node, params):
        params.update(speed=0.4, stop_distance=0.5)
        t = run(node, [det()])
        node._ahead = 0.4
        run(node, [det()], 0.1, t0=t)
        assert node.follower.speed == 0.0 and cf._state['state'] == 'too_close'
        run(node, [], 0.2, t0=t + 0.2)  # and during a hold
        assert node.follower.speed == 0.0
        node._ahead = 0.6
        run(node, [det()], 0.2, t0=t + 1)
        assert node.follower.speed > 0

    def test_no_lidar_data_stops_the_car(self, node, params):
        params.update(speed=0.4, stop_distance=0.5)
        for scan_at in (None, 90.0):
            node._scan_at = scan_at
            run(node, [det()])
            assert node.follower.speed == 0.0 and cf._state['state'] == 'no_lidar'

    def test_zero_turns_the_lidar_stop_off(self, node, params):
        params.update(speed=0.4, stop_distance=0.0)
        node._scan_at, node._ahead = None, 0.1
        run(node, [det()])
        assert node.follower.speed > 0


class TestDistanceAhead:
    MOUNT = (0.1, 0.0, math.pi)  # facing aft, as on the car

    @staticmethod
    def _scan(points, yaw):
        """Return a scan with these (forward m, left m) points; every other ray is empty."""
        n = 1080
        msg = LaserScan(angle_min=-math.pi, angle_increment=2 * math.pi / n,
                        range_min=0.15, range_max=12.0)  # fmt: skip
        ranges = np.full(n, np.inf)
        for x, y in points:
            i = round((math.atan2(y, x) - yaw + math.pi) / msg.angle_increment) % n
            ranges[i] = math.hypot(x, y)
        msg.ranges = ranges.tolist()
        return msg

    def test_measured_along_the_path(self):
        wall = [(1.0, y) for y in (-0.1, -0.05, 0.0, 0.05, 0.1)]
        assert distance_ahead(self._scan(wall, math.pi), self.MOUNT) == pytest.approx(
            1.0, abs=0.01
        )

    def test_beside_and_behind_do_not_count(self):
        points = [(0.5, 0.3), (0.5, 0.35), (0.5, 0.4), (-0.3, 0.0), (-0.3, 0.05), (-0.3, -0.05)]
        assert distance_ahead(self._scan(points, math.pi), self.MOUNT) is None

    def test_two_points_are_noise(self):
        assert distance_ahead(self._scan([(0.4, 0), (0.4, 0.1)], math.pi), self.MOUNT) is None


class TestPreview:
    def test_target_and_stop_size_are_drawn(self):
        img = np.zeros((240, 320, 3), np.uint8)
        target = det(size=0.05)
        cf.viewkit.draw_objects(img, 0.5, [target, det(x=0.2, size=0.02)], target)
        cf.viewkit.draw_stop_size(img, 0.5, target, 0.15)
        colors = {tuple(int(v) for v in c) for c in img.reshape(-1, 3)}
        assert {cf.viewkit.ORANGE, cf.viewkit.GOLD, cf.viewkit.GRAY} <= colors

    def test_nothing_is_drawn_without_detections(self):
        img = np.zeros((240, 320, 3), np.uint8)
        cf.viewkit.draw_objects(img, 0.5, [], None)
        cf.viewkit.draw_stop_size(img, 0.5, None, 0.15)
        assert not img.any()


@pytest.fixture
def models(tmp_path, monkeypatch):
    folder = tmp_path / 'detection'
    folder.mkdir()
    monkeypatch.setattr(detection_model, 'student_dir', lambda: folder)
    monkeypatch.setattr(detection_model, 'input_size', lambda path: (320, 320))
    return folder


class FakeCar:
    def __init__(self, wrong=''):
        self.wrong, self.loaded = wrong, []

    def load_model(self, path):
        self.loaded.append(path)
        return self.wrong


SHIPPED = next(iter(detection_model.SHIPPED))
COCO = list(detection_model.SHIPPED)[1]


class TestModels:
    def test_lists_the_shipped_default_as_active(self, models):
        listed = cf.MODELS.listed()
        assert [(m['title'], m['active']) for m in listed] == [
            ('Cars', True),
            ('COCO objects', False),
        ]
        assert listed[0]['classes'] == ['car'] and listed[0]['ms'] is None

    def test_the_node_reports_what_runs(self, models):
        cf.MODELS.reported(f'/share/models/{COCO}', '40.8')
        listed = {m['file']: m for m in cf.MODELS.listed()}
        assert listed[COCO]['active'] and listed[COCO]['ms'] == 40.8
        assert not listed[SHIPPED]['active']

    def test_use_loads_first_then_keeps_the_choice(self, models, params):
        params['target_class'] = 'car'
        (models / 'cones.tflite').write_bytes(b'x')
        car = FakeCar()
        assert cf.MODELS.use('cones.tflite', car) == ''
        assert car.loaded == [str(models / 'cones.tflite')]
        saved = yaml.safe_load(car_profile.param_path('edgetpu').read_text())
        assert saved['edgetpu_node']['ros__parameters'] == {
            'model_path': str(models / 'cones.tflite'),
            'labels_path': '',
        }
        assert params['target_class'] == ''  # the new model has no such class
        assert cf.MODELS.use(SHIPPED, car) == '' and car.loaded[-1] == f'models/{SHIPPED}'

    def test_a_refused_model_is_not_kept(self, models):
        (models / 'bad.tflite').write_bytes(b'x')
        wrong = cf.MODELS.use('bad.tflite', FakeCar('The model did not load.'))
        assert wrong == 'The model did not load.'
        assert not car_profile.param_path('edgetpu').exists()
        assert cf.MODELS.use('../bad.tflite', FakeCar()) == 'The model is no longer on the car.'

    def test_add_checks_before_storing(self, models, monkeypatch):
        assert cf.MODELS.add('m.pt', b'x', False) == (400, 'Choose a .tflite file.')
        assert cf.MODELS.add(SHIPPED, b'x', True)[0] == 400
        code, wrong = cf.MODELS.add('m.tflite', b'TFL3', False)
        assert code == 400 and 'not compiled' in wrong and list(models.iterdir()) == []
        monkeypatch.setattr(detection_model, 'problem', lambda p: '')
        assert cf.MODELS.add('m.tflite', b'one', False) == (200, '')
        assert cf.MODELS.add('m.tflite', b'two', False)[0] == 409
        assert (models / 'm.tflite').read_bytes() == b'one'
        assert cf.MODELS.add('m.tflite', b'two', True) == (200, '')
        assert [p.name for p in models.iterdir()] == ['m.tflite']
        assert (models / 'm.tflite').read_bytes() == b'two'

    def test_delete_only_an_unused_upload(self, models):
        (models / 'm.tflite').write_bytes(b'x')
        assert cf.MODELS.delete(COCO) != ''
        cf.MODELS.reported(str(models / 'm.tflite'), '10')
        assert cf.MODELS.delete('m.tflite') == 'The model is in use.'
        cf.MODELS.reported(f'/share/{SHIPPED}', '10')
        assert cf.MODELS.delete('m.tflite') == '' and not (models / 'm.tflite').exists()


class TestLoadModel:
    def _client(self, result):
        def send(params):
            self.sent = {p.name: p.value for p in params}
            return SimpleNamespace(add_done_callback=lambda f: f(None), result=lambda: result)

        return SimpleNamespace(services_are_ready=lambda: True, set_parameters_atomically=send)

    def test_sets_both_parameters_together(self, node):
        ok = SimpleNamespace(result=SimpleNamespace(successful=True, reason=''))
        node.detector = self._client(ok)
        assert node.load_model('/m.tflite') == ''
        assert self.sent == {'model_path': '/m.tflite', 'labels_path': ''}

    def test_passes_on_the_refusal(self, node):
        no = SimpleNamespace(result=SimpleNamespace(successful=False, reason='No.'))
        node.detector = self._client(no)
        assert node.load_model('/m.tflite') == 'No.'

    def test_detections_off(self, node):
        node.detector = SimpleNamespace(services_are_ready=lambda: False)
        assert node.load_model('/m.tflite') == 'Detections are not running.'


class TestServer:
    @pytest.fixture
    def ask(self, models):
        cf.Handler.node = FakeCar()
        server = cf.webui.ThreadingHTTPServer(('127.0.0.1', 0), cf.Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        def request(method, path, body=None, origin=None):
            c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            c.request(method, path, body, {'Origin': origin} if origin else {})
            r = c.getresponse()
            return r.status, r.read()

        yield request
        server.shutdown()
        server.server_close()

    def test_upload_says_why_a_file_is_refused(self, ask, models):
        code, body = ask('POST', '/models/upload?name=my%20model.tflite', b'TFL3')
        assert code == 400
        assert json.loads(body) == {
            'ok': False,
            'message': 'The model is not compiled for the Edge TPU.',
        }

    def test_another_site_cannot_store_choose_or_delete(self, ask, models, monkeypatch):
        monkeypatch.setattr(detection_model, 'problem', lambda p: '')
        (models / 'm.tflite').write_bytes(b'x')
        site = 'http://elsewhere.test'
        assert ask('POST', '/models/upload?name=n.tflite', b'x', site)[0] == 403
        assert ask('POST', '/models/use', b'{"file": "m.tflite"}', site)[0] == 403
        assert ask('POST', '/models/delete', b'{"file": "m.tflite"}', site)[0] == 403
        assert [p.name for p in models.iterdir()] == ['m.tflite'] and not cf.Handler.node.loaded

    def test_state_and_models(self, ask):
        assert json.loads(ask('GET', '/state')[1])['params']['speed'] == 0.0
        assert len(json.loads(ask('GET', '/models')[1])) == 2

    def test_page(self, ask):
        code, body = ask('GET', '/')
        assert code == 200 and b'data-app="Car Follow"' in body


class TestDetectionsSwitch:
    VIEW = {
        'items': [
            {'id': 'camera', 'state': 'active', 'wanted': True},
            {'id': 'detections', 'state': 'inactive', 'wanted': False},
        ],
        'job': {'busy': False, 'message': 'Could not turn on detections.'},
    }

    def test_shows_the_cars_feature(self, monkeypatch):
        monkeypatch.setattr(followkit, 'home_page', lambda path: self.VIEW)
        assert followkit.feature('detections') == {
            'state': 'inactive',
            'wanted': False,
            'on': ['camera'],
            'message': 'Could not turn on detections.',
        }

    def test_no_home_page(self, monkeypatch):
        monkeypatch.setattr(followkit, 'home_page', lambda *a: None)
        assert followkit.feature('detections')['state'] == 'unknown'
        assert followkit.set_feature('detections', True) == 'The home page does not answer.'

    def test_asks_the_home_page_and_passes_on_a_refusal(self, monkeypatch):
        asked = []

        class Home(cf.webui.AppHandler):
            def do_GET(self):
                self.send_json(TestDetectionsSwitch.VIEW)

            def do_POST(self):
                asked.append((self.path, self.read_json()))
                ok = len(asked) == 1
                message = '' if ok else 'Another change is running.'
                self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)

        server = cf.webui.ThreadingHTTPServer(('127.0.0.1', 0), Home)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        monkeypatch.setattr(followkit.apps, 'home_port', lambda: server.server_port)
        try:
            assert followkit.feature('detections')['on'] == ['camera']
            assert followkit.set_feature('detections', False) == ''
            assert followkit.set_feature('detections', True) == 'Another change is running.'
        finally:
            server.shutdown()
            server.server_close()
        assert asked[0] == ('/api/feature', {'feature': 'detections', 'on': False})
