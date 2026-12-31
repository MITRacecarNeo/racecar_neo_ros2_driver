"""Sim Link: the car's description, the bridge's processes, the app and its CLI."""

from http.server import ThreadingHTTPServer
import json
import subprocess
import threading
from types import SimpleNamespace
import urllib.error
import urllib.request

from conftest import load_script
import pytest
from racecar_neo_ros2_driver import simlink
import yaml

load_script('webui')
app = load_script('simlink_app')
cli = load_script('racecar_simlink')

TCP = (
    '  sl  local_address rem_address   st tx_queue\n'
    '   0: 00000000:2382 00000000:0000 0A 00000000\n'
    '   1: 0100007F:1F94 0100007F:9999 01 00000000\n'
)


@pytest.fixture
def profile(tmp_path, monkeypatch):
    monkeypatch.setenv('RACECAR_CONFIG_DIR', str(tmp_path))
    (tmp_path / 'params').mkdir()
    return tmp_path / 'params'


def keys(tree, prefix=''):
    out = set()
    for key, value in tree.items():
        out.add(prefix + key)
        if isinstance(value, dict):
            out |= keys(value, f'{prefix}{key}.')
    return out


class TestListening:
    def test_reads_the_kernel_table(self, tmp_path):
        table = tmp_path / 'tcp'
        table.write_text(TCP)
        assert simlink.listening(0x2382, (table,))
        assert not simlink.listening(0x1F94, (table,))  # connected, not listening
        assert not simlink.listening(1, (table, tmp_path / 'missing'))


class TestCarInfo:
    def test_an_uncalibrated_car_keeps_every_key(self, profile):
        info = simlink.car_info('1.2.3', {}, {})
        assert info['link_interface'] == '1.1' and info['driver_version'] == '1.2.3'
        assert info['services'] == {'autonomy': False, 'mapview': False, 'simlink': False}
        assert info['ports'] == {'bridge': 9090, 'api': 8084}
        assert info['firmware']['source'] is None and info['firmware']['max_speed_mps'] is None
        assert info['lidar']['samples'] is None
        assert info['frames']['laser_x_mm'] == 238.3
        cal = info['calibration']
        assert cal['steady_speed_mps'] is None and cal['calibrated'] is None
        assert cal['turn_radius_mm'] == {'left': None, 'right': None}
        assert cal['speed_scale'] == 1.0
        assert info['caps'] == {
            'mapping_speed_cap': 0.02,
            'sim_speed_cap': None,
            'speed_cap': None,
        }
        assert info['twin'] == {'available': False}

    def test_the_car_profile_wins(self, profile):
        (profile / 'dynamics.yaml').write_text(
            '# Per-car values; last written by calibrate_dynamics.py, 2026-11-07 01:41:45.\n'
            'steady_speed_mps_025: 0.6\nsteady_speed_mps_10: 1.05\nsteady_speed_mps_rev10: -1.2\n'
            'turn_radius_mm_left: 417\n'
        )
        (profile / 'throttle.yaml').write_text(
            '# 2026-11-09 14:39:53\n'
            'throttle_node:\n  ros__parameters: {steering_trim: 0.02, speed_cap: 0.15}\n'
        )
        (profile / 'frames.yaml').write_text('laser_yaw_deg: 179.6\n')
        info = simlink.car_info('1', {'simlink': True}, {})
        cal = info['calibration']
        assert cal['steady_speed_mps'] == {'0.25': 0.6, '1.0': 1.05}
        assert cal['turn_radius_mm'] == {'left': 417.0, 'right': None}
        assert cal['steering_trim'] == 0.02 and cal['calibrated'] == '2026-11-09T14:39:53'
        assert info['caps']['speed_cap'] == 0.15
        assert info['frames']['laser_yaw_deg'] == 179.6
        assert info['services']['simlink'] is True
        assert keys(info) >= keys(simlink.car_info('1', {}, {})) - {
            'calibration.steady_speed_mps.0.25'
        }

    def test_firmware_and_lidar(self, profile):
        firmware = {'fw.version': '0.9.2', 'speed.min_mps': '0.500', 'speed.max_mps': 'nan'}
        scan = SimpleNamespace(
            ranges=[1.0] * 1080, angle_min=-3.14159274, angle_max=3.14159274,
            range_min=0.05, range_max=float('inf'), scan_time=0.134,
        )  # fmt: skip
        info = simlink.car_info('1', {}, firmware, scan)
        assert info['firmware']['source'] == 'firmware'
        assert info['firmware']['min_speed_mps'] == 0.5
        assert info['firmware']['max_speed_mps'] is None
        assert info['lidar']['samples'] == 1080 and info['lidar']['rate_hz'] == 7.5
        assert info['lidar']['range_max'] is None
        json.dumps(info, allow_nan=False)


class Proc:
    def __init__(self, world, argv):
        self.world, self.argv, self.returncode = world, argv, None
        self.signals = []
        self.stubborn = False

    def poll(self):
        return self.returncode

    def send_signal(self, sig):
        self.signals.append(sig)
        if not self.stubborn:
            self.returncode = 0

    def wait(self, timeout=None):
        if self.returncode is None:
            raise subprocess.TimeoutExpired('x', timeout)

    def kill(self):
        self.signals.append('kill')
        self.returncode = -9


class World:
    """Children that open the port while the first one runs."""

    def __init__(self):
        self.procs = []
        self.taken = False
        self.dead = False

    def popen(self, argv):
        proc = Proc(self, argv)
        if self.dead:
            proc.returncode = 1
        self.procs.append(proc)
        return proc

    def listening(self):
        return self.taken or any(p.argv == ['ws'] and p.returncode is None for p in self.procs)

    def bridge(self, argvs=lambda: [['ws'], ['api']]):
        return app.Bridge(argvs, listening=self.listening, popen=self.popen)


class TestBridge:
    def test_off_until_switched_on(self):
        world = World()
        bridge = world.bridge()
        assert not bridge.on and not world.procs
        bridge.start()
        assert bridge.on and [p.argv for p in world.procs] == [['ws'], ['api']]
        bridge.start()
        assert len(world.procs) == 2
        bridge.stop()
        assert not bridge.on and all(p.returncode is not None for p in world.procs)

    def test_a_child_that_ignores_the_stop_is_killed(self, monkeypatch):
        monkeypatch.setattr(app, 'STOP_TIMEOUT_SEC', 0.1)
        world = World()
        bridge = world.bridge()
        bridge.start()
        world.procs[0].stubborn = True
        world.procs[0].wait = lambda timeout=None: (
            None if world.procs[0].returncode is not None else Proc.wait(world.procs[0], timeout)
        )
        bridge.stop()
        assert world.procs[0].signals[-1] == 'kill' and not world.listening()

    def test_a_taken_port_is_refused(self):
        world = World()
        world.taken = True
        bridge = world.bridge()
        bridge.start()
        assert not bridge.on and bridge.message == 'Port 9090 is in use' and not world.procs

    def test_not_installed(self):
        def missing():
            raise LookupError('rosbridge_server')

        bridge = World().bridge(missing)
        bridge.start()
        assert not bridge.on and bridge.message == 'Rosbridge is not installed'

    def test_a_bridge_that_dies_at_once_reads_off(self):
        world = World()
        world.dead = True
        bridge = world.bridge()
        bridge.start()
        assert not bridge.wanted and bridge.message == 'Could not start Sim Link'

    def test_an_exited_child_is_started_again_then_given_up(self):
        world = World()
        bridge = world.bridge()
        bridge.start()
        for i in range(app.MAX_RESTARTS):
            world.procs[-1].returncode = 1
            bridge.check(100.0 + i)
            assert bridge.on and world.procs[-1].argv == ['api']
        world.procs[-1].returncode = 1
        bridge.check(110.0)
        assert not bridge.on and bridge.message == 'Sim Link stopped'

    def test_restarts_far_apart_do_not_add_up(self):
        world = World()
        bridge = world.bridge()
        bridge.start()
        for i in range(app.MAX_RESTARTS + 3):
            world.procs[-1].returncode = 1
            bridge.check(1000.0 * (i + 1))
        assert bridge.on

    def test_stays_off_after_a_stop(self):
        world = World()
        bridge = world.bridge()
        bridge.start()
        bridge.stop()
        bridge.check(5.0)
        assert len(world.procs) == 2


class FakeLink:
    def __init__(self):
        self.on = False

    def switch(self, on):
        self.on = on

    def state(self):
        return {'on': self.on, 'starting': False, 'clients': 0, 'teleop': True,
                'autonomy': False, 'message': ''}  # fmt: skip


@pytest.fixture
def server(monkeypatch):
    app.Handler.link = FakeLink()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), app.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    monkeypatch.setattr(simlink.apps, 'port', lambda _id: srv.server_address[1])
    yield srv
    srv.shutdown()
    srv.server_close()


def post(srv, body, headers=None):
    url = f'http://127.0.0.1:{srv.server_address[1]}/api/link'
    return urllib.request.urlopen(
        urllib.request.Request(url, data=body, headers=headers or {}), timeout=5
    )


class TestApp:
    def test_page_and_switch(self, server):
        url = f'http://127.0.0.1:{server.server_address[1]}/'
        page = urllib.request.urlopen(url, timeout=5).read().decode()
        assert 'role="switch"' in page and '{{' not in page
        assert simlink.app_request()['on'] is False
        assert simlink.app_request(on=True)['on'] is True
        assert simlink.app_request(on=False)['on'] is False

    @pytest.mark.parametrize('body', [b'{}', b'{"on": 1}', b'nonsense'])
    def test_a_malformed_request_changes_nothing(self, server, body):
        with pytest.raises(urllib.error.HTTPError) as err:
            post(server, body)
        assert err.value.code == 400 and app.Handler.link.on is False

    def test_another_site_cannot_switch_it(self, server):
        with pytest.raises(urllib.error.HTTPError) as err:
            post(server, b'{"on": true}', {'Origin': 'http://elsewhere.test'})
        assert err.value.code == 403 and app.Handler.link.on is False

    def test_uses_the_shipped_lists_only(self):
        text = (app.HERE / 'simlink_app.py').read_text()
        assert "config_dir() / 'simlink.yaml'" in text and 'param_override' not in text


class TestCli:
    def test_status_without_the_app_is_off(self, monkeypatch, capsys):
        monkeypatch.setattr(simlink, 'app_request', lambda **_: None)
        assert cli.main(['status']) == 0
        assert capsys.readouterr().out == 'Sim Link: off\n'

    def test_on_and_off(self, server, capsys):
        assert cli.main(['on']) == 0
        assert cli.main(['off']) == 0
        out = capsys.readouterr().out.splitlines()
        assert out == ['Sim Link: on, 0 simulators connected', 'Sim Link: off']

    def test_a_refused_start_fails(self, monkeypatch, capsys):
        state = {'on': False, 'message': 'Port 9090 is in use'}
        monkeypatch.setattr(simlink, 'app_request', lambda **_: state)
        assert cli.main(['on']) == 1
        assert 'Port 9090 is in use' in capsys.readouterr().err

    def test_on_fails_when_the_app_cannot_start(self, monkeypatch, capsys):
        monkeypatch.setenv('RACECAR_SYSTEMCTL', 'false')
        monkeypatch.setattr(simlink, 'app_request', lambda **_: None)
        assert cli.main(['on']) == 1
        assert 'Could not start Sim Link' in capsys.readouterr().err


def test_the_bridge_port_matches_the_configuration():
    config = app.HERE.parent / 'config' / 'simlink.yaml'
    assert yaml.safe_load(config.read_text())['/**']['ros__parameters']['port'] == (
        simlink.BRIDGE_PORT
    )
