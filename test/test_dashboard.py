"""Unit tests for scripts/dashboard.py."""

from collections import deque
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading
import time
from types import SimpleNamespace

from conftest import completed, load_script
import pytest


@pytest.fixture(autouse=True)
def set_up_car(car_profile_dir):
    """Give each test a car that finished `racecar setup car`, so apps open."""
    import yaml

    car_setup = load_script('car_setup')
    car_profile_dir.mkdir(parents=True, exist_ok=True)
    setup = {key: {'done': '2026-11-09 12:00', 'by': 'user'} for key in car_setup.STEP_KEYS}
    (car_profile_dir / 'car.yaml').write_text(yaml.safe_dump({'name': 'test', 'setup': setup}))
    return car_profile_dir


@pytest.fixture(scope='module')
def dashboard():
    return load_script('dashboard')


class TestMonitoredAndRateTopics:
    EXPECTED_NODES = {
        'led',
        'pit',
        'throttle',
        'mux',
        'gamepad',
        'imu_fusion',
        'lidar',
        'realsense',
        'edgetpu',
        'dotmatrix',
    }

    def test_monitored_covers_all_subsystems(self, dashboard):
        # Includes nodes the watchdog does not supervise (edgetpu, dotmatrix).
        assert set(dashboard.MONITORED) == self.EXPECTED_NODES

    @pytest.mark.parametrize('name', sorted(EXPECTED_NODES))
    def test_monitored_entry_has_label_and_topic(self, dashboard, name):
        cfg = dashboard.MONITORED[name]
        assert 'label' in cfg and cfg['label']
        assert 'topic' in cfg and cfg['topic'].startswith('/')

    def test_rate_topics_subset_of_known_publishers(self, dashboard):
        # The RealSense card watches /camera/color; depth and its IMU are
        # rate-monitored too.
        known = {cfg['topic'] for cfg in dashboard.MONITORED.values()}
        known |= {'/camera/depth', '/imu/realsense'}
        for t in dashboard.DISPLAY_RATE_TOPICS:
            assert t in known, f'{t} in the rates table but no known node publishes it'


class TestGetStatus:
    def test_returns_dict_with_required_keys(self, dashboard):
        snapshot = dashboard.get_status()
        for key in (
            'timestamp',
            'nodes',
            'node_list',
            'topic_list',
            'rates',
            'watchdog_log',
            'log_dir',
            'autonomy',
        ):
            assert key in snapshot

    def test_status_is_json_serializable(self, dashboard):
        # /api/status serves this through json.dumps.
        json.dumps(dashboard.get_status())


class _Clock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def monotonic(self) -> float:
        return self.t


@pytest.fixture
def sampler(dashboard, monkeypatch):
    """Build a _RateSampler with its bookkeeping but no rclpy node behind it."""
    clock = _Clock()
    monkeypatch.setattr(dashboard, 'time', clock)
    s = dashboard._RateSampler.__new__(dashboard._RateSampler)
    s._window = 3.0
    s._stamps = {'/scan': deque(), '/motor': deque()}
    s._lock = threading.Lock()
    s._diagnostic_rates = {}
    s._diagnostic_last_update = {}
    return s, clock


def _diagnostics(name, rate):
    value = SimpleNamespace(key='Actual frequency (Hz)', value=rate)
    return SimpleNamespace(status=[SimpleNamespace(name=name, values=[value])])


class TestRateSampler:
    def test_rate_is_arrivals_over_the_window(self, sampler):
        s, clock = sampler
        for i in range(30):
            clock.t = 1000.0 + i * 0.1
            s._record('/scan')
        clock.t = 1002.95
        assert s.measure_hz('/scan') == pytest.approx(10.0)

    def test_arrivals_older_than_the_window_are_dropped(self, sampler):
        s, clock = sampler
        for _ in range(30):
            s._record('/scan')
        clock.t += 3.5
        assert s.measure_hz('/scan') is None

    def test_a_single_arrival_is_not_a_rate(self, sampler):
        s, _ = sampler
        s._record('/motor')
        assert s.measure_hz('/motor') is None

    def test_unknown_topic_is_none(self, sampler):
        s, _ = sampler
        assert s.measure_hz('/nope') is None

    def test_realsense_rate_comes_from_diagnostics(self, sampler):
        s, _ = sampler
        s._record_diagnostics(_diagnostics('camera: color', '59.4'))
        assert s.measure_hz('/camera/color') == pytest.approx(59.4)

    def test_stale_diagnostics_read_as_no_data(self, sampler):
        s, clock = sampler
        s._record_diagnostics(_diagnostics('camera: depth', '29.8'))
        clock.t += 3.5
        assert s.measure_hz('/camera/depth') is None

    def test_realsense_without_diagnostics_is_none(self, sampler):
        s, _ = sampler
        assert s.measure_hz('/imu/realsense') is None


class TestMeasureHz:
    def test_no_sampler_reads_as_no_data(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', None)
        assert dashboard._measure_hz('/scan') is None

    def test_delegates_to_the_sampler(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', SimpleNamespace(measure_hz=lambda t: 7.2))
        assert dashboard._measure_hz('/scan') == 7.2


class TestSystemHealth:
    def test_collect_system_health_keys(self, dashboard):
        # Without vcgencmd every entry still exists, as unavailable.
        health = dashboard._collect_system_health()
        assert set(health) == {'data', 'rtc'}
        for entry in health.values():
            assert {'label', 'status', 'detail'} <= set(entry)
            assert entry['status'] in ('healthy', 'stale', 'dead')

    @pytest.mark.parametrize(
        'temp,status,tail',
        [(None, 'healthy', 'free'), (57.0, 'healthy', '57 \u00b0C'), (72.0, 'stale', 'Drive hot')],
    )
    def test_data_drive_temperature(self, dashboard, monkeypatch, tmp_path, temp, status, tail):
        from racecar_neo_ros2_driver import data_root

        monkeypatch.setattr(data_root, 'resolve', lambda: (tmp_path, ''))
        monkeypatch.setattr(data_root, 'on_nvme', lambda p: True)
        monkeypatch.setattr(dashboard.shutil, 'disk_usage', lambda p: SimpleNamespace(free=400e9))
        entry = dashboard.data_root_health(temp)
        assert entry['status'] == status and entry['detail'].endswith(tail)


class TestPower:
    def test_steady_input(self, dashboard):
        v = dashboard.power_view(4.91, 4.89, 0, False)
        assert (v['status'], v['detail'], v['low']) == ('healthy', '4.91 V', 4.89)
        assert v['limits'] == [4.75, 4.85]

    def test_dip_between_ticks_warns_or_fails(self, dashboard):
        assert dashboard.power_view(4.91, 4.80, 0, False)['status'] == 'stale'
        assert dashboard.power_view(4.91, 4.70, 0, False)['status'] == 'dead'

    def test_under_voltage_now_fails(self, dashboard):
        v = dashboard.power_view(4.91, None, 0x50005, True)
        assert v['status'] == 'dead'
        assert v['detail'] == '4.91 V. Under-voltage now. Low earlier this boot'

    def test_earlier_dip_warns(self, dashboard):
        v = dashboard.power_view(4.91, None, 0x50000, False)
        assert (v['status'], v['notes']) == ('stale', 'Low earlier this boot')

    def test_throttled_now_warns(self, dashboard):
        assert dashboard.power_view(4.91, None, 0x4, False)['notes'] == 'Throttled now'

    def test_no_reading(self, dashboard):
        assert dashboard.power_view(None, None, None, None)['status'] == 'dead'

    def test_watch_keeps_the_lowest_until_taken(self, dashboard):
        readings = iter([4.9, 4.7, 4.95, None, 4.88])
        watch = dashboard.Ext5vWatch(lambda: next(readings))
        for _ in range(4):
            watch.sample()
        assert watch.take() == (4.95, 4.7)
        watch.sample()
        assert watch.take() == (4.88, 4.88)
        assert watch.take() == (4.88, None)

    def test_page_keeps_the_lowest_since_it_opened(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "['health', 'power', 'bolt', 'Power', 'compute']" in html
        assert 'powerLow = Math.min(' in html and 'h.limits' in html


class TestDashboardHTML:
    def test_html_template_present(self, dashboard):
        assert '<!DOCTYPE html>' in dashboard.webui.read_page(dashboard._HTML_PATH)

    def test_html_references_api_endpoint(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "'api/status'" in html and "'api/status?refresh=1'" in html

    def test_title_says_racecar(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'RACECAR Neo' in html
        assert 'UAV Neo' not in html

    def test_system_health_section_present(self, dashboard):
        # The target div and the JS field name must agree.
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="system-health"' in html
        assert 'data.system_health' in html


class TestConfig:
    def test_port_matches_the_service(self, dashboard):
        assert dashboard.PORT == 8080


class TestWatchdogView:
    def test_no_watchdog_state_keeps_the_topic_status(self, dashboard):
        assert dashboard.watchdog_view('dead', None) == ('dead', '')

    def test_healthy_keeps_the_topic_status(self, dashboard):
        assert dashboard.watchdog_view('healthy', {'state': 'healthy'}) == ('healthy', '')

    def test_gave_up_is_dead_with_advice(self, dashboard):
        status, detail = dashboard.watchdog_view('dead', {'state': 'gave_up'})
        assert status == 'dead' and 'gave up' in detail

    def test_no_device_is_amber(self, dashboard):
        assert dashboard.watchdog_view('dead', {'state': 'no_device'})[0] == 'stale'

    def test_restarting_shows_the_count(self, dashboard):
        status, detail = dashboard.watchdog_view('dead', {'state': 'restarting', 'restarts': 3})
        assert status == 'stale' and '3' in detail

    def test_disabled_is_gray(self, dashboard):
        assert dashboard.watchdog_view('dead', {'state': 'disabled'})[0] == 'unsupervised'


class TestAutonomyView:
    def test_stopped_or_never_started_is_gray(self, dashboard):
        for values in (None, {'mode': 'off', 'map': 'room'}):
            view = dashboard.autonomy_view(values, 1.0)
            assert view['status'] == 'unsupervised' and view['headline'] == 'Stopped'
            assert view['port'] == 8084

    def test_localized_is_healthy_with_fit_and_spread(self, dashboard):
        values = {
            'mode': 'localization', 'map': 'room', 'localizer': 'amcl', 'localized': 'true',
            'scan_fit': '0.81', 'pose_sd_m': '0.12', 'pose_sd_deg': '5.3',
        }  # fmt: skip
        view = dashboard.autonomy_view(values, 0.5)
        assert view['status'] == 'healthy'
        assert view['headline'] == 'Localization on room (amcl)'
        assert view['lines'] == ['Localized', 'Scan fit 81%', 'Spread 0.12 m, 5 deg']

    def test_not_localized_is_yellow(self, dashboard):
        view = dashboard.autonomy_view({'mode': 'localization', 'localized': 'false'}, 0.5)
        assert view['status'] == 'stale' and view['lines'][0] == 'Not localized'

    def test_mapping_shows_the_save(self, dashboard):
        values = {'mode': 'mapping', 'map': 'hall', 'localized': 'true'}
        view = dashboard.autonomy_view(values, 0.5)
        assert view['headline'] == 'Mapping on hall' and view['lines'][-1] == 'Not saved'
        no_map = dashboard.autonomy_view({'mode': 'mapping', 'localized': 'false'}, 0.5)
        assert no_map['headline'] == 'Mapping. No map'
        late = dashboard.autonomy_view(values, 60.0)
        assert late['lines'] == ['No status for 60 s.']

    def test_old_status_is_red(self, dashboard):
        view = dashboard.autonomy_view({'mode': 'mapping', 'map': 'hall'}, 12.0)
        assert view['status'] == 'dead' and '12 s' in view['lines'][0]

    def test_html_has_the_autonomy_section(self, dashboard):
        html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
        assert 'id="autonomy"' in html and 'data.autonomy' in html


class FakeRun:
    """subprocess.run stand-in: answers is-active from `states`, records the rest."""

    def __init__(self, states, fail=None, stderr=''):
        self.states, self.fail, self.stderr, self.calls = dict(states), fail, stderr, []

    def __call__(self, argv, **_):
        self.calls.append(argv)
        if argv[1] == 'is-active':
            out = '\n'.join(self.states.get(u, 'inactive') for u in argv[2:])
            return completed(stdout=out, returncode=0, stderr='')
        verb, unit = argv[-2], argv[-1]
        if self.fail == verb:
            return completed(stdout='', returncode=1, stderr=self.stderr)
        self.states[unit] = 'active' if verb == 'start' else 'inactive'
        return completed(stdout='', returncode=0, stderr='')


class TestHome:
    def test_apps_cover_every_dashboard(self, dashboard):
        ports = [a['port'] for a in dashboard.APPS]
        assert ports == [8088, 8888, 8089, 8086, 8087, 8085, 8091, 8092, 8093, 8081, 8095,
                         8082, 8083, 8096, 8094, 8084, 8090, 8097]  # fmt: skip
        groups = {g: [a['id'] for a in dashboard.APPS if a['group'] == g]
                  for g in ('core', 'tools', 'dashboards', 'autonomy')}  # fmt: skip
        assert groups == {
            'core': ['profile', 'jupyter', 'files'],
            'tools': ['terminal', 'browser', 'camlabel', 'capture', 'review', 'simlink'],
            'dashboards': [
                'webteleop',
                'instructionfollow',
                'linefollow',
                'wallfollow',
                'markerfollow',
                'carfollow',
            ],
            'autonomy': ['mapview', 'planner', 'modules'],
        }
        assert next(a for a in dashboard.APPS if a['id'] == 'mapview')['name'] == 'Mapper'
        exclusive = [a['id'] for a in dashboard.APPS if a['exclusive']]
        assert exclusive == [
            'webteleop',
            'instructionfollow',
            'linefollow',
            'wallfollow',
            'markerfollow',
            'carfollow',
            'planner',
            'modules',
        ]
        startable = [a['id'] for a in dashboard.APPS if a['startable']]
        assert startable == [
            'terminal',
            'browser',
            'camlabel',
            'capture',
            'review',
            'simlink',
            'webteleop',
            'instructionfollow',
            'linefollow',
            'wallfollow',
            'markerfollow',
            'carfollow',
            'planner',
            'modules',
        ]

    def test_every_app_icon_exists(self, dashboard):
        scripts = Path(__file__).resolve().parent.parent / 'scripts'
        icons = (scripts / 'web' / 'icons.svg').read_text()
        for app in dashboard.APPS:
            assert f'id="{app["icon"]}"' in icons, app['icon']

    def test_terminal_starts_when_opened(self, dashboard):
        run = FakeRun({})
        assert dashboard.open_app('terminal', run) == (True, 'Terminal started.')
        assert run.states['racecar-terminal'] == 'active'
        assert dashboard.open_app('terminal', run) == (True, 'Terminal is running.')

    def test_clear_apps_stops_the_terminal_too(self, dashboard):
        run = FakeRun({'racecar-terminal': 'active', 'racecar-camlabel': 'active'})
        dashboard.clear_apps(run)
        assert run.states['racecar-terminal'] == 'inactive'
        assert run.states['racecar-camlabel'] == 'inactive'

    def test_open_exclusive_stops_the_other_first(self, dashboard):
        run = FakeRun({'racecar-webteleop': 'active'})
        ok, _ = dashboard.open_app('linefollow', run)
        assert ok
        verbs = [(c[-2], c[-1]) for c in run.calls if c[1] == '--no-ask-password']
        assert verbs == [('stop', 'racecar-webteleop'), ('start', 'racecar-linefollow')]

    @pytest.fixture
    def lease(self, tmp_path, monkeypatch):
        from racecar_neo_ros2_driver import drive_lease

        monkeypatch.setenv(drive_lease.FOLDER_ENV, str(tmp_path))
        return lambda owner, name: drive_lease.DriveLease(owner, name, tmp_path)

    @pytest.mark.parametrize('owner, name', [('program', 'Program'), ('nav', 'racecar nav'),
                                             ('calibration', 'Calibration')])  # fmt: skip
    def test_a_driving_app_does_not_open_over_a_program(self, dashboard, lease, owner, name):
        lease(owner, name).take()
        run = FakeRun({'racecar-webteleop': 'active'})
        assert dashboard.open_app('linefollow', run) == (False, f'{name} is driving.')
        assert run.states['racecar-webteleop'] == 'active'
        assert dashboard.open_app('webteleop', run)[0]
        assert dashboard.open_app('camlabel', run)[0]

    def test_between_apps_the_page_asks_instead(self, dashboard, lease):
        lease('nav', 'Planner').take()
        assert dashboard.open_app('linefollow', FakeRun({}))[0]
        assert dashboard.driver_view() == {'name': 'Planner', 'share': False, 'moves': 'Planner'}

    def test_an_app_that_stands_still_moves_nothing(self, dashboard, lease):
        app = lease('webteleop', 'Web Teleop')
        app.idle = True
        app.take()
        assert dashboard.driver_view() == {'name': 'Web Teleop', 'share': False, 'moves': ''}

    def test_open_running_exclusive_does_nothing(self, dashboard):
        run = FakeRun({'racecar-wallfollow': 'active'})
        assert dashboard.open_app('wallfollow', run)[0]
        assert not [c for c in run.calls if c[1] == '--no-ask-password']

    def test_open_camlabel_leaves_the_driving_app_running(self, dashboard):
        run = FakeRun({'racecar-webteleop': 'active'})
        ok, message = dashboard.open_app('camlabel', run)
        assert ok and message == 'Camera Label started.'
        assert run.states['racecar-webteleop'] == 'active'
        assert run.states['racecar-camlabel'] == 'active'

    def test_open_stopped_core_app_says_it_could_not(self, dashboard):
        run = FakeRun({'racecar-mapview': 'inactive'})
        ok, message = dashboard.open_app('mapview', run)
        assert not ok and message == 'Could not start Mapper.'
        assert not [c for c in run.calls if c[1] == '--no-ask-password']

    def test_clear_apps_leaves_the_boot_apps(self, dashboard):
        run = FakeRun(
            {
                'racecar-mapview': 'active',
                'racecar-jupyter': 'active',
                'racecar-webteleop': 'active',
                'racecar-camlabel': 'active',
                'racecar-dashboard': 'active',
                'racecar-teleop': 'active',
            }
        )
        assert dashboard.clear_apps(run) == (True, '')
        assert run.states['racecar-webteleop'] == 'inactive'
        assert run.states['racecar-camlabel'] == 'inactive'
        for unit in ('racecar-mapview', 'racecar-jupyter', 'racecar-dashboard', 'racecar-teleop'):
            assert run.states[unit] == 'active'

    def test_clear_one_app_leaves_the_others(self, dashboard):
        run = FakeRun({'racecar-webteleop': 'active', 'racecar-camlabel': 'active'})
        assert dashboard.clear_app('camlabel', run) == (True, '')
        assert run.states['racecar-camlabel'] == 'inactive'
        assert run.states['racecar-webteleop'] == 'active'

    @pytest.mark.parametrize('target', ['mapview', 'jupyter', 'profile', 'files', 'teleop', ''])
    def test_a_boot_app_is_not_cleared(self, dashboard, target):
        run = FakeRun({'racecar-mapview': 'active', 'racecar-jupyter': 'active'})
        assert not dashboard.clear_app(target, run)[0]
        assert not run.calls

    def test_clear_one_app_failure_names_it(self, dashboard):
        run = FakeRun({'racecar-linefollow': 'active'}, fail='stop', stderr='Failed to stop.')
        assert dashboard.clear_app('linefollow', run) == (False, 'Could not stop Line Follow.')

    def test_the_page_may_stop_what_it_marks(self, dashboard):
        rules = Path(dashboard.__file__).parent / 'polkit' / '49-racecar-dashboards.rules'
        marked = {a['unit'] for a in dashboard.app_list({}) if a['clearable']}
        allowed = set(re.findall(r'"(racecar-[a-z]+)[.]service"', rules.read_text()))
        assert marked == allowed

    def test_clear_apps_failure_is_one_line(self, dashboard):
        stderr = 'Failed to stop: Interactive authentication required.'
        run = FakeRun({'racecar-linefollow': 'active'}, fail='stop', stderr=stderr)
        assert dashboard.clear_apps(run) == (False, 'Could not stop the apps.')

    def test_clear_apps_with_none_running(self, dashboard):
        assert dashboard.clear_apps(FakeRun({})) == (True, '')

    def test_clear_log_hides_earlier_lines_and_keeps_the_file(
        self, dashboard, tmp_path, monkeypatch
    ):
        log = tmp_path / 'watchdog.log'
        log.write_text('old 1\nold 2\n')
        monkeypatch.setattr(dashboard, 'WATCHDOG_LOG', log)
        monkeypatch.setattr(dashboard, 'WATCHDOG_CLEARED', tmp_path / 'watchdog.cleared')
        assert dashboard._read_watchdog_tail() == ['old 1', 'old 2']
        assert dashboard.clear_watchdog_log() == (True, 'Log cleared.')
        assert dashboard._read_watchdog_tail() == []
        with log.open('a') as f:
            f.write('new 1\n')
        assert dashboard._read_watchdog_tail() == ['new 1']
        assert log.read_text().startswith('old 1')
        log.write_text('fresh\n')  # a new session's log is shorter than the mark
        assert dashboard._read_watchdog_tail() == ['fresh']

    def test_open_refuses_unknown(self, dashboard):
        assert dashboard.open_app('../x', FakeRun({})) == (False, 'Reload the page.')

    def test_app_ready_needs_an_answer(self, dashboard):
        server = ThreadingHTTPServer(('127.0.0.1', 0), BaseHTTPRequestHandler)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            assert dashboard.app_ready(port)
        finally:
            server.shutdown()
            server.server_close()
        assert not dashboard.app_ready(port, timeout=0.2)

    def test_launch_page_opens_then_waits(self, dashboard):
        html = dashboard.webui.read_page(dashboard._LAUNCH_PATH)
        assert "RcnApi.post('api/open'" in html and 'api/ready?app=' in html
        assert 'location.replace' in html and 'id="cancel"' in html
        assert 'window.close()' in html
        assert 'Try again' not in html

    def test_unit_states_in_order(self, dashboard):
        run = FakeRun({'racecar-mapview': 'active', 'racecar-jupyter': 'failed'})
        states = dashboard.unit_states(['racecar-mapview', 'racecar-jupyter', 'racecar-x'], run)
        assert states == {
            'racecar-mapview': 'active',
            'racecar-jupyter': 'failed',
            'racecar-x': 'inactive',
        }
        apps = dashboard.app_list(states)
        by_id = {a['id']: a['state'] for a in apps}
        assert by_id['mapview'] == 'active' and by_id['webteleop'] == 'unknown'
        assert by_id['terminal'] == 'unknown'

    def test_activate_stops_the_running_lab_first(self, dashboard):
        run = FakeRun({'racecar-webteleop': 'active', 'racecar-mapview': 'active'})
        ok, message = dashboard.activate('wallfollow', run)
        assert ok and message == 'Wall Follow active.'
        verbs = [(c[-2], c[-1]) for c in run.calls if c[1] == '--no-ask-password']
        assert verbs == [('stop', 'racecar-webteleop'), ('start', 'racecar-wallfollow')]
        assert run.states['racecar-mapview'] == 'active'  # core services untouched

    def test_activate_none_stops_every_lab(self, dashboard):
        run = FakeRun({'racecar-linefollow': 'active'})
        assert dashboard.activate('none', run) == (True, 'Lab dashboards stopped.')
        assert run.states['racecar-linefollow'] == 'inactive'

    def test_activate_failure_names_the_app(self, dashboard):
        stderr = 'Failed to start: Interactive authentication required.'
        run = FakeRun({}, fail='start', stderr=stderr)
        ok, message = dashboard.activate('linefollow', run)
        assert not ok and message == ('Could not start Line Follow.')

    def test_activate_refuses_unknown_and_core_units(self, dashboard):
        run = FakeRun({})
        for target in ('mapview', 'jupyter', 'camlabel', '../x', ''):
            ok, _ = dashboard.activate(target, run)
            assert not ok
        assert all(c[1] == 'is-active' for c in run.calls) or run.calls == []

    def test_polkit_rule_scope(self):
        scripts = Path(__file__).resolve().parent.parent / 'scripts'
        text = (scripts / 'polkit' / '49-racecar-dashboards.rules').read_text()
        for unit in (
            'racecar-webteleop',
            'racecar-instructionfollow',
            'racecar-linefollow',
            'racecar-wallfollow',
            'racecar-markerfollow',
            'racecar-carfollow',
            'racecar-modules',
            'racecar-camlabel',
            'racecar-terminal',
        ):
            assert f'"{unit}.service"' in text
        assert '["start", "stop"]' in text and 'subject.user === "racecar"' in text
        for core in (
            'racecar-dashboard',
            'racecar-teleop',
            'racecar-autonomy',
            'racecar-mapview',
            'racecar-jupyter',
        ):
            assert core not in text
        assert 'enable' not in text.split('polkit.addRule')[1]
        assert '49-racecar-dashboards.rules' in (scripts / 'setup_user_env.sh').read_text()

    def test_teleop_rule_allows_restart_only(self):
        scripts = Path(__file__).resolve().parent.parent / 'scripts'
        rule = (scripts / 'polkit' / '49-racecar-teleop.rules').read_text()
        body = rule.split('polkit.addRule')[1]
        assert '"racecar-teleop.service"' in body and 'action.lookup("verb") === "restart"' in body
        assert 'subject.user === "racecar"' in body
        for other in ('"start"', '"stop"', 'enable', 'racecar-autonomy'):
            assert other not in body
        assert '49-racecar-teleop.rules' in (scripts / 'setup_user_env.sh').read_text()

    def test_restart_rule_covers_the_core_web_and_guard_units_only(self):
        scripts = Path(__file__).resolve().parent.parent / 'scripts'
        rule = (scripts / 'polkit' / '49-racecar-restart.rules').read_text()
        body = rule.split('polkit.addRule')[1]
        for unit in ('racecar-dashboard', 'racecar-mapview', 'racecar-battery-guard'):
            assert f'"{unit}.service"' in body
        assert 'action.lookup("verb") === "restart"' in body
        assert 'subject.user === "racecar"' in body
        for other in ('"start"', '"stop"', 'enable', 'racecar-autonomy', 'racecar-teleop'):
            assert other not in body

    def test_service_restart_runs_without_sudo(self):
        tool = (Path(__file__).resolve().parent.parent / 'scripts' / 'racecar-tool.sh').read_text()
        block = tool.split('                restart)\n', 1)[1].split(';;', 1)[0]
        assert 'systemctl restart "racecar-${1:-teleop}"' in block
        assert 'sudo systemctl' not in block

    def test_page_uses_the_shared_assets(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'ui/rcn.css' in html and 'ui/brand/' in html and 'launch?app=' in html
        assert html.count('ui/brand/mark.png') == 1, 'one logo on the page, in color'
        assert 'ui/brand/lockup' not in html


class TestHistory:
    def test_window_drops_old_samples(self, dashboard):
        h = dashboard.History(window_sec=100)
        h.add(0.0, 8.0, 1.0)
        h.add(150.0, 7.9, 2.0)
        assert h.buckets(150.0, bucket_sec=10) == [[155.0, 7.9, 2.0]]

    def test_buckets_average_each_interval(self, dashboard):
        h = dashboard.History(window_sec=1000)
        for t, v, a in ((0, 8.0, 1.0), (5, 8.2, 3.0), (12, 7.0, 0.5)):
            h.add(float(t), v, a)
        assert h.buckets(20.0, bucket_sec=10) == [[5.0, 8.1, 2.0], [15.0, 7.0, 0.5]]

    def test_latest_has_age(self, dashboard):
        h = dashboard.History()
        assert h.latest(10.0) is None
        h.add(4.0, 8.1, 1.5)
        assert h.latest(10.0) == ((8.1, 1.5), 6.0)

    def test_battery_view(self, dashboard, monkeypatch):
        h = dashboard.History()
        h.add(100.0, 7.9, 2.0)
        monkeypatch.setattr(dashboard, '_battery', h)
        assert dashboard.battery_view(102.0) == {
            'volts': 7.9,
            'amps': 2.0,
            'age': 2.0,
            'stale': False,
            'estimate': None,
        }
        assert dashboard.battery_view(110.0)['stale']

    def test_system_sample_is_temperature_and_memory_in_use(self, dashboard, monkeypatch):
        h = dashboard.History()
        monkeypatch.setattr(dashboard, '_system', h)
        monkeypatch.setattr(dashboard, '_read_soc_temp', lambda: 61.26)
        monkeypatch.setattr(dashboard, '_read_memory', lambda: {'available': 2000, 'total': 8000})
        dashboard.sample_system(5.0)
        assert h.latest(5.0) == ((61.3, 75.0), 0.0)

    def test_window_is_two_hours(self, dashboard):
        assert dashboard.BATTERY_WINDOW_SEC == 7200

    def test_page_charts_both_series(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "fetch('api/history')" in html and "fetch('api/overview')" in html
        for chart in ('ov-volts', 'ov-amps', 'ov-temp', 'ov-mem', 'ov-imu', 'ov-speed'):
            assert f'id="{chart}"' in html
        assert 'Pack' not in html and 'pack' not in html


class FakeGraphNode:
    def __init__(self):
        self.made, self.destroyed = [], []

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)


class TestOnDemand:
    def test_rate_subscriptions_detach_and_counts_reset(self, sampler):
        s, _clock = sampler
        node = FakeGraphNode()
        s._subs = {'/scan': 'sub-scan', '/motor': 'sub-motor'}
        s.destroy_subscription = node.destroy_subscription
        s.attached_at = 1.0
        s._stamps['/scan'].extend([1.0, 1.1])
        s.detach_subscriptions()
        assert sorted(node.destroyed) == ['sub-motor', 'sub-scan']
        assert s._subs == {} and s.attached_at is None and not s._stamps['/scan']

    def test_warming_until_the_window_fills(self, sampler):
        s, clock = sampler
        s.attached_at = clock.t
        assert s.warming()
        clock.t += s._window + 0.1
        assert not s.warming()

    def test_view_tracking(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_view', dashboard.webui.IdleGate(dashboard.VIEW_IDLE_SEC))
        dashboard._wake.clear()
        assert dashboard.note_view() is True and dashboard._wake.is_set()
        assert dashboard.viewing()
        assert dashboard.note_view() is False


class TestOverrideSession:
    def test_off_publishes_zero(self, dashboard):
        assert dashboard.OverrideSession().session(10.0) == 0

    def test_start_publishes_a_nonzero_number(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        assert o.session(10.5) != 0

    def test_each_start_is_a_new_number(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        first = o.number
        o.start(11.0)
        assert o.number != first

    def test_lapses_without_keepalive(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        o.mux_active(True, 10.2)
        o.keep(11.5)
        assert o.session(13.4) != 0
        assert o.session(13.6) == 0
        assert 'stopped responding' in o.ended

    def test_keepalive_does_not_restart(self, dashboard):
        o = dashboard.OverrideSession()
        o.keep(10.0)
        assert o.session(10.0) == 0

    def test_mux_cancel_ends_it_for_good(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        o.mux_active(False, 10.1)
        assert o.session(10.1) != 0
        o.mux_active(True, 10.3)
        o.mux_active(False, 10.8)
        o.keep(10.9)
        assert o.session(10.9) == 0
        assert o.ended == 'Ended by the controller.'

    def test_unconfirmed_ends_when_teleop_is_down(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        o.keep(12.0)
        o.keep(13.5)
        assert o.session(13.5) == 0
        assert o.ended == 'Teleop is not running.'

    def test_view(self, dashboard):
        o = dashboard.OverrideSession()
        o.start(10.0)
        assert o.view(10.0) == {'on': True, 'confirmed': False, 'ended': ''}
        o.mux_active(True, 10.1)
        assert o.view(10.1)['confirmed']
        o.stop()
        assert o.view(10.2) == {'on': False, 'confirmed': False, 'ended': ''}


class TestOverrideEndpoint:
    @pytest.fixture
    def post(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_override', dashboard.OverrideSession())
        server = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        def send(action, headers=None):
            conn = http.client.HTTPConnection('127.0.0.1', server.server_address[1], timeout=5)
            conn.request(
                'POST', '/api/override', body=json.dumps({'action': action}), headers=headers or {}
            )
            resp = conn.getresponse()
            send.cors = resp.getheader('Access-Control-Allow-Origin')
            return resp.status, json.loads(resp.read())

        yield send
        server.shutdown()
        server.server_close()

    def test_start_keep_stop(self, post):
        assert post('start')[1]['on'] is True
        assert post('keep')[1]['on'] is True
        assert post('stop')[1]['on'] is False
        assert post('keep')[1]['on'] is False

    def test_lab_page_can_read_the_reply(self, post):
        post('keep', {'Origin': 'http://127.0.0.1:8081'})
        assert post.cors == 'http://127.0.0.1:8081'

    def test_other_origins_get_no_cors_header(self, post):
        post('keep', {'Origin': 'http://127.0.0.1:8085'})
        assert post.cors is None

    def test_unknown_action_is_rejected(self, post):
        assert post('go')[0] == 400

    def test_page_has_the_toggle_and_warning(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="override"' in html and 'ui/override.js?v=' in html
        assert "confirm('Turn on safety override?')" in html
        assert "$('msg').textContent = 'Safety override off.';" in html
        assert 'RcnOverride.onChange' in html


class TestCrossSitePosts:
    HOST = 'car.local:8080'

    @pytest.fixture(autouse=True)
    def names(self, dashboard, monkeypatch):
        names = frozenset({'localhost', 'car', 'car.local'})
        monkeypatch.setattr(dashboard.webui, 'car_names', lambda: names)

    POSTS = (
        ('/api/override', {'action': 'start'}),
        ('/api/open', {'app': 'webteleop'}),
        ('/api/feature', {'feature': 'camera', 'on': False}),
        ('/api/clear-app', {'app': 'webteleop'}),
        ('/api/clear-apps', {}),
        ('/api/clear-log', {}),
        ('/api/shutdown', {}),
        ('/api/battery/cancel', {}),
        ('/api/connections', {'action': 'names', 'names': {}}),
        ('/api/connections/ping', {}),
    )
    ELSEWHERE = (
        'http://elsewhere.test',
        'http://elsewhere.test:8080',
        'http://elsewhere.test:8084',
        'http://car.local.elsewhere.test:8084',
        'https://car.local:8084',
        'http://car.local',
        'http://car.local:8085',
        'http://car.local:8888',
        'http://car.local:8089',
        'null',
    )
    DRIVING = tuple(f'http://car.local:{p}' for p in (8081, 8082, 8083, 8084, 8090))

    @pytest.fixture
    def post(self, dashboard, monkeypatch):
        acted = []

        def stub(name, result=(True, '')):
            return lambda *a, **k: (acted.append(name), result)[1]

        class Session:
            number = 1

            def __getattr__(self, name):
                return stub(name, {'on': False})

        class Sampler:
            def cancel_shutdown(self):
                acted.append('cancel')

        monkeypatch.setattr(dashboard, '_override', Session())
        monkeypatch.setattr(dashboard, '_sampler', Sampler())
        for name in (
            'open_app',
            'change_feature',
            'clear_app',
            'clear_apps',
            'clear_watchdog_log',
        ):
            monkeypatch.setattr(dashboard, name, stub(name))
        monkeypatch.setattr(dashboard, 'turn_off', stub('turn_off'))
        monkeypatch.setattr(dashboard, '_refresh_apps', lambda: None)
        monkeypatch.setattr(dashboard.netconfig, 'ping_test', stub('ping', {}))
        monkeypatch.setattr(dashboard.DashboardHandler, '_device_names', stub('names'))
        srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        def send(path, body, origin, host=self.HOST):
            acted.clear()
            conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
            # text/plain: a browser sends it to another site without asking first.
            headers = {'Host': host, 'Content-Type': 'text/plain'}
            if origin:
                headers['Origin'] = origin
            conn.request('POST', path, json.dumps(body), headers)
            res = conn.getresponse()
            res.read()
            conn.close()
            return res.status, list(acted)

        yield send
        srv.shutdown()
        srv.server_close()

    def test_the_list_covers_every_post(self, dashboard):
        text = Path(dashboard.__file__).read_text().split('def do_POST')[1].split('\n    def ')[0]
        assert set(re.findall(r"'(/api/[a-z/-]+)'", text)) == {path for path, _ in self.POSTS}

    @pytest.mark.parametrize('path, body', POSTS, ids=[p for p, _ in POSTS])
    def test_another_site_host_or_port_is_refused_and_nothing_acts(self, post, path, body):
        for origin in self.ELSEWHERE:
            assert post(path, body, origin) == (403, []), origin

    @pytest.mark.parametrize('path, body', POSTS[1:], ids=[p for p, _ in POSTS[1:]])
    def test_the_driving_pages_may_call_nothing_but_the_override(self, post, path, body):
        for origin in self.DRIVING:
            assert post(path, body, origin) == (403, []), origin

    def test_the_driving_pages_may_call_the_override(self, post):
        for origin in self.DRIVING:
            status, acted = post('/api/override', {'action': 'start'}, origin)
            assert status == 200 and 'start' in acted, origin
            other = post('/api/override', {'action': 'start'}, origin, 'other.local:8080')
            assert other == (421, []), origin  # not the car's own address

    @pytest.mark.parametrize(
        'origin, host',
        [
            ('http://car.local:8080', 'car.local:8080'),  # the page on its port
            ('http://car.local', 'car.local'),  # through port 80
            (None, 'localhost:8080'),  # a command on the car
        ],
    )
    def test_this_page_and_commands_still_work(self, post, origin, host):
        for path, body in self.POSTS[:5]:
            status, acted = post(path, body, origin, host)
            assert status == 200 and acted, path


def test_camera_routes(dashboard, monkeypatch):
    class Feed:
        def __init__(self):
            self.touched, self.frame = [], b'jpeg'

        def touch_camera(self, name):
            self.touched.append(name)

        def jpeg(self, name):
            return self.frame

        def panel_jpeg(self):
            return self.frame

    feed = Feed()
    monkeypatch.setattr(dashboard, '_overview', feed)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def get(path):
        conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
        conn.request('GET', path)
        res = conn.getresponse()
        out = res.status, res.read()
        conn.close()
        return out

    try:
        assert get('/api/camera.jpg?t=1') == (200, b'jpeg') and feed.touched == ['color']
        assert get('/api/overview/depth.jpg')[0] == 200 and feed.touched == ['color', 'depth']
        feed.frame = None
        assert get('/api/camera.jpg')[0] == 404
    finally:
        srv.shutdown()
        srv.server_close()


class TestOverrideOrigin:
    @pytest.mark.parametrize(
        'origin, host, allowed',
        [
            ('http://car.local:8081', 'car.local:8080', True),
            ('http://car.local:8083', 'car.local:8080', True),
            ('http://car.local:8084', 'car.local:8080', True),
            ('http://car.local:8090', 'car.local:8080', True),
            ('http://car.local:8085', 'car.local:8080', False),
            ('http://car.local:8888', 'car.local:8080', False),
            ('http://other:8084', 'car.local:8080', False),
            ('http://other:8081', 'car.local:8080', False),
            ('https://car.local:8081', 'car.local:8080', False),
            (None, 'car.local:8080', False),
        ],
    )
    def test_only_pages_that_drive_the_car_on_this_host(self, dashboard, origin, host, allowed):
        assert (dashboard.override_origin(origin, host) is not None) is allowed


TELEOP, AUTONOMY = 'racecar-teleop.service', 'racecar-autonomy.service'


class TestFeatures:
    def test_tiles(self, dashboard):
        assert [f['id'] for f in dashboard.FEATURES] == ['camera', 'detections', 'autonomy']
        needs = {a['id']: a['needs'] for a in dashboard.APPS if a['needs']}
        assert needs == {
            'camlabel': 'camera',
            'linefollow': 'camera',
            'markerfollow': 'camera',
            'carfollow': 'detections',
        }

    def test_states(self, dashboard):
        wanted = {'camera': True, 'detections': False}
        items = dashboard.feature_list(
            {TELEOP: 'active', AUTONOMY: 'inactive'}, wanted, wanted, False, {}
        )
        assert [i['state'] for i in items] == ['active', 'inactive', 'inactive']

    def test_pending_restart_shows_starting(self, dashboard):
        items = dashboard.feature_list(
            {TELEOP: 'active'},
            {'camera': True, 'detections': True},
            {'camera': True, 'detections': False},
            False,
            {},
        )
        assert items[1]['state'] == 'activating'
        items = dashboard.feature_list(
            {TELEOP: 'active'}, dashboard.features.DEFAULTS, dashboard.features.DEFAULTS, True, {}
        )
        assert items[0]['state'] == items[1]['state'] == 'activating'

    def test_teleop_down_reads_off(self, dashboard):
        items = dashboard.feature_list(
            {TELEOP: 'inactive'},
            dashboard.features.DEFAULTS,
            dashboard.features.DEFAULTS,
            False,
            {},
        )
        assert items[0]['state'] == 'inactive'

    def test_last_run(self, dashboard, tmp_path):
        path = tmp_path / 'autonomy.conf'
        assert dashboard.last_run(path) == {}
        path.write_text('AUTONOMY_MODE=localization\nAUTONOMY_MAP=hall\n')
        assert dashboard.last_run(path) == {'mode': 'localization', 'map': 'hall'}
        path.write_text('AUTONOMY_MODE=off\nAUTONOMY_MAP=hall\n')
        assert dashboard.last_run(path) == {}

    def test_last_run_follows_the_mode_file_override(self, dashboard, tmp_path, monkeypatch):
        path = tmp_path / 'other.conf'
        path.write_text('AUTONOMY_MODE=mapping\nAUTONOMY_MAP=hall\n')
        monkeypatch.setenv('RACECAR_AUTONOMY_CONF', str(path))
        assert dashboard.last_run() == {'mode': 'mapping', 'map': 'hall'}


class _ToolRun(FakeRun):
    """FakeRun that also answers `racecar map` calls."""

    def __init__(self, states, codes=None):
        super().__init__(states)
        self.codes = codes or {}
        self.tool = []

    def __call__(self, argv, **kw):
        if argv[:2] == list(self.__dashboard.MAP_TOOL):
            action = argv[2]
            self.tool.append(action)
            if action == 'stop':
                self.states[AUTONOMY] = 'inactive'
            if action == 'resume':
                self.states[AUTONOMY] = 'active'
            code = self.codes.get(action, 0)
            return completed(stdout=f'{action} done\n', stderr='', returncode=code)
        return super().__call__(argv, **kw)


class TestApplyFeatures:
    @pytest.fixture
    def tool(self, dashboard, monkeypatch, tmp_path):
        _ToolRun._ToolRun__dashboard = dashboard
        monkeypatch.setattr(dashboard.features, 'state_file', lambda: tmp_path / 'f.conf')
        monkeypatch.setattr(dashboard.features, 'boot_id', lambda: 'b')
        return _ToolRun

    def test_restarts_teleop_and_writes_the_choice(self, dashboard, tool):
        run = tool({TELEOP: 'active'})
        message = dashboard.apply_features({'camera': False, 'detections': False}, run)
        assert ['systemctl', '--no-ask-password', 'restart', TELEOP] in run.calls
        assert run.tool == [] and message == ''
        assert dashboard.features.read() == {'camera': False, 'detections': False}

    def test_autonomy_is_stopped_first_and_resumed(self, dashboard, tool):
        run = tool({TELEOP: 'active', AUTONOMY: 'active'})
        message = dashboard.apply_features(
            {'camera': True, 'detections': True}, run, sleep=lambda s: None
        )
        restart = run.calls.index(['systemctl', '--no-ask-password', 'restart', TELEOP])
        assert run.tool == ['stop', 'resume'] and restart > 0
        assert message == ''

    def test_a_failed_stop_leaves_teleop_alone(self, dashboard, tool):
        run = tool({TELEOP: 'active', AUTONOMY: 'active'}, codes={'stop': 1})
        message = dashboard.apply_features(dashboard.features.DEFAULTS, run)
        assert message == 'Could not stop autonomy.'
        assert not [c for c in run.calls if 'restart' in c]

    def test_autonomy_actions(self, dashboard, tool):
        run = tool({AUTONOMY: 'active'})
        assert dashboard.autonomy_action('save-stop', run) == ''
        assert run.tool == ['save', 'stop']
        run = tool({AUTONOMY: 'active'}, codes={'save': 1})
        assert dashboard.autonomy_action('save-stop', run) == 'Could not stop autonomy.'
        assert run.tool == ['save']
        assert dashboard.autonomy_action('resume', tool({})) == ''
        assert dashboard.autonomy_action('resume', tool({}, codes={'resume': 1})) == (
            'Could not resume autonomy.'
        )
        with pytest.raises(ValueError):
            dashboard.autonomy_action('rm', run)


class TestFeatureEndpoint:
    def test_rejects_unknown_and_busy(self, dashboard, monkeypatch):
        job = dashboard.FeatureJob()
        monkeypatch.setattr(dashboard, '_features_job', job)
        assert dashboard.change_feature('lidar', False) == (False, 'Reload the page.')
        assert dashboard.change_feature('autonomy', True, 'go') == (False, 'Reload the page.')
        assert job.start(lambda: 'x' if __import__('time').sleep(0.3) is None else '', 'x')
        assert dashboard.change_feature('autonomy', True, 'resume') == (
            False,
            'Another change is running.',
        )

    def test_page_has_features(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="features"' in html and 'id="autosheet"' in html
        # An app that needs a feature turns it on from its tile, detections with the camera.
        assert "'detections and the camera'" in html and 'setFeature({ feature: turnOn' in html
        assert 'The car stops for about 15 seconds.' not in html


class TestDrivingAppsAndAutonomy:
    @pytest.fixture
    def tool(self, dashboard):
        _ToolRun._ToolRun__dashboard = dashboard
        return _ToolRun

    def test_opening_a_driving_app_saves_and_stops_mapping(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'mapping', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'})
        ok, _ = dashboard.open_app('webteleop', run)
        assert ok and run.tool == ['save', 'stop']
        assert run.states['racecar-webteleop'] == 'active'

    def test_opening_a_driving_app_stops_localization(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'localization', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'})
        assert dashboard.open_app('linefollow', run)[0] and run.tool == ['stop']

    def test_a_failed_save_keeps_mapping_and_the_app_closed(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'mapping', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'}, codes={'save': 1})
        ok, message = dashboard.open_app('wallfollow', run)
        assert not ok and message == 'Could not stop autonomy.'
        assert run.states.get('racecar-wallfollow', 'inactive') == 'inactive'

    def test_camera_label_leaves_autonomy_running(self, dashboard, tool):
        run = tool({AUTONOMY: 'active'})
        assert dashboard.open_app('camlabel', run)[0] and run.tool == []

    def test_planner_drives_through_autonomy(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'localization', 'map': 'hall'})
        run = tool({AUTONOMY: 'active', 'racecar-webteleop': 'active'})
        assert dashboard.open_app('planner', run)[0] and run.tool == []
        assert run.states['racecar-planner'] == 'active'
        assert run.states['racecar-webteleop'] == 'inactive'
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "app.exclusive && app.group !== 'autonomy'" in html

    def test_page_asks_before_stopping_autonomy(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert '`Save ${last.map}, stop mapping, and open ${app.name}?`' in html
        assert 'continue mapping ${last.map}?' in html and 'will close.' not in html


GUARD_VALUES = {
    'level': 'countdown',
    'trigger': 'estimate',
    'valid': 'true',
    'volts': '7.12',
    'soc': '3',
    'power_w': '17.4',
    'minutes_left': '2',
    'shutdown_in': '42',
    'cancel_used': 'false',
}


class TestBatteryEstimate:
    def test_view(self, dashboard):
        view = dashboard.estimate_view(GUARD_VALUES, 0.5)
        assert view == {
            'level': 'countdown',
            'trigger': 'estimate',
            'minutes_left': 2.0,
            'power_w': 17.4,
            'soc': 3.0,
            'shutdown_in': 42.0,
            'can_cancel': True,
        }

    def test_stale_or_missing(self, dashboard):
        assert dashboard.estimate_view(GUARD_VALUES, 6.0) is None
        assert dashboard.estimate_view(None, None) is None

    def test_empty_values_are_none(self, dashboard):
        view = dashboard.estimate_view({'level': 'ok', 'minutes_left': ''}, 0.5)
        assert view['minutes_left'] is None and view['level'] == 'ok'

    @pytest.mark.parametrize(
        'changes',
        [{'trigger': 'floor'}, {'cancel_used': 'true'}, {'level': 'warn'}],
    )
    def test_cancel_only_for_an_estimate_countdown_once(self, dashboard, changes):
        assert not dashboard.estimate_view({**GUARD_VALUES, **changes}, 0.5)['can_cancel']


class TestOrigins:
    @pytest.mark.parametrize(
        'origin, host, allowed',
        [
            (None, 'car.local:8080', True),
            ('http://car.local:8080', 'car.local:8080', True),
            ('http://car.local:8081', 'car.local:8080', False),
            ('http://evil.example:8080', 'car.local:8080', False),
        ],
    )
    def test_page_origin(self, dashboard, origin, host, allowed):
        assert dashboard.page_origin(origin, host) is allowed

    @pytest.mark.parametrize(
        'origin, allowed',
        [
            ('http://car.local:8084', True),
            ('http://car.local:8085', True),
            ('http://car.local:8089', True),
            ('http://car.local:8099', False),
            ('http://other:8084', False),
        ],
    )
    def test_lab_origin(self, dashboard, origin, allowed):
        assert (dashboard.lab_origin(origin, 'car.local:8080') is not None) is allowed


class TestTurnOff:
    def test_terminals_first_then_the_sequence(self, dashboard, monkeypatch):
        order = []

        class FakeAnnouncer:
            def __init__(self, run):
                pass

            def deliver(self, msg):
                order.append(('message', msg.text))

        monkeypatch.setattr(dashboard, 'Announcer', FakeAnnouncer)
        monkeypatch.setattr(
            dashboard, 'shutdown_sequence', lambda run, report: order.append(('sequence',)) or []
        )
        dashboard.turn_off()
        assert order == [
            ('message', 'Turning the car off now. Turn off the power switch.'),
            ('sequence',),
        ]


class TestBatteryEndpoints:
    @pytest.fixture
    def server(self, dashboard, monkeypatch):
        calls = []
        monkeypatch.setattr(dashboard, 'turn_off', lambda: calls.append('turn_off'))
        monkeypatch.setattr(
            dashboard,
            '_sampler',
            SimpleNamespace(
                cancel_shutdown=lambda: calls.append('cancel'),
                estimate=lambda: (GUARD_VALUES, 0.5),
            ),
        )
        srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        def request(method, path, headers=None):
            conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
            conn.request(
                method, path, body=b'{}' if method == 'POST' else None, headers=headers or {}
            )
            resp = conn.getresponse()
            request.cors = resp.getheader('Access-Control-Allow-Origin')
            return resp.status, json.loads(resp.read())

        request.calls = calls
        yield request
        srv.shutdown()
        srv.server_close()

    def test_shutdown(self, server):
        status, body = server('POST', '/api/shutdown')
        assert status == 200
        assert body['message'] == 'Turning the car off now. Turn off the power switch.'
        time.sleep(0.2)
        assert server.calls == ['turn_off']

    def test_shutdown_refuses_another_site(self, server):
        status, _ = server('POST', '/api/shutdown', {'Origin': 'http://evil.example'})
        assert status == 403
        time.sleep(0.2)
        assert server.calls == []

    def test_cancel(self, server):
        assert server('POST', '/api/battery/cancel')[0] == 200
        assert server.calls == ['cancel']

    def test_battery_for_a_lab_page(self, server, dashboard, monkeypatch):
        h = dashboard.History()
        h.add(time.time(), 7.12, 2.4)
        monkeypatch.setattr(dashboard, '_battery', h)
        status, body = server('GET', '/api/battery', {'Origin': 'http://127.0.0.1:8084'})
        assert status == 200 and server.cors == 'http://127.0.0.1:8084'
        assert body['battery']['estimate']['shutdown_in'] == 42.0

    def test_features_for_the_car_follow_switch(self, server, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, 'features_view', lambda: {'items': [], 'job': {}})
        assert server('GET', '/api/features') == (200, {'items': [], 'job': {}})

    def test_stall_for_a_lab_page(self, server, dashboard, monkeypatch):
        class Sampler:
            def stall(self):
                return {'values': {'supported': '1', 'state': '2', 'seconds_left': '2.0'}}, 0.5

        monkeypatch.setattr(dashboard, '_sampler', Sampler())
        status, body = server('GET', '/api/stall', {'Origin': 'http://127.0.0.1:8084'})
        assert status == 200 and server.cors == 'http://127.0.0.1:8084'
        assert body['stall'] == {'state': 'cooldown', 'seconds_left': 1.5}

    def test_driver_nobody(self, dashboard, server):
        status, body = server('GET', '/api/driver', {'Origin': 'http://127.0.0.1:8084'})
        assert status == 200 and body == {'driver': None}
        assert server.cors == 'http://127.0.0.1:8084'


class TestDriver:
    def test_pill_in_the_header(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        where = [html.index(f'id="{name}"') for name in ('host', 'driver', 'clock', 'net-pill')]
        assert where == sorted(where)
        assert 'ui/driving.js?v=' in html

    def test_pill_names_only_who_moves_the_car(self, dashboard):
        text = (dashboard.webui.WEB_DIR / 'driving.js').read_text()
        assert "const moves = driver ? driver.moves : '';" in text
        assert 'pill.hidden = !moves;' in text


class TestBatteryPage:
    def test_shut_down_tile_next_to_the_override(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert html.index('id="override"') < html.index('id="poweroff"')
        assert html.index('id="poweroff"') < html.index('id="apps-tools"')
        assert html.index('id="apps-tools"') < html.index('id="apps-dashboards"')
        assert html.index('id="apps-dashboards"') < html.index('id="apps-autonomy"')
        assert '<span class="name">Shut Down</span>' in html and 'Turn Off' not in html
        assert "confirm('Shut down the car?')" in html
        assert 'api/shutdown' in html

    def test_header_pills_and_cancel_on_the_shared_banner(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        for element in ('batt-time', 'batt-power'):
            assert f'id="{element}"' in html
        assert 'api/battery/cancel' in html
        assert 'RcnBattery.onCancel' in html and 'RcnBattery.update(e)' in html
        # The shared scripts draw the banners; this page keeps no copy.
        for element in ('battery-banner', 'override-banner', 'battery-cancel'):
            assert f'id="{element}"' not in html

    def test_time_pill_switches_views(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "const PILL_VIEWS = ['percent', 'time', 'clock'];" in html
        assert 'until ${at.toLocaleTimeString' in html
        assert "store.set('rcn-battery-view', pillView)" in html
        assert 'RcnBattery.final()' in html
        shared = (dashboard.webui.WEB_DIR / 'battery.js').read_text()
        assert f"'{dashboard.FINAL_MESSAGE}'" in shared


NMCLI_DEVICES = """wlan1:wifi:connected:racecar-neo-ap
wlan0:wifi:connected:Duck
lo:loopback:connected (externally):lo
p2p-dev-wlan0:wifi-p2p:disconnected:
eth0:ethernet:unavailable:
"""
IP_ADDR = """1: lo    inet 127.0.0.1/8 scope host lo
3: wlan0    inet 10.0.0.198/24 brd 10.0.0.255 scope global dynamic wlan0
4: wlan1    inet 10.42.0.1/24 brd 10.42.0.255 scope global wlan1
"""


def _fake_network(argv, **kwargs):
    if argv[:2] == ['ip', '-4']:
        out = IP_ADDR
    elif argv[-2:] == ['show', 'racecar-neo-ap']:
        out = 'ap\nracecar-neo-0\n'
    elif argv[-2:] == ['show', 'Duck']:
        out = 'infrastructure\nDuck\n'
    else:
        out = NMCLI_DEVICES
    return completed(returncode=0, stdout=out)


class TestNetwork:
    def test_rows(self, dashboard):
        assert dashboard.network_view(_fake_network) == [
            {
                'device': 'wlan1',
                'kind': 'Access point',
                'state': 'connected',
                'network': 'racecar-neo-0',
                'address': '10.42.0.1/24',
            },
            {
                'device': 'wlan0',
                'kind': 'WiFi',
                'state': 'connected',
                'network': 'Duck',
                'address': '10.0.0.198/24',
            },
            {
                'device': 'eth0',
                'kind': 'Ethernet',
                'state': 'unavailable',
                'network': '',
                'address': '',
            },
        ]

    def test_no_networkmanager(self, dashboard):
        def run(argv, **kwargs):
            raise OSError('no nmcli')

        assert dashboard.network_view(run) == []

    def test_clock(self, dashboard):
        clock = dashboard.clock_view(1000.0)
        assert clock['epoch'] == 1000.0
        assert clock['utc_offset'] == time.localtime(1000.0).tm_gmtoff
        assert clock['zone'] == time.localtime(1000.0).tm_zone

    def test_page_has_the_clock_and_network_pill(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        for element in ('clock', 'net-pill', 'net-menu', 'net-table'):
            assert f'id="{element}"' in html
        assert "['Sun', 'Mon', 'Tue', 'Wed', 'Thu', 'Fri', 'Sat']" in html
        assert "'PM'} ${carClock.zone}`" in html


class TestLink:
    def _report(self, **kw):
        return {'rate_hz': 200.0, 'level': 0.0, **kw}

    def test_clean(self, dashboard):
        v = dashboard.link_view(self._report(), 1.0, None)
        assert (v['status'], v['detail']) == ('healthy', '200 Hz. No lost frames')

    def test_recent_problem_holds_yellow(self, dashboard):
        v = dashboard.link_view(self._report(dropped_frames=3, reconnects=1), 1.0, 20.0)
        assert v['status'] == 'stale'
        assert v['detail'] == '200 Hz. Since teleop started: 3 lost frames, 1 reconnect'

    def test_old_problem_clears(self, dashboard):
        v = dashboard.link_view(self._report(dropped_frames=3), 1.0, 90.0)
        assert v['status'] == 'healthy'

    def test_stale_or_missing_report_is_red(self, dashboard):
        assert dashboard.link_view(None, None, None)['status'] == 'dead'
        assert dashboard.link_view(self._report(), 10.0, None)['status'] == 'dead'
        down = dashboard.link_view(self._report(level=2.0, rate_hz=0.0), 1.0, 0.5)
        assert down['status'] == 'dead'

    def test_pit_rate_comes_from_the_link_report(self, dashboard):
        assert '/imu/lsm9ds1' not in dashboard.RATE_TOPICS


class TestFirmware:
    def _report(self, **values):
        base = {
            'state': 'known',
            'fw.version': '0.9.1',
            'fw.label': 'v0.9.1.10-pcb',
            'fw.git': '574e229',
            'fw.git_dirty': '0',
            'fw.speed_control': 'closed_loop',
        }
        return {'level': 0, 'message': '', 'values': {**base, **values}}

    def test_release_build(self, dashboard):
        v = dashboard.firmware_view(self._report(), 1.0)
        assert (v['status'], v['detail']) == ('healthy', '0.9.1 (v0.9.1.10-pcb, 574e229)')

    def test_raw_pwm_build_is_yellow(self, dashboard):
        v = dashboard.firmware_view(self._report(**{'fw.speed_control': 'raw_pwm'}), 1.0)
        assert v['status'] == 'stale' and v['detail'].endswith('Test build. Not for driving')

    def test_voltage_dips_are_listed(self, dashboard):
        v = dashboard.firmware_view(
            self._report(**{'power.dip_count': '2', 'power.min_mv': '6950'}), 1.0
        )
        assert v['status'] == 'healthy'
        assert v['detail'] == '0.9.1 (v0.9.1.10-pcb, 574e229). 2 voltage dips, lowest 6.95 V'
        quiet = dashboard.firmware_view(
            self._report(**{'power.dip_count': '0', 'power.min_mv': '-1'}), 1.0
        )
        assert 'dip' not in quiet['detail']

    def test_uncommitted_build_is_yellow(self, dashboard):
        v = dashboard.firmware_view(self._report(**{'fw.git_dirty': '1'}), 1.0)
        assert v['status'] == 'stale' and v['detail'].endswith('Development build')

    def test_no_reply_is_yellow(self, dashboard):
        v = dashboard.firmware_view(
            {'level': 1, 'message': '', 'values': {'state': 'unknown'}}, 1.0
        )
        assert v['status'] == 'stale' and '0.9.0' in v['detail']

    def test_reading_or_missing_is_off(self, dashboard):
        pending = {'level': 0, 'message': '', 'values': {'state': 'pending'}}
        assert dashboard.firmware_view(pending, 1.0)['status'] == 'unsupervised'
        assert dashboard.firmware_view(None, None)['status'] == 'unsupervised'
        assert dashboard.firmware_view(self._report(), 10.0)['status'] == 'unsupervised'

    @pytest.mark.parametrize(
        'supported, state, status',
        [
            ('1', '0', 'healthy'),
            ('1', '1', 'stale'),
            ('1', '2', 'stale'),
            ('1', '3', 'dead'),
            ('0', '0', 'unsupervised'),
            ('', '0', 'unsupervised'),
        ],
    )
    def test_stall_chip(self, dashboard, supported, state, status):
        report = {
            'level': 0,
            'message': 'Normal',
            'values': {'supported': supported, 'state': state},
        }
        assert dashboard.stall_view(report, 1.0)['status'] == status
        assert dashboard.stall_view(None, None)['status'] == 'unsupervised'
        assert dashboard.stall_view(report, 10.0)['detail'] == 'No reading'

    @pytest.mark.parametrize(
        'state, left, age, want',
        [
            ('0', '0.0', 0.5, {'state': None, 'seconds_left': None}),
            ('1', '0.0', 0.5, {'state': 'tripped', 'seconds_left': None}),
            ('2', '2.0', 0.5, {'state': 'cooldown', 'seconds_left': 1.5}),
            ('3', '30.0', 1.0, {'state': 'lockout', 'seconds_left': 29.0}),
            ('3', '0.4', 1.0, {'state': 'lockout', 'seconds_left': 0.0}),
        ],
    )
    def test_stall_banner(self, dashboard, state, left, age, want):
        report = {'values': {'supported': '1', 'state': state, 'seconds_left': left}}
        assert dashboard.stall_banner(report, age) == want

    @pytest.mark.parametrize(
        'report, age',
        [
            (None, None),
            ({'values': {'supported': '1', 'state': '3', 'seconds_left': '9'}}, 10.0),
            ({'values': {'supported': '0', 'state': '3', 'seconds_left': '9'}}, 0.5),
            ({'values': {'supported': '', 'state': '3', 'seconds_left': '9'}}, 0.5),
        ],
    )
    def test_no_stall_banner_without_a_fresh_supported_report(self, dashboard, report, age):
        assert dashboard.stall_banner(report, age)['state'] is None

    def test_stall_chip_on_the_home_page(self, dashboard):
        html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
        assert "['health', 'stall', 'alert', 'Stall', 'actuation']" in html

    def test_footer_versions(self, dashboard):
        about = dashboard.about_view(self._report(), 1.0)
        assert about['driver'] == dashboard.webui.driver_version()
        assert about['firmware'] == '0.9.1' and about['car']
        assert dashboard.about_view(None, None)['firmware'] is None
        pending = {'level': 0, 'message': '', 'values': {'state': 'pending'}}
        assert dashboard.about_view(pending, 1.0)['firmware'] is None

    def test_chip_on_the_home_page(self, dashboard):
        html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
        assert "['health', 'firmware', 'board', 'Firmware', 'compute']" in html
        assert '/imu/lsm9ds1' in dashboard.DISPLAY_RATE_TOPICS
        assert "['health', 'link', 'pulse', 'Link', 'compute']" in dashboard.webui.read_page(
            dashboard._HTML_PATH
        )


class TestBatteryPillsFresh:
    def test_lost_contact_hides_the_pills(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        start = html.index(".catch(() => {\n      setOverall('err', 'No contact');")
        end = start + 300
        catch = html[start:end]
        assert "$('batt-time').hidden = true;" in catch
        assert "$('batt-power').hidden = true;" in catch

    def test_tab_brought_back_updates_at_once(self, dashboard):
        assert "document.addEventListener('visibilitychange'" in dashboard.webui.read_page(
            dashboard._HTML_PATH
        )


class TestSetupGate:
    def _unfinish(self, path):
        (path / 'car.yaml').write_text('name: test\n')

    def test_utilities_closed_until_setup_is_done(self, dashboard, set_up_car):
        self._unfinish(set_up_car)
        view = dashboard.setup_view()
        assert view['complete'] is False and 'Access point' in view['open']
        ok, message = dashboard.open_app('wallfollow', run=FakeRun({}))
        assert not ok and message == dashboard.SETUP_NEEDED

    def test_core_apps_still_open(self, dashboard, set_up_car):
        self._unfinish(set_up_car)
        run = FakeRun(states={'racecar-profile': 'active', 'racecar-terminal': 'inactive'})
        assert dashboard.open_app('profile', run=run)[0]
        assert dashboard.open_app('terminal', run=run) == (False, dashboard.SETUP_NEEDED)

    def test_page_grays_out_locked_tiles(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="setup-note"' in html and "a.group !== 'core'" in html
        assert 'Finish setup to unlock Tools, Dashboards and Autonomy.' in html
        assert "'Finish setup to unlock'" in html and 'racecar setup car' not in html


def test_footer_names_the_car(dashboard):
    assert dashboard.car_label('racecar-neo-0', 'Bill') == 'racecar-neo-0 (Bill)'
    assert dashboard.car_label('racecar-neo-0', '') == 'racecar-neo-0'
    footer = (Path(dashboard.__file__).parent / 'web' / 'footer.js').read_text()
    assert 'class="rcn-car"' in footer and 'about.car' in footer


def test_planned_apps_show_as_placeholders(dashboard):
    html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
    assert "name: 'Files'" in html
    # No placeholder ships for an app that is not built.
    for name in ('Modules', 'Scripter', 'Planner'):
        assert f"name: '{name}'" not in html, name
    assert '.app.planned .glyph { border-style: dashed;' in html
    assert '!apps.some((a) => a.name === p.name)' in html


def test_connections_tile_and_configure_link(dashboard):
    html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
    assert "name: 'Connections', icon: 'wifi', href: 'connections'" in html
    assert "after: 'profile', name: 'Connections'" in html
    assert 'id="net-configure" href="connections"' in html
    assert "{ group: 'core', after: 'profile', name: 'Connections', icon: 'wifi' }," not in html


class FakeJobs:
    def __getattr__(self, name):
        return lambda *a: (name, a)


class TestConnectionJob:
    def job(self, dashboard, action, **body):
        return dashboard.connection_job(action, body, FakeJobs())

    def test_join_checks_before_running(self, dashboard):
        short = self.job(dashboard, 'join', ssid='Home', security='psk', password='short')
        assert short == 'Use 8 to 63 characters.'
        assert self.job(dashboard, 'join', ssid='', security='psk') == 'Reload the page.'
        assert self.job(dashboard, 'join', ssid='x', security='wep') == 'Reload the page.'
        body = {'ssid': 'Home', 'security': 'psk', 'password': 'longenough'}
        run, failure = self.job(dashboard, 'join', **body)
        assert run() == ('join', ('Home', 'psk', 'longenough', ''))
        assert failure == 'Could not join Home.'
        run, _ = self.job(dashboard, 'join', ssid='Duck', security='psk', saved=True)
        assert run()[0] == 'join'

    def test_other_actions(self, dashboard):
        run, failure = self.job(dashboard, 'forget', uuid='u1', ssid='Duck')
        assert run() == ('forget', ('u1',)) and failure == 'Could not forget Duck.'
        assert self.job(dashboard, 'forget') == 'Reload the page.'
        run, failure = self.job(dashboard, 'order', uuids=['a', 'b'])
        assert run() == ('order', (['a', 'b'],)) and failure == 'Could not save the order.'
        assert self.job(dashboard, 'order', uuids='a') == 'Reload the page.'
        run, failure = self.job(dashboard, 'wifi', on=True)
        assert run() == ('wifi_power', (True,)) and failure == 'Could not turn on WiFi.'
        assert self.job(dashboard, 'wifi', on=False)[1] == 'Could not turn off WiFi.'
        assert self.job(dashboard, 'ap-password', password='short') == 'Use 8 to 63 characters.'
        run, failure = self.job(dashboard, 'ap-password', password='newpass123')
        assert run() == ('ap_password', ('newpass123',))
        assert failure == 'Could not change the password.'
        assert self.job(dashboard, 'ap-off') == 'Reload the page.'


def test_connections_page_text(dashboard):
    html = (Path(dashboard.__file__).parent / 'connections.html').read_text()
    assert "'Sign-in needed'" in html
    # Sign in opens the Browser, only while the WiFi row says Sign-in needed.
    assert "state === 'portal'" in html and "RcnRoute.app('browser')" in html
    assert html.count('class="switch rcn-touch"') == 1
    # Confirms ask only the question; graying shows a running change.
    gone_text = (
        '...',
        'It may disconnect',
        'Rejoin with',
        'Not saved',
        "'Off'",
        'No other networks',
    )
    for gone in gone_text:
        assert gone not in html, gone
    for asked in ('`Leave ${view.wifi.network}?`', "'Turn off WiFi?'",
                  '`Disconnect every device from ${view.ap.ssid}?`'):  # fmt: skip
        assert asked in html, asked


def test_device_names_route_and_edit_button(dashboard):
    src = (Path(dashboard.__file__).parent / 'dashboard.py').read_text()
    assert "if action == 'names':" in src and 'netconfig.save_names(names)' in src
    html = (Path(dashboard.__file__).parent / 'connections.html').read_text()
    assert '>Edit devices</button>' in html and 'maxlength="32"' in html
    # Ping test is the last pane.
    assert html.index('<section id="ping">') > html.index('<section id="devices">')


GONE_8080 = (
    '>Loading<', 'Stopping apps...', 'Opening...', 'Safety override starting', 'camera paused',
    'No watchdog events yet', 'Car Stalled', 'Safety switch override', 'Lost contact with the car',
    'Open it again from the apps page', 'Run: racecar', "'Wi-Fi'", 'Turn on/off',
    'The car stops for about', 'will have no camera', 'Do not leave it unattended',
    "'unknown'", 'Low battery: Charge', '>Refresh<',
)  # fmt: skip


@pytest.mark.parametrize(
    'name',
    ['dashboard.html', 'dashboard_launch.html', 'web/battery.js', 'web/stall.js',
     'web/recording.js', 'web/override.js', 'web/lost.js', 'web/footer.js', 'web/api.js'],
)  # fmt: skip
def test_removed_wordings_stay_out(dashboard, name):
    text = (Path(dashboard.__file__).parent / name).read_text()
    for gone in GONE_8080:
        assert gone not in text, (name, gone)


class TestRecordingBanner:
    def test_nothing_records(self, dashboard, tmp_path, monkeypatch):
        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        assert dashboard.recording_banner() is None

    def test_a_racecar_log_recording(self, dashboard, monkeypatch):
        state = {'owner': 'planner', 'name': '20261209_0900_mission_a', 'started': 100.0}
        monkeypatch.setattr(dashboard.racecar_log, 'active_state', lambda: state)
        assert dashboard.recording_banner(now=130.0) == {
            'owner': 'planner',
            'owner_name': 'Planner',
            'name': '20261209_0900_mission_a',
            'elapsed_sec': 30.0,
        }

    def test_a_calibration_run(self, dashboard, tmp_path, monkeypatch):
        from racecar_neo_ros2_driver import record_lease

        monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
        monkeypatch.setattr(dashboard.racecar_log, 'active_state', lambda: None)
        assert record_lease.lease('calibration', '20261209_0900_steer_c0').take()
        assert dashboard.recording_banner() == {
            'owner': 'calibration',
            'owner_name': 'Calibration',
            'name': '20261209_0900_steer_c0',
            'elapsed_sec': None,
        }

    def test_the_page_script_asks_the_home_page(self, dashboard):
        raw = (Path(dashboard.__file__).parent / 'web' / 'recording.js').read_text()
        assert "RcnRoute.app('home', 'api/recording')" in raw
        assert "'Open Data Capture'" in raw and '`Recording${time}`' in raw
