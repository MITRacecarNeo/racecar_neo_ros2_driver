#!/usr/bin/env python3
"""
Car Profile app on port 8088: the car's own page.

The home page shows the 3D model of the car; a click on a part shows its live
readings or a control for it (part_live.py), and its rates, calibration and
place on the car. The sidebar leads to the setup, calibration and checks
pages and the handbook (docs/handbook/, rendered by handbook.py).

The model is not in the driver: it is read from models/car/ under the data
root, so a car without it shows the part list without the 3D view.

ROS subscriptions open while a page polls a part and close IDLE_SEC after the
last poll, so with no page open the app costs no ROS traffic. Firmware and
link details come from the 8080 home page's /api/about.

Run by scripts/racecar-profile.service. The page is scripts/profile.html.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse
import urllib.request

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import car_model  # noqa: E402, I100  sibling scripts, after the path insert
import handbook  # noqa: E402
import part_live  # noqa: E402
import pty_job  # noqa: E402
from racecar_neo_ros2_driver import apps, car_profile, frames  # noqa: E402
from racecar_neo_ros2_driver.check_words import (  # noqa: E402, F401
    check_detail,
    check_row,
    checks_last,
    STEP_NAMES,
)
from racecar_neo_ros2_driver.paths import config_dir  # noqa: E402
import sysinfo  # noqa: E402
import webui  # noqa: E402

PAGE = HERE / 'profile.html'
HANDBOOK_PAGE = HERE / 'profile_handbook.html'
SETUP_PAGE = HERE / 'profile_setup.html'
CALIBRATION_PAGE = HERE / 'profile_calibration.html'
CALIBRATE = HERE / 'calibration' / 'calibrate.py'
CHECKS_PAGE = HERE / 'profile_checks.html'
RACECAR_CHECK = HERE / 'racecar_check.py'
HEALTH = HERE / 'health.py'
# Health steps that need a person moving the car: their own buttons, not in Run all.
GUIDED = ('shake', 'poke')
CAR_SETUP = HERE / 'car_setup.py'
IDLE_SEC = 10.0
RATE_WINDOW_SEC = 2.0
RATE_MIN_SPAN_SEC = 0.5  # a burst just after subscribing is not a rate
ABOUT_TIMEOUT_SEC = 2.0


def port() -> int:
    return apps.port('profile')


@dataclass(frozen=True)
class Part:
    label: str
    deck: str
    what: str
    topics: tuple[str, ...] = ()
    calibration: tuple[str, ...] = ()  # racecar calibrate step keys
    frames: str = ''  # frames.yaml key prefix
    record: tuple[str, ...] = ()  # car.yaml record keys


# Model node -> part. Node names come from the sim's model export.
PARTS: dict[str, Part] = {
    'lidar': Part(
        'Lidar',
        'top',
        'RPLIDAR 2D laser scanner. Measures distances to objects around the car.',
        ('/scan',),
        ('lidar',),
        'laser_',
    ),
    'dot_matrix': Part('Dot matrix', 'top', '8x24 dot matrix display.'),
    'led_strip': Part('LED strip', 'top', 'RGB LED strip around the car.'),
    'realsense_camera': Part(
        'RealSense camera',
        'middle',
        'Intel RealSense D435i camera. Has color, depth, and IMU sensors.',
        ('/camera/color', '/camera/depth', '/imu/realsense'),
        ('realsense', 'camera'),
        'camera_',
    ),
    'imu': Part(
        'IMU',
        'middle',
        'LSM9DS1 9-axis IMU, fused with the D435i IMU. Accelerometer, gyroscope, and '
        'magnetometer.',
        ('/imu/fused', '/imu/lsm9ds1', '/mag'),
        ('imu', 'mag'),
        'imu_',
    ),
    'raspberry_pi': Part(
        'Raspberry Pi 5',
        'middle',
        'The main computer on the car that runs ROS2 and the dashboard.',
    ),
    'teensy_pcb': Part(
        'NEO-PIT PCB',
        'middle',
        'The companion computer (Teensy 4.1) that runs the motors, steering, IMU, and displays.',
        ('/encoder/speed', '/battery/voltage', '/battery/current'),
    ),
    'battery': Part(
        'Battery',
        'middle',
        'Gens Ace 5000 mAh 2S LiPo battery.',
        ('/battery/state',),
        record=('battery',),
    ),
    'power_sensor': Part(
        'Power sensor',
        'middle',
        'INA226. Measures the battery voltage and current.',
        ('/battery/voltage', '/battery/current'),
    ),
    'esc': Part(
        'ESC',
        'bottom',
        'Hobbywing 10BL60 electronic speed controller that drives the motor.',
        ('/motor',),
        record=('esc_model', 'esc_program', 'esc_calibration_date'),
    ),
    'motor': Part(
        'Motor',
        'bottom',
        'LCE019 2845 sensored brushless motor that drives the wheels.',
        ('/encoder/speed',),
        ('odom', 'dynamics'),
        record=('motor', 'pinion', 'spur'),
    ),
    'steering_servo': Part(
        'Steering servo',
        'bottom',
        'Servo that turns the front two wheels.',
        ('/mux_out',),
        ('steering',),
        record=('servo',),
    ),
    'wheels': Part('Wheels', 'bottom', '', ('/odom',), ('odom',)),
}
# Wheel nodes open the wheels part.
ALIASES = {f'wheel_{w}': 'wheels' for w in ('fl', 'fr', 'rl', 'rr')}
STRUCTURES = {
    'bottom_structure': ('Bottom deck', 'bottom'),
    'middle_structure': ('Middle deck', 'middle'),
    'top_structure': ('Top deck', 'top'),
}
# Parts the model does not show.
NOT_IN_MODEL = (
    {
        'id': 'coral',
        'label': 'Coral Edge TPU',
        'what': 'M.2 accelerator that enables advanced state predictions from sensors.',
        'topics': ['/edgetpu/inference'],
    },
    {
        'id': 'encoder',
        'label': 'Wheel encoder',
        'what': 'Counts motor turns and converts them into linear speed.',
        'topics': ['/encoder/speed'],
    },
)


# Parts that read the 8080 battery summary (/api/battery).
POWER_PARTS = ('battery', 'power_sensor')
# Handbook pages left out of the menu; their routes still work.
HIDDEN_PAGES = ('troubleshooting',)


def fetch_about(port_: int | None = None) -> dict[str, Any]:
    return fetch_home('/api/about', port_)


def fetch_home(path: str, port_: int | None = None) -> dict[str, Any]:
    url = f'http://127.0.0.1:{port_ or apps.home_port()}{path}'
    try:
        with urllib.request.urlopen(url, timeout=ABOUT_TIMEOUT_SEC) as r:  # noqa: S310  local page
            return dict(json.loads(r.read()))
    except (OSError, ValueError):
        return {}


def access_point(run: Callable[[list[str]], str] = sysinfo.run_cmd) -> dict[str, str]:
    """SSID and address of the car's access point; never the password."""
    out = run(['nmcli', '-t', '-f', '802-11-wireless.ssid,IP4.ADDRESS', 'connection', 'show',
               'racecar-neo-ap'])  # fmt: skip
    ap = {'ssid': '', 'ip': ''}
    for line in out.splitlines():
        key, _, value = line.partition(':')
        if key == '802-11-wireless.ssid':
            ap['ssid'] = value
        elif key.startswith('IP4.ADDRESS'):
            ap['ip'] = value.split('/')[0]
    return ap


def calibration_rows() -> list[dict[str, Any]]:
    sys.path.insert(0, str(HERE / 'calibration'))
    import calibrate

    rows = []
    for step, (key, state, detail) in zip(
        calibrate.STEPS, calibrate.status_rows(config_dir()), strict=True
    ):
        rows.append({'key': key, 'label': calibration_label(key), 'state': state,
                     'detail': detail,
                     'values': calibrate.step_values(step)})  # fmt: skip
    return rows


def car_view(about: dict[str, Any] | None = None) -> dict[str, Any]:
    info = car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml')
    dynamics = car_profile.read_yaml(car_profile.param_path('dynamics'))
    return {
        'name': info.get('name') or '',
        'nickname': info.get('nickname') or '',
        'id': info.get('id'),
        'hostname': sysinfo.run_cmd(['hostname']).strip(),
        'ap': access_point(),
        'frames': frames.current() or {},
        'dynamics': dynamics,
        'record': info.get('record') or {},
        'calibration': calibration_rows(),
        'about': about if about is not None else fetch_about(),
        'model': car_model.model_path() is not None,
    }


def parse_firmware(text: str) -> dict[str, str]:
    """Return the key=value lines of /pit/firmware."""
    out = {}
    for line in text.splitlines():
        key, sep, value = line.strip().partition('=')
        if sep:
            out[key] = value
    return out


def part_view(
    node: str,
    car: dict[str, Any],
    rates: dict[str, float | None],
    firmware: dict[str, str] | None = None,
) -> dict[str, Any]:
    """Details of one model node, with live rates for its topics."""
    node = ALIASES.get(node, node)
    part = PARTS.get(node)
    if part is None and node in STRUCTURES:
        label, deck = STRUCTURES[node]
        part = Part(
            label, deck, 'Frame and body parts.', frames='footprint_' if deck == 'bottom' else ''
        )
    if part is None:
        extra = next((p for p in NOT_IN_MODEL if p['id'] == node), None)
        if extra is None:
            raise KeyError(node)
        part = Part(extra['label'], '', extra['what'], tuple(extra['topics']))
    view: dict[str, Any] = {
        'id': node,
        'label': part.label,
        'deck': part.deck,
        'what': part.what,
        'topics': [{'topic': t, 'hz': rates.get(t)} for t in part.topics],
        'calibration': [r for r in car['calibration'] if r['key'] in part.calibration],
        'frames': {
            k: v for k, v in car['frames'].items() if part.frames and k.startswith(part.frames)
        },
        'record': {k: car['record'].get(k, '') for k in part.record},
    }
    if node == 'teensy_pcb':
        view['firmware'] = firmware or {}
    if node == 'raspberry_pi':
        view['system'] = system_view()
    if node in POWER_PARTS:
        view['power'] = power_view(fetch_home('/api/battery').get('battery'))
    return view


def power_view(battery: dict[str, Any] | None) -> dict[str, Any]:
    """Voltage, current and power from the 8080 battery summary."""
    if not battery or battery.get('stale') or battery.get('volts') is None:
        return {}
    volts, amps = float(battery['volts']), float(battery.get('amps') or 0.0)
    estimate = battery.get('estimate') or {}
    view = {'Voltage (V)': round(volts, 2), 'Current (A)': round(amps, 2),
            'Power (W)': round(volts * amps, 1)}  # fmt: skip
    if estimate.get('soc') is not None:
        view['Charge (%)'] = estimate['soc']
    if estimate.get('minutes_left') is not None:
        view['Time left (min)'] = estimate['minutes_left']
    return view


def system_view() -> dict[str, Any]:
    current, maximum = sysinfo.read_arm_clock()
    memory = sysinfo.read_memory() or {}
    return {'soc_temp_c': sysinfo.read_soc_temp(), 'arm_mhz': current, 'arm_max_mhz': maximum,
            'memory': memory}  # fmt: skip


# -- live rates --


class Rates:
    """Arrival counts per topic over RATE_WINDOW_SEC, only for topics a page asked for."""

    def __init__(self, now: Callable[[], float] = time.monotonic) -> None:
        self.now = now
        self._lock = threading.Lock()
        self._arrivals: dict[str, deque[float]] = {}

    def add(self, topic: str) -> None:
        t = self.now()
        with self._lock:
            stamps = self._arrivals.setdefault(topic, deque())
            stamps.append(t)
            while stamps[0] < t - RATE_WINDOW_SEC:
                stamps.popleft()

    def hz(self, topic: str) -> float | None:
        """Return the rate over the samples in the window; None without two recent ones."""
        with self._lock:
            cutoff = self.now() - RATE_WINDOW_SEC
            stamps = [s for s in self._arrivals.get(topic, ()) if s >= cutoff]
        if len(stamps) < 2 or stamps[-1] - stamps[0] < RATE_MIN_SPAN_SEC:
            return None
        return (len(stamps) - 1) / (stamps[-1] - stamps[0])

    def clear(self) -> None:
        with self._lock:
            self._arrivals.clear()


class Live:
    """rclpy node that subscribes to the topics of the parts a page is showing."""

    def __init__(self) -> None:
        import rclpy

        self.node = rclpy.create_node('profile_app')
        self.rates = Rates()
        self._lock = threading.Lock()
        self._subs: dict[str, Any] = {}
        self._diag: Any = None
        self._diag_rates: dict[str, float] = {}
        self._fw_sub: Any = None
        self.types: dict[str, str] = {}
        self.firmware: dict[str, str] = {}
        self.gate = webui.IdleGate(IDLE_SEC, lambda: None, self._close)
        threading.Thread(target=self._idle_loop, daemon=True).start()

    def _idle_loop(self) -> None:
        while True:
            time.sleep(1.0)
            with self._lock:
                self.gate.check()

    def watch(self, topics: list[str]) -> dict[str, float | None]:
        """Keep `topics` subscribed while polled; return their rates."""
        with self._lock:
            self.gate.touch()
            wanted = set(topics)
            for topic in list(self._subs):
                if topic not in wanted:
                    self.node.destroy_subscription(self._subs.pop(topic))
            for topic in wanted - set(self._subs):
                if topic in sysinfo.DIAGNOSTIC_RATE_NAMES.values():
                    self._watch_diagnostics()
                    continue
                sub = self._subscribe(topic)
                if sub is not None:
                    self._subs[topic] = sub
        out: dict[str, float | None] = {}
        for topic in topics:
            if topic in self._diag_rates:
                out[topic] = self._diag_rates[topic]
            else:
                out[topic] = self.rates.hz(topic)
        return out

    def watch_firmware(self) -> dict[str, str]:
        """Keep /pit/firmware subscribed while polled; return its last reply."""
        with self._lock:
            self.gate.touch()
            if self._fw_sub is None:
                from racecar_neo_ros2_driver.qos import LATCHED
                from std_msgs.msg import String

                self._fw_sub = self.node.create_subscription(
                    String, '/pit/firmware', self._on_firmware, LATCHED
                )
        return dict(self.firmware)

    def _on_firmware(self, msg: Any) -> None:
        self.firmware = parse_firmware(msg.data)

    def _subscribe(self, topic: str) -> Any:
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        types = dict(self.node.get_topic_names_and_types())
        if topic not in types:
            return None
        self.types[topic] = types[topic][0]
        kind = get_message(types[topic][0])
        return self.node.create_subscription(
            kind, topic, lambda _msg, t=topic: self.rates.add(t), qos_profile_sensor_data
        )

    def _watch_diagnostics(self) -> None:
        # The camera streams cost too much CPU to subscribe to; the camera
        # node reports its own rates on /diagnostics.
        if self._diag is not None:
            return
        from diagnostic_msgs.msg import DiagnosticArray

        self._diag = self.node.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diagnostics, 10
        )

    def _on_diagnostics(self, msg: Any) -> None:
        for status in msg.status:
            topic = sysinfo.DIAGNOSTIC_RATE_NAMES.get(status.name)
            if topic is None:
                continue
            for kv in status.values:
                if kv.key == sysinfo.DIAGNOSTIC_RATE_KEY:
                    try:
                        self._diag_rates[topic] = float(kv.value)
                    except ValueError:
                        pass

    def _close(self) -> None:
        """Drop every subscription; called with the lock held."""
        for sub in self._subs.values():
            self.node.destroy_subscription(sub)
        self._subs.clear()
        if self._diag is not None:
            self.node.destroy_subscription(self._diag)
            self._diag = None
        if self._fw_sub is not None:
            self.node.destroy_subscription(self._fw_sub)
            self._fw_sub = None
        self.firmware = {}
        self._diag_rates.clear()
        self.rates.clear()

    def shutdown(self) -> None:
        with self._lock:
            self._close()
        self.node.destroy_node()


# -- handbook --


def handbook_link(target: str, page: str = 'index') -> str:
    """
    Point a handbook link at its route in this app, relative to the app's address.

    An in-page link (#anchor) names its page too: the page's <base href> is
    the app's address, where a bare #anchor would land on the home page.
    """
    path, _, frag = target.partition('#')
    if not path and frag:
        return f'handbook/{page}#{frag}'
    if path in handbook.LINKED_DOCS:
        path = Path(path).name
    if '://' in target or not path.endswith('.md') or '/' in path:
        return target
    return f'handbook/{path[:-3]}' + (f'#{frag}' if frag else '')


def handbook_menu() -> list[dict[str, str]]:
    """Handbook pages for the menu, index first, hidden pages left out."""
    return [
        {'name': stem, 'title': handbook.render(path.read_text()).title or stem}
        for stem, path in handbook_files().items()
        if stem not in HIDDEN_PAGES
    ]


def handbook_files() -> dict[str, Path]:
    files = {p.stem: p for p in handbook.pages()}
    for doc in handbook.LINKED_DOCS.values():
        if doc.exists():
            files[doc.stem] = doc
    return files


def handbook_view(name: str) -> dict[str, Any] | None:
    files = handbook_files()
    if name not in files:
        return None
    page = handbook.render(
        files[name].read_text(),
        lambda target: handbook_link(target, name),
        lambda src: 'handbook/img/' + Path(src).name,
    )
    return {'name': name, 'title': page.title, 'html': page.html}


# -- server --


# -- setup page --


def load_car_setup() -> Any:
    import car_setup

    return car_setup


# -- page wording --
# The command-line tools keep their own wording; these read the same data for the pages.

FIELD_LABELS = {
    'ESC program settings (program card, items 1 to 12)': 'ESC program (items 1 to 12)',
    'Idle battery current (optional; 8080 Current chip, car on a stand)': (
        'Idle battery current (A, optional)'
    ),
}


def field_label(label: str) -> str:
    """Return a setup question's label as the page shows it: no '(label)' notes."""
    label = FIELD_LABELS.get(label, label)
    return re.sub(r' \((board )?label\)$', '', label)


def calibration_label(key: str) -> str:
    """Return a calibration step's name on the pages, as the check repairs name it."""
    name = STEP_NAMES.get(key, key)
    return name[:1].upper() + name[1:]


def step_detail(key: str, detail: str) -> str:
    """Return a setup step's detail for its tile, short enough for one line."""
    if key == 'identity':
        return re.sub(rf', {load_car_setup().HOSTNAME_BASE}-\d+$', '', detail)
    if key == 'finish' and detail.startswith('/'):
        return Path(detail).name
    return detail


def setup_view() -> dict[str, Any]:
    """Return the Setup page tiles: each step's state, detail, time and questions, by group."""
    cs = load_car_setup()
    car = cs.Car()
    by_key = {step.key: step for step in cs.STEPS}
    groups = []
    found = {step.key: cs.evaluate(car, step) for step in cs.STEPS}
    for title, icon, keys in cs.STEP_GROUPS:
        steps = []
        for key in keys:
            step = by_key[key]
            done, by, detail = found[key]
            waits = [k for k in cs.NEEDS.get(key, ()) if not found[k][0]]
            fields = [{**f, 'label': field_label(f['label'])} for f in cs.step_fields(car, key)]
            steps.append({
                'key': key, 'title': step.title, 'done': done, 'by': by,
                'number': cs.STEP_KEYS.index(key) + 1,
                'after': cs.STEP_KEYS.index(waits[-1]) + 1 if waits and not done else 0,
                'note': cs.step_note(car, key),
                'detail': step_detail(key, detail),
                'time': cs.STEP_TIME.get(key, ''), 'fields': fields,
            })  # fmt: skip
        groups.append({'title': title, 'icon': icon, 'steps': steps})
    return {'groups': groups, 'complete': cs.setup_complete(car.info())}


def setup_argv(step: str, values: dict[str, Any]) -> list[str]:
    """Return the command that runs one step with the popup's answers."""
    cs = load_car_setup()
    if step not in cs.STEP_KEYS:
        raise ValueError(f'no step {step!r}')
    if step == 'calibration' and values.get('stock') != 'y':
        raise ValueError('Calibrate on the Calibration page.')
    argv = [sys.executable, str(CAR_SETUP), step]
    fields = cs.step_fields(cs.Car(), step)
    allowed = {f['key'] for f in fields}
    if any(f['kind'] == 'must' and values.get(f['key']) != 'y' for f in fields):
        raise ValueError('Confirm the erase first.')
    for key, value in values.items():
        if key not in allowed:
            raise ValueError(f'{step} has no field {key!r}')
        text = str(value)
        if '\n' in text or len(text) > 200:
            raise ValueError('Shorten each answer to 200 characters.')
        argv += ['--set', f'{key}={text}']
    return argv


# -- calibration page --


def load_calibrate() -> Any:
    sys.path.insert(0, str(HERE / 'calibration'))
    import calibrate

    return calibrate


def progress_path() -> Path:
    runtime = Path(f'/run/user/{os.getuid()}')
    folder = runtime if runtime.is_dir() else Path('/tmp')  # noqa: S108
    return folder / 'racecar-cal-progress.jsonl'


@dataclass(frozen=True)
class Calibration:
    """What the Calibration page says about one step."""

    group: str
    label: str
    icon: str
    what: str
    space: str = ''


CALIBRATIONS = {
    'imu': Calibration(
        'Sensors', 'LSM9DS1 IMU', 'axes',
        'LSM9DS1 accelerometer bias and scale, and gyroscope bias.',
    ),
    'realsense': Calibration(
        'Sensors', 'D435i IMU', 'axes',
        'RealSense D435i accelerometer bias and scale, and gyroscope bias.',
    ),
    'mag': Calibration(
        'Sensors', 'Magnetometer', 'compass',
        'LSM9DS1 magnetometer bias from the metal and magnets on the car.',
        'Room to turn the car, away from large metal structures',
    ),
    'lidar': Calibration(
        'Sensors', 'Lidar', 'radar',
        'RPLIDAR yaw relative to the direction the car drives.',
        '2 m straight',
    ),
    'camera': Calibration(
        'Sensors', 'Camera Mount', 'camera',
        'RealSense D435i pitch, roll, and height above the floor.',
        '2 m clear ahead, flat floor',
    ),
    'odom': Calibration(
        'Driving', 'Odometry', 'gauge',
        'Speed and yaw rate scales, measured against the lidar.',
        '3 by 3 m, with a wall 3 to 5 m away',
    ),
    'steering': Calibration(
        'Driving', 'Steering', 'steering',
        'Steering servo trim, and the path curvature at each steering command.',
        '3 by 3 m',
    ),
    'dynamics': Calibration(
        'Optional', 'Vehicle Dynamics', 'pulse',
        'Speed, stopping, and turning response for the simulator.',
        '4 m straight, and 2.3 by 1.6 m for circles',
    ),
}  # fmt: skip


def tile_state(
    state: str,
    stamp: str,
    result: dict[str, Any] | None,
    values: str = '',
    check: bool = True,
) -> str:
    """
    Return a calibration tile's state.

    valid: calibrated and its check passed with the stored values; failed: the
    last check of them failed; unchecked: calibrated or loaded with no check
    since; stock: the stock values; stock-valid: the stock values, and their
    check passed or the step has none; open: not calibrated on this car. `values` is the stored
    values' fingerprint; a result without one is dated by its time.
    """
    if state == 'default':
        return 'open'
    result = result or {}
    kept = result.get('values')
    current = kept == values if kept else str(result.get('time', '')) >= stamp
    if current and result.get('result') == 'FAIL':
        return 'failed'
    passed = current and result.get('result') in ('PASS', 'WARN')
    if state == 'stock':
        return 'stock-valid' if passed or not check else 'stock'
    return 'valid' if passed else 'unchecked'


def checked_at(check: str, result: dict[str, Any] | None) -> str:
    """Return when a step was last checked; values set from stock or a file are no check."""
    if not check or not result or result.get('result') not in ('PASS', 'WARN', 'FAIL'):
        return ''
    return str(result.get('time', ''))


def check_reasons(result: dict[str, Any] | None, values: str) -> list[dict[str, str]]:
    """Return what the last check of the stored values warned about or failed on."""
    if not result or result.get('values') != values:
        return []
    return [
        {
            'text': f'{r["name"][:1].upper()}{r["name"][1:]}: {r["measured"]}',
            'limit': str(r.get('limit') or ''),
            'status': str(r.get('status') or 'WARN'),
            # The page has a button for what a bare command would do.
            'advice': '' if str(r.get('advice')).startswith('racecar ') else r.get('advice', ''),
        }
        for r in result.get('reasons') or []
    ]


def calibration_view() -> dict[str, Any]:
    cal = load_calibrate()
    results = (
        car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml').get('calibration') or {}
    )
    steps = []
    for step, (key, state, detail) in zip(cal.STEPS, cal.status_rows(config_dir()), strict=True):
        result = results.get(key)
        about = CALIBRATIONS[key]
        now, given = cal.step_values(step), cal.stock.values(key)
        steps.append({
            'key': key, 'group': about.group, 'label': about.label, 'icon': about.icon,
            'what': about.what, 'space': about.space,
            'state': tile_state(state, detail, result, cal.fingerprint(key), bool(step.check)),
            'time': detail if state != 'default' else '',
            'checked': checked_at(step.check, result),
            'reasons': check_reasons(result, cal.fingerprint(key)),
            'check': bool(step.check), 'stock': bool(given),
            'values': [{'key': k, 'car': now.get(k), 'stock': given.get(k)}
                       for k in step.keys if k in now or k in given],
            'curves': steering_curves(given) if key == 'steering' else None,
        })  # fmt: skip
    order = list(CALIBRATIONS)
    steps.sort(key=lambda s: order.index(s['key']))
    return {'steps': steps, 'teleop': cal.teleop_active()}


def load_values_file() -> Any:
    load_calibrate()
    import values_file

    return values_file


def values_view() -> dict[str, Any]:
    """Return every stored calibration value beside the stock ones, and the saved files."""
    vf = load_values_file()
    now = vf.current()
    steps = []
    for key, about in CALIBRATIONS.items():
        car, given = vf.flat(now.get(key, {})), vf.stock.values(key)
        steps.append({
            'key': key, 'label': about.label, 'stock': bool(given),
            'values': [{'key': k, 'car': car.get(k), 'stock': given.get(k)}
                       for k in vf.key_files()[key] if k in car or k in given],
        })  # fmt: skip
    files = [{'name': p.name,
              'time': datetime.fromtimestamp(p.stat().st_mtime).strftime('%Y-%m-%d %H:%M')}
             for p in vf.saved()]  # fmt: skip
    return {'steps': steps, 'files': files}


def saved_values(name: str) -> str:
    """Return a saved calibration file's text; ValueError when there is none by that name."""
    for path in load_values_file().saved():
        if path.name == name:
            try:
                return path.read_text()
            except (OSError, UnicodeDecodeError) as exc:
                raise ValueError('The file cannot be read.') from exc
    raise ValueError('No such file.')


def file_text(body: dict[str, Any]) -> str:
    """Return the calibration file a request names (on the car) or carries (from the browser)."""
    return saved_values(str(body['name'])) if body.get('name') else str(body.get('text', ''))


def loaded_view(text: str) -> dict[str, Any]:
    """Return what a calibration file would change, step by step."""
    vf = load_values_file()
    loaded = vf.read(text)
    now, changed = vf.current(), vf.changed(loaded)
    other = bool(loaded.car) and loaded.car != vf.car_name()
    steps = []
    for key, about in CALIBRATIONS.items():
        if key not in loaded.steps:
            continue
        car = vf.flat(now.get(key, {}))
        # Sensor offsets differ from chip to chip, so another car's stay off.
        steps.append({
            'key': key, 'label': about.label, 'changed': key in changed,
            'chosen': not (other and not vf.stock.values(key)),
            'values': [{'key': k, 'file': v, 'car': car.get(k)}
                       for k, v in vf.flat(loaded.steps[key]).items()],
            'problems': loaded.problems.get(key, []),
            'warnings': loaded.warnings.get(key, []),
        })  # fmt: skip
    return {'car': loaded.car, 'saved': loaded.saved, 'steps': steps, 'unknown': loaded.unknown}


def load_argv(text: str, name: str, steps: list[str]) -> list[str]:
    """Return the command that loads the chosen steps, once the file proves usable."""
    vf = load_values_file()
    loaded = vf.read(text)
    if not steps or any(s not in loaded.steps or s in loaded.problems for s in steps):
        raise ValueError('These values cannot be loaded.')
    safe = re.sub(r'[^A-Za-z0-9._-]+', '-', Path(name).name).lstrip('.-') or 'values.yaml'
    folder = progress_path().parent / 'racecar-cal-load'
    folder.mkdir(mode=0o700, exist_ok=True)
    path = folder / safe[-80:]
    path.write_text(text)
    return [sys.executable, str(CALIBRATE), 'load', str(path), *steps, '--yes']


def steering_curves(given: dict[str, Any]) -> list[dict[str, Any]]:
    """Return the steering table in use and the stock one, as plot series."""
    cal = load_calibrate()
    car = cal.read_values(car_profile.param_path('steering_table'))
    x, y = 'steering_table.command', 'steering_table.curvature_per_m'
    return [
        {'name': name, 'points': [list(p) for p in zip(table[x], table[y], strict=True)]}
        for name, table in (('this car', car), ('stock', given))
        if x in table and y in table
    ]


def calibration_argv(step: str, mode: str) -> list[str]:
    cal = load_calibrate()
    if step not in cal.STEP_KEYS:
        raise ValueError(f'no step {step!r}')
    if mode == 'check':
        if not next(s for s in cal.STEPS if s.key == step).check:
            raise ValueError(f'{step} has no check')
        return [sys.executable, str(CALIBRATE), 'check', step]
    if mode == 'stock':
        if not cal.stock.values(step):
            raise ValueError(f'{step} has no stock values')
        return [sys.executable, str(CALIBRATE), 'stock', step, '--yes']
    if mode != 'calibrate':
        raise ValueError(f'no mode {mode!r}')
    return [sys.executable, str(CALIBRATE), step, '--verify']


def read_progress(since: int, path: Path | None = None) -> dict[str, Any]:
    """Return the progress events from line `since` on, and the next line number."""
    path = path or progress_path()
    try:
        lines = path.read_text().splitlines()
    except OSError:
        lines = []
    events = []
    for line in lines[since:]:
        try:
            events.append(json.loads(line))
        except ValueError:
            continue
    return {'events': events, 'next': len(lines)}


# -- checks page --


def load_racecar_check() -> Any:
    import racecar_check

    return racecar_check


# The Checks page: one column per group, (title, icon, checks).
CHECK_GROUPS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    ('Sensors', 'radar', ('calibration', 'imu', 'lidar', 'rates')),
    ('Drive', 'steering', ('teleop', 'odometry', 'drive')),
    ('Power and Storage', 'bolt', ('battery', 'power', 'nvme')),
    ('Connections', 'link', ('link', *GUIDED)),
)
# A restart leaves these as they were; a new calibration does not.
KEPT_OVER_RESTART = ('calibration', 'drive')
RATES_CALIBRATION = ('calibration', 'imu', 'odometry', 'drive')
CHECK_TIME = '%Y-%m-%d %H:%M:%S'


def guided_rows() -> list[dict[str, Any]]:
    """Return the last shake and poke results, from their health reports."""
    from racecar_neo_ros2_driver.data_root import data_dir

    rows: list[dict[str, Any]] = []
    left = set(GUIDED)
    for path in sorted(data_dir('health').glob('*/report.json'), reverse=True):
        if not left:
            break
        try:
            report = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if not sysinfo.own_report(report):
            continue
        found = [c for c in report.get('checks') or [] if c.get('group') in left]
        rows += [{**c, 'time': report.get('time', '')} for c in found]
        left -= {c['group'] for c in found}
    return rows


def out_of_date(group: str, when: float, booted: float, calibrated: float) -> str:
    """Return why a check's result no longer describes the car, or ''."""
    if when < booted and group not in KEPT_OVER_RESTART:
        return 'The car restarted since.'
    if when < calibrated and group in RATES_CALIBRATION:
        return 'A calibration changed since.'
    return ''


def checks_view() -> dict[str, Any]:
    """Return the checks by group, each with its last rows, their age and whether they stand."""
    rc = load_racecar_check()
    rows = [*((rc.read_last() or {}).get('rows') or []), *guided_rows()]
    now = time.time()
    booted, calibrated = now - (sysinfo.read_uptime() or 0.0), rc.calibration_mtime()
    groups = []
    for title, icon, names in CHECK_GROUPS:
        checks = []
        for name in names:
            mine = [r for r in rows if (r.get('group') or rc.group_of(r['name'])) == name]
            check: dict[str, Any] = {'name': name, 'rows': [check_row(r) for r in mine]}
            try:
                when = datetime.strptime(str(mine[0].get('time')), CHECK_TIME).timestamp()
                check['time'] = mine[0]['time'][:16]
                check['age'] = max(round(now - when), 0)
                check['stale'] = out_of_date(name, when, booted, calibrated)
            except (IndexError, ValueError):
                pass
            checks.append(check)
        groups.append({'title': title, 'icon': icon, 'checks': checks})
    return {'groups': groups}


def checks_argv(names: list[str], run_all: bool, guided: str) -> list[str]:
    """Return the command for one check, a list of checks, Run all, or a guided step."""
    if guided:
        if guided not in GUIDED:
            raise ValueError(f'no guided check {guided!r}')
        return [sys.executable, str(HEALTH), guided]
    rc = load_racecar_check()
    unknown = [n for n in names if n not in rc.NAMES]
    if unknown:
        raise ValueError(f'no check {", ".join(unknown)}')
    if not names and not run_all:
        raise ValueError('no check named')
    if run_all:
        return [sys.executable, str(RACECAR_CHECK), '--all']
    return [sys.executable, str(RACECAR_CHECK), *names]


class Handler(webui.AppHandler):
    live: Live | None = None
    views: part_live.PartLive | None = None
    job = pty_job.PtyJob()
    cache = 'no-store'

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        url = urlparse(self.path)
        path = unquote(url.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        if path in ('/', '/index.html'):
            self.page(PAGE)
        elif path == '/model':
            car_model.send(self, car_model.file_of(car_model.model_path()))
        elif path == '/api/car.glb':
            car_model.send(self, car_model.file_of(car_model.small_path()))
        elif path == '/api/live':
            self._live(q.get('id', ''), q.get('since', '0'))
        elif path in ('/api/live/color.jpg', '/api/live/depth.jpg'):
            self._picture(Path(path).stem)
        elif path == '/api/car':
            self.send_json(car_view())
        elif path == '/api/part':
            self._part(q.get('id', ''))
        elif path == '/api/parts':
            self.send_json({'parts': {k: p.label for k, p in PARTS.items()},
                            'decks': {k: p.deck for k, p in PARTS.items()},
                            'views': {k: v[0] for k, v in part_live.VIEWS.items()},
                            'aliases': ALIASES,
                            'structures': {k: v[0] for k, v in STRUCTURES.items()},
                            'extra': list(NOT_IN_MODEL)})  # fmt: skip
        elif path == '/setup':
            self.page(SETUP_PAGE)
        elif path == '/api/setup':
            self.send_json({**setup_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/calibration':
            self.page(CALIBRATION_PAGE)
        elif path == '/api/calibration':
            self.send_json({**calibration_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/api/calibration/values':
            self.send_json(values_view())
        elif path == '/api/calibration/file':
            self._values_file(q.get('name', ''))
        elif path == '/api/calibration/progress':
            self.send_json(read_progress(int(q.get('since', 0))))
        elif path == '/checks':
            self.page(CHECKS_PAGE)
        elif path == '/api/checks':
            self.send_json({**checks_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/api/setup/job':
            self.send_json(self.job.state(int(q.get('since', 0))))
        elif path == '/api/handbook':
            self.send_json({'pages': handbook_menu()})
        elif path == '/handbook' or path == '/handbook/':
            self.redirect('handbook/index')
        elif path.startswith('/handbook/img/'):
            self._image(path.removeprefix('/handbook/img/'))
        elif path.startswith('/api/handbook/'):
            view = handbook_view(path.removeprefix('/api/handbook/'))
            if view is None:
                self.send(404, b'no such page', 'text/plain')
            else:
                self.send_json(view)
        elif path.startswith('/handbook/'):
            if path.removeprefix('/handbook/') in handbook_files():
                self.page(HANDBOOK_PAGE)
            else:
                self.send(404, b'no such page', 'text/plain')
        else:
            self.send(404, b'not found', 'text/plain')

    def _values_file(self, name: str) -> None:
        """Send a saved calibration file, or this car's values now, as a download."""
        try:
            text = saved_values(name) if name else load_values_file().text()
        except ValueError:
            self.send(404, b'no such file', 'text/plain')
            return
        name = name or load_values_file().file_name()
        name = re.sub(r'[^A-Za-z0-9._ -]', '_', name)
        headers = {'Content-Disposition': f'attachment; filename="{name}"'}
        self.send(200, text.encode(), 'application/yaml', headers=headers)

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if not webui.same_origin(self.headers.get('Origin'), self.headers.get('Host')):
            self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
            return
        try:
            body = self.read_json()
            if path == '/api/live/control':
                if self.views is None:
                    self.send_json({'ok': False}, 503)
                    return
                self.views.control(str(body.get('what', '')), body.get('value'))
                self.send_json({'ok': True})
            elif path == '/api/setup/run':
                step = str(body.get('step', ''))
                argv = setup_argv(step, dict(body.get('values') or {}))
                if not self.job.start(argv, step):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/calibration/save':
                try:
                    self.send_json({'ok': True, 'name': load_values_file().save().name})
                except OSError as exc:
                    self.send_json({'ok': False, 'message': f'Not saved: {exc.strerror}.'}, 500)
            elif path == '/api/calibration/read':
                self.send_json({'ok': True, **loaded_view(file_text(body))})
            elif path == '/api/calibration/load':
                name = str(body.get('name') or body.get('file') or '')
                steps = [str(s) for s in body.get('steps') or []]
                if self.job.running:
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                argv = load_argv(file_text(body), name, steps)
                progress_path().write_text('')
                self.job.start(argv, 'load:values')
                self.send_json({'ok': True})
            elif path == '/api/calibration/run':
                step, mode = str(body.get('step', '')), str(body.get('mode', 'calibrate'))
                argv = calibration_argv(step, mode)
                progress = progress_path()
                if self.job.running:
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                progress.write_text('')
                if not self.job.start(
                    argv, f'{mode}:{step}', {'RACECAR_CAL_PROGRESS': str(progress)}
                ):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/checks/run':
                names = [str(n) for n in body.get('names') or []]
                guided = str(body.get('guided', ''))
                argv = checks_argv(names, bool(body.get('all')), guided)
                which = 'all' if body.get('all') else ','.join(names) or 'parked'
                label = f'check:{guided or which}'
                if not self.job.start(argv, label):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/setup/input':
                ok = self.job.send(str(body.get('text', '')))
                self.send_json({'ok': ok}, 200 if ok else 409)
            elif path == '/api/setup/stop':
                self.job.stop()
                self.send_json({'ok': True})
            elif path == '/api/setup/done':
                cs = load_car_setup()
                step = str(body.get('step', ''))
                if step not in cs.STEP_KEYS:
                    raise ValueError(f'no step {step!r}')
                cs.mark(cs.Car(), step, 'user')
                self.send_json({'ok': True})
            else:
                self.send(404, b'not found', 'text/plain')
        except (ValueError, TypeError) as exc:
            self.send_json({'ok': False, 'message': str(exc)}, 400)

    def _redirect(self, to: str) -> None:
        self.send(302, b'', 'text/plain', headers={'Location': to})

    def _image(self, name: str) -> None:
        target = (handbook.IMG_DIR / Path(name).name).resolve()
        if target.parent != handbook.IMG_DIR.resolve() or target.suffix != '.png':
            self.send(404, b'not found', 'text/plain')
        elif not target.is_file():
            self.send(404, b'not found', 'text/plain')
        else:
            self.send(200, target.read_bytes(), 'image/png', cache=webui.CACHE_CONTROL)

    def _live(self, part: str, since: str) -> None:
        try:
            start = float(since)
        except ValueError:
            start = 0.0
        if part not in part_live.VIEWS:
            self.send(404, b'no such view', 'text/plain')
        elif self.views is None:
            self.send(503, b'not ready', 'text/plain')
        else:
            self.send_json(self.views.state(part, start))

    def _picture(self, name: str) -> None:
        data = self.views.picture(name) if self.views is not None else None
        if data is None:
            self.send(503, b'no frame', 'text/plain')
        else:
            self.send(200, data, 'image/jpeg', cache='no-store')

    def _part(self, node: str) -> None:
        car = car_view()
        try:
            static = part_view(node, car, {})
        except KeyError:
            self.send(404, b'no such part', 'text/plain')
            return
        topics = [t['topic'] for t in static['topics']]
        rates = self.live.watch(topics) if self.live is not None and topics else {}
        firmware = None
        if self.live is not None and static['id'] == 'teensy_pcb':
            firmware = self.live.watch_firmware()
        view = part_view(node, car, rates, firmware)
        if self.live is not None:
            for t in view['topics']:
                t['type'] = self.live.types.get(t['topic'], '')
        self.send_json(view)


def main() -> int:
    import rclpy

    rclpy.init()
    Handler.live = Live()
    Handler.views = part_live.PartLive(Handler.live.node)
    print(f'profile: http://0.0.0.0:{port()}', flush=True)

    # The node goes after serve() has joined the spin thread: a thread still in
    # the executor when Python exits aborts the process.
    def cleanup() -> None:
        Handler.views.shutdown()
        webui.ros_shutdown()

    webui.serve(port(), Handler, spin=webui.ros_spinner(Handler.live.node), cleanup=cleanup)
    Handler.live.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
