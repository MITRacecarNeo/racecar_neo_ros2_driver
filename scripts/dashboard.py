#!/usr/bin/env python3
"""RACECAR Neo web dashboard: live node/topic monitor on port 8080 (stdlib HTTP + rclpy)."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import http.client
import logging
from pathlib import Path
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from racecar_neo_ros2_driver import apps, car_profile, drive_lease, fileio, units
from racecar_neo_ros2_driver.qos import LATCHED, SENSOR_LATEST
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Empty, UInt32

# Shared with scripts/diagnose.py. Both are run by path rather than imported
# as a package, so the sibling has to be put on the path explicitly.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from battery_alert import Announcer, final_message  # noqa: E402, I100  sibling scripts
import car_setup  # noqa: E402
import features  # noqa: E402
import netconfig  # noqa: E402
import racecar_log  # noqa: E402
from safe_shutdown import shutdown_sequence  # noqa: E402
from sysinfo import (  # noqa: E402
    classify_ext5v,
    classify_rtc as _classify_rtc,
    DIAGNOSTIC_RATE_NAMES,
    EXT5V_MIN_VOLTS,
    EXT5V_WARN_VOLTS,
    NVME_TEMP_FAIL_C,
    NVME_TEMP_WARN_C,
    read_diagnostic_rates,
    read_ext5v as _read_ext5v,
    read_firmware_status,
    read_link_status,
    read_memory as _read_memory,
    read_nvme_temp as _read_nvme_temp,
    read_rtc_voltage as _read_battery_voltage,
    read_soc_temp as _read_soc_temp,
    read_stall_status,
    read_throttled as _read_throttled,
    read_under_voltage_alarm as _read_under_voltage_alarm,
    read_watchdog_state,
)
import webui  # noqa: E402

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

PORT = apps.home_port()

# Home page apps, from config/apps.yaml (racecar_neo_ros2_driver/apps.py). Core
# apps start at boot, except Terminal, which starts when opened. Utilities
# start when opened and stop with Clear Apps. Starting and stopping needs
# scripts/polkit/49-racecar-dashboards.rules. `exclusive` utilities publish
# /drive, so one runs at a time.
APPS: list[dict[str, Any]] = apps.all_apps()

# Features: parts of the car that cost CPU and can be turned off. The camera
# and detections are teleop subsystems (scripts/features.py); changing one
# restarts teleop. Autonomy is its own unit, started from the map viewer.
FEATURES: list[dict[str, Any]] = [
    {
        'id': 'camera',
        'name': 'Camera',
        'icon': 'camera',
        'desc': 'Color and depth camera',
    },
    {
        'id': 'detections',
        'name': 'Detections',
        'icon': 'target',
        'desc': 'Object detection',
    },
    {'id': 'autonomy', 'name': 'Autonomy', 'icon': 'radar', 'desc': 'Mapping or localization'},
]
TELEOP_UNIT = units.service(units.TELEOP)
AUTONOMY_UNIT = units.service(units.AUTONOMY)
MAP_TOOL = [sys.executable, str(Path(__file__).resolve().parent / 'racecar_map.py')]
MAP_TOOL_TIMEOUT_SEC = 180.0
# Time for the sensors to come up after a teleop restart before autonomy resumes.
TELEOP_SETTLE_SEC = 10.0
READY_TIMEOUT_SEC = 1.0
SYSTEMCTL_TIMEOUT_SEC = 30.0
RATE_WINDOW_SEC = 3.0
MAPVIEW_PORT = apps.port('mapview')
# /autonomy/status arrives at 1 Hz; older than this, the node has stopped.
AUTONOMY_STALE_SEC = 5.0
# The Data and RTC chips; the Power chip refreshes every tick.
SYSTEM_HEALTH_REFRESH_SEC = 15.0
# The Power chip's 5 V input is read this often while a page polls; the lowest
# reading between ticks goes to the page.
EXT5V_SAMPLE_SEC = 1.0
# The network pill: NetworkManager and `ip` are read this often while a page polls.
NETWORK_REFRESH_SEC = 15.0
# Rates, nodes, and app states are measured only while a page polls: the rate
# subscriptions wake the process for every message, a large share of a core.
# They stop VIEW_IDLE_SEC after the last request.
VIEW_IDLE_SEC = 15.0
MONITOR_PERIOD_SEC = 3.0
# Overview charts: pit_node's 1 Hz /battery/state and the monitor loop's CPU
# temperature and memory, kept for one battery's run time.
BATTERY_WINDOW_SEC = 2 * 3600
BATTERY_BUCKET_SEC = 10
BATTERY_STALE_SEC = 5.0
# racecar-battery-guard publishes /battery/estimate at 1 Hz; older than this
# it has stopped, and the page shows no estimate.
ESTIMATE_STALE_SEC = 5.0
FINAL_MESSAGE = 'Turning the car off now. Turn off the power switch.'

# supervised: the watchdog restarts this node. An unsupervised card that loses
# its topic shows gray instead of red.
MONITORED = {
    'pit': {'topic': '/imu/lsm9ds1', 'label': 'PIT board', 'supervised': True},
    'throttle': {'topic': '/motor', 'label': 'Throttle', 'supervised': True},
    'mux': {'topic': '/mux_out', 'label': 'Mux', 'supervised': True},
    'gamepad': {'topic': '/gamepad_drive', 'label': 'Controller', 'supervised': True},
    'imu_fusion': {'topic': '/imu/fused', 'label': 'IMU fusion', 'supervised': True},
    'lidar': {'topic': '/scan', 'label': 'RPLIDAR', 'supervised': True},
    'realsense': {'topic': '/camera/color', 'label': 'RealSense D435i', 'supervised': True},
    'edgetpu': {'topic': '/edgetpu/inference', 'label': 'Coral EdgeTPU', 'supervised': False},
    'dotmatrix': {'topic': '/dotmatrix/frame', 'label': 'Dot matrix', 'supervised': False},
    'led': {'topic': '/led/pixels', 'label': 'LED strip', 'supervised': False, 'publisher': True},
}

# Subscribed to and counted by the dashboard.
RATE_TOPICS = [
    '/motor',
    '/mux_out',
    '/imu/fused',
    '/scan',
    '/edgetpu/inference',
]
# Every topic in the rates table; the RealSense ones and the PIT frame rate
# (pit_node's Teensy link report) come from /diagnostics.
DISPLAY_RATE_TOPICS = [
    *RATE_TOPICS,
    '/imu/lsm9ds1',
    '/imu/realsense',
    '/camera/color',
    '/camera/depth',
]
# A lost frame, CRC failure, reconnect, or Teensy reset keeps the Link chip
# yellow this long.
LINK_PROBLEM_HOLD_SEC = 60.0
LINK_STALE_SEC = 5.0

log = logging.getLogger('dashboard')

# ---------------------------------------------------------------------------
# Status collection (cached, background-refreshed)
# ---------------------------------------------------------------------------

_status_lock = threading.Lock()
_latest_status: dict[str, Any] = {
    'timestamp': '',
    'nodes': {},
    'node_list': [],
    'topic_list': [],
    'rates': {},
    'system_health': {},
    'watchdog_log': [],
    'log_dir': str(fileio.latest_log_dir()),
    'autonomy': {},
    'apps': [],
}
_monitor_running = True


# ---------------------------------------------------------------------------
# Rate measurement via rclpy subscriptions
# ---------------------------------------------------------------------------


class History:
    """Timed samples of a few values over a sliding window (wall-clock seconds)."""

    def __init__(self, window_sec: float = BATTERY_WINDOW_SEC) -> None:
        self.window = window_sec
        self._samples: deque[tuple[float, ...]] = deque()
        self._lock = threading.Lock()

    def add(self, t: float, *values: float) -> None:
        with self._lock:
            self._samples.append((t, *values))
            while self._samples and self._samples[0][0] < t - self.window:
                self._samples.popleft()

    def latest(self, now: float) -> tuple[tuple[float, ...], float] | None:
        """Return the last values and their age, or None before the first sample."""
        with self._lock:
            if not self._samples:
                return None
            last = self._samples[-1]
        return last[1:], now - last[0]

    def buckets(self, now: float, bucket_sec: float = BATTERY_BUCKET_SEC) -> list[list[float]]:
        """Return [time, mean of each value] per bucket within the window, oldest first."""
        with self._lock:
            samples = [s for s in self._samples if s[0] >= now - self.window]
        acc: dict[int, list[float]] = {}
        for t, *values in samples:
            a = acc.setdefault(int(t // bucket_sec), [0.0] * (len(values) + 1))
            for i, v in enumerate(values):
                a[i] += v
            a[-1] += 1
        return [
            [(k + 0.5) * bucket_sec, *[round(s / acc[k][-1], 3) for s in acc[k][:-1]]]
            for k in sorted(acc)
        ]


_battery = History()
_system = History()

# The safety-controller override lets /drive through mux_node with no
# gamepad. The page keeps it alive; it ends when the page stops asking.
OVERRIDE_KEEPALIVE_SEC = 2.0
OVERRIDE_CONFIRM_SEC = 3.0
OVERRIDE_PUBLISH_SEC = 0.2
PROGRAM_TICK_SEC = drive_lease.REFRESH_SEC
PROGRAM_GRAPH_SEC = 1.0


class OverrideSession:
    """
    One override session, numbered so mux_node can tell a new one from a cancelled one.

    The mux ends a session when a gamepad button other than LB is pressed;
    mux_active() then turns this side off too, and a keepalive cannot revive it.
    """

    def __init__(self) -> None:
        self.number = 0
        self._kept = 0.0
        self._started = 0.0
        self._confirmed = False
        self.ended = ''
        self._lock = threading.Lock()

    def start(self, now: float) -> None:
        with self._lock:
            self.number = secrets.randbelow(2**32 - 1) + 1
            self._kept = self._started = now
            self._confirmed = False
            self.ended = ''

    def keep(self, now: float) -> None:
        with self._lock:
            if self.number:
                self._kept = now

    def stop(self, reason: str = '') -> None:
        with self._lock:
            self.number = 0
            self.ended = reason

    def mux_active(self, active: bool, now: float) -> None:
        with self._lock:
            if not self.number:
                return
            if active:
                self._confirmed = True
            elif self._confirmed:
                self.number = 0
                self.ended = 'Ended by the controller.'

    def session(self, now: float) -> int:
        """Return the number to publish: the live session, or 0 once it lapses."""
        with self._lock:
            if self.number and now - self._kept > OVERRIDE_KEEPALIVE_SEC:
                self.number = 0
                self.ended = 'Ended. The page stopped responding.'
            if self.number and not self._confirmed and now - self._started > OVERRIDE_CONFIRM_SEC:
                self.number = 0
                self.ended = 'Teleop is not running.'
            return self.number

    def view(self, now: float) -> dict[str, Any]:
        on = bool(self.session(now))
        with self._lock:
            return {'on': on, 'confirmed': on and self._confirmed, 'ended': self.ended}


_override = OverrideSession()


def override_origin(origin: str | None, host: str | None) -> str | None:
    """
    Return `origin` when a page that drives the car may call /api/override.

    The driving apps and the Autonomy apps (scripts/web/override.js) run on
    their own ports, so the browser needs a CORS header to read the reply.
    """
    ports = (a['port'] for a in APPS if a['exclusive'] or a['group'] == 'autonomy')
    return webui.sibling_origin(origin, host, ports)


def estimate_view(values: dict[str, str] | None, age: float | None) -> dict[str, Any] | None:
    """Return the battery guard's /battery/estimate for the page, or None when it is stale."""
    if values is None or age is None or age > ESTIMATE_STALE_SEC:
        return None

    def num(key: str) -> float | None:
        try:
            return float(values.get(key, ''))
        except ValueError:
            return None

    level = values.get('level', 'ok')
    trigger = values.get('trigger', '')
    cancel_used = values.get('cancel_used') == 'true'
    return {
        'level': level,
        'trigger': trigger,
        'minutes_left': num('minutes_left'),
        'power_w': num('power_w'),
        'soc': num('soc'),
        'shutdown_in': num('shutdown_in'),
        'can_cancel': level == 'countdown' and trigger == 'estimate' and not cancel_used,
    }


def battery_view(now: float, estimate: dict[str, Any] | None = None) -> dict[str, Any] | None:
    """Return the current battery values for the status snapshot; stale after BATTERY_STALE_SEC."""
    latest = _battery.latest(now)
    if latest is None:
        return None
    (volts, amps), age = latest
    return {
        'volts': volts,
        'amps': amps,
        'age': age,
        'stale': age > BATTERY_STALE_SEC,
        'estimate': estimate,
    }


def current_battery() -> dict[str, Any] | None:
    estimate = estimate_view(*(_sampler.estimate() if _sampler else (None, None)))
    return battery_view(time.time(), estimate)


NETWORK_KINDS = {'ethernet': 'Ethernet', 'wifi': 'WiFi'}


def _cmd(argv: list[str], run: Callable[..., Any]) -> str:
    try:
        r = run(argv, capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.TimeoutExpired):
        return ''
    return r.stdout if r.returncode == 0 else ''


def network_view(run: Callable[..., Any] = subprocess.run) -> list[dict[str, str]]:
    """
    Return one row per Ethernet and Wi-Fi interface for the 8080 network pill.

    Each row: device, kind (Ethernet, Wi-Fi, Access point), state
    (connected or NetworkManager's state), network (SSID or connection
    name), and address (IPv4 with prefix, or '').
    """
    addresses: dict[str, str] = {}
    for line in _cmd(['ip', '-4', '-o', 'addr'], run).splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[1] not in addresses:
            addresses[parts[1]] = parts[3]
    rows = []
    devices = _cmd(['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'device'], run)
    for line in devices.splitlines():
        device, kind, state, connection = (line.split(':', 3) + ['', '', ''])[:4]
        if kind not in NETWORK_KINDS:
            continue
        label, network = NETWORK_KINDS[kind], connection
        if kind == 'wifi' and connection:
            mode, _, ssid = _cmd(
                [
                    'nmcli',
                    '-g',
                    '802-11-wireless.mode,802-11-wireless.ssid',
                    'con',
                    'show',
                    connection,
                ],
                run,
            ).partition('\n')
            network = ssid.strip() or connection
            if mode.strip() == 'ap':
                label = 'Access point'
        rows.append(
            {
                'device': device,
                'kind': label,
                'state': 'connected' if state.startswith('connected') else state,
                'network': network,
                'address': addresses.get(device, ''),
            }
        )
    return rows


def clock_view(now: float) -> dict[str, Any]:
    """Return the car's time, UTC offset, and zone name, so the page shows the car's clock."""
    local = time.localtime(now)
    return {'epoch': now, 'utc_offset': float(local.tm_gmtoff), 'zone': local.tm_zone}


RELOAD = 'Reload the page.'


def connection_job(
    action: str, body: dict[str, Any], jobs: netconfig.Jobs | None = None
) -> tuple[Callable[[], tuple[bool, str]], str] | str:
    """
    Return the change a Connections request asks for and its failure message.

    A refusal is returned as a str. A request the page cannot send (no
    network, a malformed list, an unknown action) is answered with RELOAD.
    """
    jobs = jobs or _net_jobs
    text = lambda key: str(body.get(key) or '')  # noqa: E731
    ssid = text('ssid')
    if action == 'join':
        security = text('security')
        if not ssid or security not in ('open', 'psk', 'sae', 'enterprise'):
            return RELOAD
        saved = bool(body.get('saved'))
        problem = netconfig.check_join(security, text('password'), text('identity'), saved)
        if problem:
            return problem
        return (
            lambda: jobs.join(ssid, security, text('password'), text('identity')),
            f'Could not join {ssid}.',
        )
    if action == 'forget':
        if not text('uuid'):
            return RELOAD
        return (lambda: jobs.forget(text('uuid'))), f'Could not forget {ssid or "the network"}.'
    if action == 'order':
        uuids = body.get('uuids')
        if not isinstance(uuids, list) or not all(isinstance(u, str) for u in uuids):
            return RELOAD
        return (lambda: jobs.order(uuids)), 'Could not save the order.'
    if action == 'wifi':
        on = bool(body.get('on'))
        return (lambda: jobs.wifi_power(on)), f'Could not turn {"on" if on else "off"} WiFi.'
    if action == 'ap-password':
        problem = netconfig.check_ap_password(text('password'))
        if problem:
            return problem
        return (lambda: jobs.ap_password(text('password'))), 'Could not change the password.'
    return RELOAD


def page_origin(origin: str | None, host: str | None) -> bool:
    """Return True for a request from this page (same host and port) or not from a browser."""
    return webui.same_origin(origin, host, allow_missing=True)


def lab_origin(origin: str | None, host: str | None) -> str | None:
    """Return `origin` when an app page on this car (its own port) may read 8080 state."""
    return webui.sibling_origin(origin, host, (a['port'] for a in APPS))


def may_post(path: str, origin: str | None, host: str | None) -> bool:
    """
    Return True when a POST to `path` from `origin` may act.

    This page, or no browser page at all. The pages that drive the car, on
    their own ports, may call /api/override and nothing else.
    """
    if page_origin(origin, host):
        return True
    return path == '/api/override' and override_origin(origin, host) is not None


def turn_off(run: Callable[..., Any] = subprocess.run) -> list[str]:
    """Tell every terminal, then run the safe shutdown sequence."""
    try:
        Announcer(run=run).deliver(final_message())
    except Exception:  # noqa: BLE001
        log.exception('Terminal message failed')
    return shutdown_sequence(run=run, report=lambda line: log.warning('Shutdown: %s', line))


def sample_system(now: float) -> None:
    """Record CPU temperature (C) and memory in use (%) for the overview charts."""
    temp = _read_soc_temp()
    mem = _read_memory()
    if temp is None or not mem or not mem.get('total'):
        return
    _system.add(now, round(temp, 1), round(100.0 * (1 - mem['available'] / mem['total']), 1))


class _RateSampler(Node):
    """Holds one BEST_EFFORT subscription per RATE_TOPICS entry and tracks arrivals."""

    def __init__(self, topics: list[str], window_sec: float = RATE_WINDOW_SEC) -> None:
        super().__init__('racecar_dashboard')
        self._window = window_sec
        self._stamps: dict[str, deque[float]] = {t: deque() for t in topics}
        self._lock = threading.Lock()
        # Subscriptions need a concrete message type, so attach_subscriptions()
        # creates each one once the topic and its type appear on the graph.
        self._qos = SENSOR_LATEST
        self._topics = list(topics)
        self._subs: dict[str, Any] = {}
        self.attached_at: float | None = None
        self._diagnostic_rates: dict[str, float] = {}
        self._diagnostic_last_update: dict[str, float] = {}
        self._diagnostics_sub = self.create_subscription(
            DiagnosticArray,
            '/diagnostics',
            self._record_diagnostics,
            10,
        )
        # 1 Hz and latched: the autonomy card costs one small message a second.
        self._autonomy: tuple[dict[str, str], float] | None = None
        self._link: tuple[dict[str, float], float] | None = None
        self._link_problem_at: float | None = None
        self._firmware: tuple[dict[str, Any], float] | None = None
        self._stall: tuple[dict[str, Any], float] | None = None
        self._estimate: tuple[dict[str, str], float] | None = None
        latched = LATCHED
        self._autonomy_sub = self.create_subscription(
            DiagnosticStatus, '/autonomy/status', self._record_autonomy, latched
        )
        self._estimate_sub = self.create_subscription(
            DiagnosticStatus, '/battery/estimate', self._record_estimate, latched
        )
        self._cancel_pub = self.create_publisher(Empty, '/battery/cancel_shutdown', 10)
        # 1 Hz means from pit_node; the raw 150 Hz /battery/* topics cost too much here.
        self._battery_sub = self.create_subscription(
            BatteryState, '/battery/state', self._record_battery, 10
        )
        self._override_pub = self.create_publisher(UInt32, '/mux/override', 10)
        self._override_sub = self.create_subscription(
            Bool, '/mux/override_active', self._record_override, latched
        )
        self.create_timer(OVERRIDE_PUBLISH_SEC, self._publish_override)
        # Programs on a library that takes no lease (drive_lease.ProgramWatch).
        self._program = drive_lease.ProgramWatch()
        self._program_seen = False
        self.create_timer(PROGRAM_TICK_SEC, self._watch_program)
        self.create_timer(PROGRAM_GRAPH_SEC, self._find_program)

    def _find_program(self) -> None:
        found = self.get_publishers_info_by_topic('/drive')
        self._program_seen = any(i.node_name == drive_lease.PROGRAM_NODE for i in found)

    def _watch_program(self) -> None:
        self._program.tick(self._program_seen)

    def _publish_override(self) -> None:
        self._override_pub.publish(UInt32(data=_override.session(time.monotonic())))

    def _record_override(self, msg: Bool) -> None:
        _override.mux_active(bool(msg.data), time.monotonic())

    def _record(self, topic: str) -> None:
        now = time.monotonic()
        with self._lock:
            dq = self._stamps[topic]
            dq.append(now)
            cutoff = now - self._window
            while dq and dq[0] < cutoff:
                dq.popleft()

    def _record_diagnostics(self, msg: DiagnosticArray) -> None:
        firmware = read_firmware_status(msg)
        stall = read_stall_status(msg)
        with self._lock:
            if firmware is not None:
                self._firmware = (firmware, time.monotonic())
            if stall is not None:
                self._stall = (stall, time.monotonic())
        updates: dict[str, float] = {}
        read_diagnostic_rates(msg, updates)
        if not updates:
            return
        now = time.monotonic()
        link = read_link_status(msg)
        with self._lock:
            if link is not None:
                self._link = (link, now)
                if link.get('level', 0) >= 1:
                    self._link_problem_at = now
            self._diagnostic_rates.update(updates)
            for topic in updates:
                self._diagnostic_last_update[topic] = now

    def _record_battery(self, msg: BatteryState) -> None:
        # BatteryState counts discharge as negative; the page shows draw as positive.
        _battery.add(time.time(), float(msg.voltage), -float(msg.current))

    def _record_autonomy(self, msg: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in msg.values}
        with self._lock:
            self._autonomy = (values, time.monotonic())

    def _record_estimate(self, msg: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in msg.values}
        with self._lock:
            self._estimate = (values, time.monotonic())

    def estimate(self) -> tuple[dict[str, str] | None, float | None]:
        """Return the last /battery/estimate values and their age in seconds."""
        with self._lock:
            if self._estimate is None:
                return None, None
            values, at = self._estimate
            return dict(values), time.monotonic() - at

    def cancel_shutdown(self) -> None:
        self._cancel_pub.publish(Empty())

    def link(self) -> tuple[dict[str, float] | None, float | None, float | None]:
        """Return the last Teensy link report, its age, and the age of its last problem."""
        with self._lock:
            now = time.monotonic()
            problem = None if self._link_problem_at is None else now - self._link_problem_at
            if self._link is None:
                return None, None, problem
            report, at = self._link
            return dict(report), now - at, problem

    def firmware(self) -> tuple[dict[str, Any] | None, float | None]:
        """Return pit_node's last firmware info status and its age in seconds."""
        with self._lock:
            if self._firmware is None:
                return None, None
            report, at = self._firmware
            return dict(report), time.monotonic() - at

    def stall(self) -> tuple[dict[str, Any] | None, float | None]:
        """Return pit_node's last stall protection status and its age in seconds."""
        with self._lock:
            if self._stall is None:
                return None, None
            report, at = self._stall
            return dict(report), time.monotonic() - at

    def autonomy(self) -> tuple[dict[str, str] | None, float | None]:
        """Return the last /autonomy/status values and their age in seconds."""
        with self._lock:
            if self._autonomy is None:
                return None, None
            values, at = self._autonomy
            return dict(values), time.monotonic() - at

    def attach_subscriptions(self) -> None:
        """Resolve each topic's type and create a subscription. Re-runnable; idempotent."""
        names_types = dict(self.get_topic_names_and_types())
        for topic in self._topics:
            if topic in self._subs:
                continue
            types = names_types.get(topic)
            if not types:
                continue
            try:
                msg_module, msg_name = types[0].rsplit('/', 1)
                pkg = msg_module.split('/')[0]
                module = __import__(f'{pkg}.msg', fromlist=[msg_name])
                msg_cls = getattr(module, msg_name)
            except (ValueError, ImportError, AttributeError) as exc:
                log.debug('Skipping %s: %s', topic, exc)
                continue
            self._subs[topic] = self.create_subscription(
                msg_cls, topic, self._arrival_callback(topic), self._qos, raw=True
            )
            if self.attached_at is None:
                self.attached_at = time.monotonic()

    def detach_subscriptions(self) -> None:
        """Drop the rate subscriptions and their counts until the next attach."""
        for sub in self._subs.values():
            self.destroy_subscription(sub)
        self._subs.clear()
        with self._lock:
            for dq in self._stamps.values():
                dq.clear()
        self.attached_at = None

    def warming(self) -> bool:
        """Return True until the rate window has filled since the subscriptions opened."""
        return self.attached_at is None or time.monotonic() - self.attached_at < self._window

    def _arrival_callback(self, topic: str) -> Callable[[Any], None]:
        return lambda _msg: self._record(topic)

    def measure_hz(self, topic: str) -> float | None:
        """
        Return the rate (Hz) for a topic, or None when no data.

        RealSense streams are read from /diagnostics; the rest are measured
        from arrival timestamps over the window.
        """
        with self._lock:
            now = time.monotonic()
            if topic in DIAGNOSTIC_RATE_NAMES.values():
                last_update = self._diagnostic_last_update.get(topic)
                if last_update is None or now - last_update > self._window:
                    return None
                return self._diagnostic_rates[topic]
            dq = self._stamps.get(topic)
            if dq is None:
                return None
            cutoff = now - self._window
            while dq and dq[0] < cutoff:
                dq.popleft()
            if len(dq) < 2:
                return None
            return len(dq) / self._window

    def topic_list(self) -> list[tuple[str, list[str]]]:
        return sorted(self.get_topic_names_and_types(), key=lambda x: x[0])

    def node_list(self) -> list[str]:
        return sorted(f'/{n}' if not n.startswith('/') else n for n in self.get_node_names())


_sampler: _RateSampler | None = None
_overview: Any = None  # overview.Overview once main() runs


def _measure_hz(topic: str) -> float | None:
    """Return arrival rate (Hz) for a topic from the rclpy sampler, or None."""
    sampler = _sampler
    if sampler is None:
        return None
    return sampler.measure_hz(topic)


def _get_topic_list() -> list[str]:
    sampler = _sampler
    if sampler is None:
        return []
    return [name for name, _types in sampler.topic_list()]


def _get_node_list() -> list[str]:
    sampler = _sampler
    if sampler is None:
        return []
    return sampler.node_list()


WATCHDOG_LOG = fileio.latest_log_dir() / 'watchdog.log'
# Byte offset of the last Clear, beside the log of this teleop session.
WATCHDOG_CLEARED = WATCHDOG_LOG.with_name('watchdog.cleared')


def _cleared_offset(size: int) -> int:
    try:
        offset = int(WATCHDOG_CLEARED.read_text().strip() or 0)
    except (OSError, ValueError):
        return 0
    # A shorter log is a new file, so an old mark does not apply.
    return offset if offset <= size else 0


def _read_watchdog_tail(n: int = 10, max_bytes: int = 4096) -> list[str]:
    """Return the last n lines of the watchdog log after the last Clear."""
    try:
        with open(WATCHDOG_LOG, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(_cleared_offset(size), size - max_bytes))
            tail = f.read()
    except OSError:
        return []
    return tail.decode(errors='replace').splitlines()[-n:]


def clear_watchdog_log() -> tuple[bool, str]:
    """Hide the lines logged so far; the file itself is kept."""
    try:
        size = WATCHDOG_LOG.stat().st_size
    except OSError:
        return True, 'Log is empty.'
    try:
        WATCHDOG_CLEARED.write_text(f'{size}\n')
    except OSError as exc:
        return False, str(exc)
    return True, 'Log cleared.'


RANK = {'healthy': 0, 'stale': 1, 'dead': 2}


def _worse(a: str, b: str) -> str:
    return a if RANK[a] >= RANK[b] else b


def data_root_health(temp: float | None = None) -> dict[str, str]:
    """Report where data goes now, free space, and the drive's temperature."""
    from racecar_neo_ros2_driver import data_root

    root, warning = data_root.resolve()
    try:
        free = shutil.disk_usage(root).free / 1e9 if root.is_dir() else None
    except OSError:
        free = None
    if free is None:
        return {'label': 'Data drive', 'status': 'dead', 'detail': 'Data drive missing'}
    where = 'NVMe' if data_root.on_nvme(root) else 'SD card'
    detail = f'{root} ({where}), {free:.0f} GB free'
    status = 'healthy' if free >= 10 else 'stale'
    if warning:
        detail = f'{warning} {free:.0f} GB free'
        status = 'stale'
    if temp is not None:
        detail += f', {temp:.0f} \u00b0C'
        if temp >= NVME_TEMP_FAIL_C:
            status, detail = 'dead', f'{detail}. Drive too hot'
        elif temp >= NVME_TEMP_WARN_C:
            status, detail = _worse(status, 'stale'), f'{detail}. Drive hot'
    return {'label': 'Data drive', 'status': status, 'detail': detail}


def _collect_system_health() -> dict[str, dict[str, str]]:
    """Slow-refresh diagnostics: data drive and RTC battery."""
    rtc_status, rtc_label = _classify_rtc(_read_battery_voltage())
    return {
        'data': data_root_health(_read_nvme_temp()),
        'rtc': {'label': 'RTC battery', 'status': rtc_status, 'detail': rtc_label},
    }


class Ext5vWatch:
    """The Pi's 5 V input: the last reading and the lowest since the last take()."""

    def __init__(self, read: Callable[[], float | None] = _read_ext5v) -> None:
        self._read = read
        self._lock = threading.Lock()
        self._now: float | None = None
        self._low: float | None = None

    def sample(self) -> None:
        volts = self._read()
        if volts is None:
            return
        with self._lock:
            self._now = volts
            self._low = volts if self._low is None else min(self._low, volts)

    def take(self) -> tuple[float | None, float | None]:
        with self._lock:
            now, low = self._now, self._low
            self._low = None
        return now, low


_ext5v = Ext5vWatch()


def power_view(
    volts: float | None, low: float | None, flags: int | None, alarm: bool | None
) -> dict[str, Any]:
    """
    Return the Power chip: the Pi's 5 V input, under-voltage and throttling.

    `low` is the lowest reading since the last tick; the page keeps the
    lowest since it opened.
    """
    if volts is None:
        return {'label': 'Power', 'status': 'dead', 'detail': 'No reading', 'volts': None}
    low = volts if low is None else min(low, volts)
    status = classify_ext5v(low)
    notes = []
    flags = flags or 0
    if flags & 0x1:
        status = 'dead'
        notes.append('Under-voltage now')
    elif flags & 0x6:
        status = _worse(status, 'stale')
        notes.append('Throttled now')
    if alarm or flags & 0x10000:
        status = _worse(status, 'stale')
        notes.append('Low earlier this boot')
    return {
        'label': 'Power',
        'status': status,
        'detail': '. '.join([f'{volts:.2f} V', *notes]),
        'volts': volts,
        'low': low,
        'notes': '. '.join(notes),
        'limits': [EXT5V_MIN_VOLTS, EXT5V_WARN_VOLTS],
    }


def link_view(
    report: dict[str, float] | None, age: float | None, problem_age: float | None
) -> dict[str, Any]:
    """
    Return the Link chip: pit_node's Teensy link report.

    Yellow for a minute after a lost frame, a CRC failure, a reconnect, or a
    Teensy reset; red with no report or no frames.
    """
    if report is None or age is None or age > LINK_STALE_SEC:
        return {'label': 'Teensy link', 'status': 'dead', 'detail': 'No reading'}
    rate = report.get('rate_hz', 0.0)
    totals = [
        (int(report.get('dropped_frames', 0)), 'lost frame'),
        (int(report.get('crc_failures', 0)), 'CRC error'),
        (int(report.get('reconnects', 0)), 'reconnect'),
        (int(report.get('resets', 0)), 'Teensy reset'),
    ]
    seen = [f'{n} {what}{"" if n == 1 else "s"}' for n, what in totals if n]
    detail = f'{rate:.0f} Hz. ' + (
        f'Since teleop started: {", ".join(seen)}' if seen else 'No lost frames'
    )
    if report.get('level', 0) >= 2 or rate < 1:
        status = 'dead'
    elif problem_age is not None and problem_age < LINK_PROBLEM_HOLD_SEC:
        status = 'stale'
    else:
        status = 'healthy'
    return {'label': 'Teensy link', 'status': status, 'detail': detail}


# fw.speed_control values of the firmware test builds, as the chip names them.
TEST_BUILD = 'Test build. Not for driving'


def firmware_view(report: dict[str, Any] | None, age: float | None) -> dict[str, Any]:
    """
    Return the Firmware chip: the Teensy firmware pit_node read at start.

    Yellow for a test build, an uncommitted build, or no reply; off with no
    report or while reading.
    """
    label = 'Firmware'
    if report is None or age is None or age > LINK_STALE_SEC:
        return {'label': label, 'status': 'unsupervised', 'detail': 'No reading'}
    values = report.get('values', {})
    state = values.get('state')
    if state == 'pending':
        return {'label': label, 'status': 'unsupervised', 'detail': 'Measuring'}
    if state != 'known':
        return {'label': label, 'status': 'stale', 'detail': 'No reply. Firmware older than 0.9.0'}
    build = ', '.join(v for v in (values.get('fw.label'), values.get('fw.git')) if v)
    detail = values.get('fw.version', '?') + (f' ({build})' if build else '')
    control = values.get('fw.speed_control', 'closed_loop')
    if control != 'closed_loop':
        return {'label': label, 'status': 'stale', 'detail': f'{detail}. {TEST_BUILD}'}
    detail += dips_note(values)
    if values.get('fw.git_dirty') == '1':
        return {'label': label, 'status': 'stale', 'detail': f'{detail}. Development build'}
    return {'label': label, 'status': 'healthy', 'detail': detail}


def stall_view(report: dict[str, Any] | None, age: float | None) -> dict[str, Any]:
    """
    Return the Stall chip: the firmware's stall protection state.

    Yellow while tripped or cooling down, red in lockout; off with no report,
    while the firmware info is read, or on firmware without stall protection.
    """
    label = 'Stall'
    if report is None or age is None or age > LINK_STALE_SEC:
        return {'label': label, 'status': 'unsupervised', 'detail': 'No reading'}
    values = report.get('values', {})
    supported = values.get('supported')
    if supported == '0':
        return {'label': label, 'status': 'unsupervised', 'detail': 'Not in this firmware'}
    if supported != '1':
        return {'label': label, 'status': 'unsupervised', 'detail': 'Measuring'}
    status = {'0': 'healthy', '1': 'stale', '2': 'stale', '3': 'dead'}.get(
        values.get('state', '0'), 'stale'
    )
    return {'label': label, 'status': status, 'detail': report.get('message', '')}


def recording_banner(now: float | None = None) -> dict[str, Any] | None:
    """
    Return the recording banner state for every page, or None while nothing records.

    A `racecar log` recording (CLI, Data Capture, Planner) has its elapsed time;
    a calibration run holds only the record lease, so its time is None.
    """
    state = racecar_log.active_state()
    now = time.time() if now is None else now
    if state is not None:
        kind = state.get('owner', 'cli')
        return {
            'owner': kind,
            'owner_name': racecar_log.owner_name(kind),
            'name': state.get('name', ''),
            'elapsed_sec': max(0.0, now - float(state.get('started', now))),
        }
    held = racecar_log.lease_holder()
    if held is None:
        return None
    kind, _, name = held.owner.partition(':')
    return {'owner': kind, 'owner_name': held.name, 'name': name, 'elapsed_sec': None}


def stall_banner(report: dict[str, Any] | None, age: float | None) -> dict[str, Any]:
    """
    Return the stall banner state for every page: tripped, cooldown, lockout or none.

    None with no fresh report, on firmware without stall protection, or while
    driving is normal. `seconds_left` counts down the cooldown or lockout.
    """
    none: dict[str, Any] = {'state': None, 'seconds_left': None}
    if report is None or age is None or age > LINK_STALE_SEC:
        return none
    values = report.get('values', {})
    if values.get('supported') != '1':
        return none
    state = {'1': 'tripped', '2': 'cooldown', '3': 'lockout'}.get(values.get('state', '0'))
    if state is None:
        return none
    try:
        seconds = max(0.0, float(values.get('seconds_left', '0')) - age)
    except ValueError:
        seconds = 0.0
    return {'state': state, 'seconds_left': None if state == 'tripped' else round(seconds, 1)}


def dips_note(values: dict[str, str]) -> str:
    """Return '. N voltage dips, lowest X.XX V' from the firmware's power keys, or ''."""
    try:
        count = int(values.get('power.dip_count', '0'))
        lowest = int(values.get('power.min_mv', '-1'))
    except ValueError:
        return ''
    if count <= 0:
        return ''
    note = f'. {count} voltage dip{"s" if count != 1 else ""}'
    return note + (f', lowest {lowest / 1000:.2f} V' if lowest > 0 else '')


def car_label(host: str, nickname: str) -> str:
    """Return the car as the footer names it: `racecar-neo-0 (Bill)`, or the hostname alone."""
    return f'{host} ({nickname})' if nickname else host


def about_view(report: dict[str, Any] | None, age: float | None) -> dict[str, Any]:
    """Return the page footer's car and versions: the driver, and the firmware pit_node read."""
    firmware = None
    if report is not None and age is not None and age <= LINK_STALE_SEC:
        values = report.get('values', {})
        if values.get('state') == 'known':
            firmware = values.get('fw.version')
    nickname = str(car_profile.car_info().get('nickname') or '').strip()
    return {
        'driver': webui.driver_version(),
        'firmware': firmware,
        'car': car_label(socket.gethostname(), nickname),
    }


def _ext5v_loop() -> None:
    while _monitor_running:
        if viewing():
            _ext5v.sample()
        time.sleep(EXT5V_SAMPLE_SEC)


# Watchdog states that change a card; healthy and starting leave the
# topic-based status alone.
WATCHDOG_VIEW = {
    'gave_up': ('dead', 'Watchdog gave up. Replug the device or restart teleop'),
    'no_device': ('stale', 'Device not connected'),
    'restarting': ('stale', 'Watchdog restarting'),
    'disabled': ('unsupervised', 'Turned off'),
}


def watchdog_view(status: str, watched: dict[str, Any] | None) -> tuple[str, str]:
    """Return (card status, detail) after applying the watchdog's state for a node."""
    if not watched or watched.get('state') not in WATCHDOG_VIEW:
        return status, ''
    view_status, detail = WATCHDOG_VIEW[watched['state']]
    if watched['state'] == 'restarting':
        detail += f" ({watched.get('restarts', 0)})"
    return view_status, detail


def autonomy_view(values: dict[str, str] | None, age: float | None) -> dict[str, Any]:
    """
    Card for the autonomy service: status (card color), headline, and detail lines.

    healthy: localized; stale: running but not localized; dead: status stopped
    arriving without the node saying it stopped; unsupervised (gray): stopped.
    """
    if values is None or values.get('mode') in (None, '', 'off'):
        return {
            'status': 'unsupervised',
            'headline': 'Stopped',
            'lines': ['Start mapping or load a map in the Mapper.'],
            'port': MAPVIEW_PORT,
        }
    mode, name = values.get('mode', ''), values.get('map')
    headline = f'{mode.capitalize()} on {name}' if name else f'{mode.capitalize()}. No map'
    if mode == 'localization' and values.get('localizer'):
        headline += f" ({values['localizer']})"
    if age is not None and age > AUTONOMY_STALE_SEC:
        return {
            'status': 'dead',
            'headline': headline,
            'lines': [f'No status for {age:.0f} s.'],
            'port': MAPVIEW_PORT,
        }
    localized = values.get('localized') == 'true'
    lines = ['Localized' if localized else 'Not localized']
    if mode == 'localization' and values.get('scan_fit'):
        lines.append(f"Scan fit {float(values['scan_fit']):.0%}")
    if mode == 'localization' and values.get('pose_sd_m'):
        sd = f"{float(values['pose_sd_m']):.2f} m, {float(values.get('pose_sd_deg') or 0):.0f} deg"
        lines.append(f'Spread {sd}')
    if mode == 'mapping':
        last = values.get('last_save')
        lines.append(f'Saved {last}' if last else 'Not saved')
    return {
        'status': 'healthy' if localized else 'stale',
        'headline': headline,
        'lines': lines,
        'port': MAPVIEW_PORT,
    }


def unit_states(units: list[str], run: Callable[..., Any] = subprocess.run) -> dict[str, str]:
    """Return systemctl is-active for each unit: active, inactive, failed, activating, ..."""
    try:
        out = run(['systemctl', 'is-active', *units], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return dict.fromkeys(units, 'unknown')
    lines = out.stdout.split()
    return {u: (lines[i] if i < len(lines) else 'unknown') for i, u in enumerate(units)}


def app_list(states: dict[str, str]) -> list[dict[str, Any]]:
    return [
        {
            **app,
            'state': states.get(app['unit'], 'unknown') if app['unit'] else 'unavailable',
            'clearable': clearable(app),
        }
        for app in APPS
    ]


def _app_units() -> list[str]:
    return [a['unit'] for a in APPS if a['unit']]


SETUP_NEEDED = 'Finish setup to unlock'


def setup_view() -> dict[str, Any]:
    """Return whether `racecar setup car` is complete and its open steps (car.yaml)."""
    info = car_profile.car_info()
    return {'complete': car_setup.setup_complete(info), 'open': car_setup.open_steps(info)}


def driver_view() -> dict[str, Any] | None:
    """Return who holds the drive lease and who moves the car under it ('': nobody), or None."""
    found, mover = drive_lease.holder(), drive_lease.mover()
    if found is None:
        return None
    return {'name': found.name, 'share': found.share, 'moves': mover.name if mover else ''}


def program_driving() -> str:
    """Return why a driving app may not open: something that is not an app drives, or ''."""
    found = drive_lease.holder()
    names = {a['name'] for a in APPS}
    return drive_lease.refused(found) if found and found.name not in names else ''


def open_app(target: str, run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """
    Start `target` if it is not running.

    An exclusive app first stops the other exclusive one and a running
    autonomy run (a mapping run is saved first); the page asks the user before
    calling this.
    """
    app = next((a for a in APPS if a['id'] == target), None)
    if app is None:
        return False, RELOAD
    if app['unit'] is None:
        return False, f'{app["name"]} is not available.'
    if app['group'] != 'core' and not setup_view()['complete']:
        return False, SETUP_NEEDED
    if app['exclusive']:
        live = ('active', 'activating')
        busy = program_driving()
        if busy and unit_states([app['unit']], run)[app['unit']] not in live:
            return False, busy
        # An Autonomy app drives through the autonomy run; the other driving apps stop it.
        if (
            app['group'] != 'autonomy'
            and unit_states([app['unit']], run)[app['unit']] not in live
            and unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in live
        ):
            mapping = last_run().get('mode') == 'mapping'
            autonomy_action('save-stop' if mapping else 'stop', run)
            if unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in live:
                return False, 'Could not stop autonomy.'
        return activate(target, run)
    if unit_states([app['unit']], run)[app['unit']] in ('active', 'activating'):
        return True, f'{app["name"]} is running.'
    if not app['startable']:
        return False, f'Could not start {app["name"]}.'
    error = _systemctl('start', app['unit'], run)
    if error:
        log.warning('Starting %s: %s', app['unit'], error)
        return False, f'Could not start {app["name"]}.'
    return True, f'{app["name"]} started.'


# Units started at boot (racecar_neo_ros2_driver/units.py); Clear Apps leaves them running.
CORE_UNITS = frozenset(units.CORE)


def clearable(app: dict[str, Any]) -> bool:
    """Return whether the page may stop an app: it has a unit that boot does not start."""
    return bool(app['unit']) and app['unit'] not in CORE_UNITS


def clear_app(target: str, run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """Stop one app that boot does not start; a stopped one stays stopped."""
    app = next((a for a in APPS if a['id'] == target and clearable(a)), None)
    if app is None:
        return False, RELOAD
    error = _systemctl('stop', app['unit'], run)
    if error:
        log.warning('Stopping %s: %s', app['unit'], error)
        return False, f'Could not stop {app["name"]}.'
    return True, ''


def clear_apps(run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """Stop every running app not started at boot to free CPU; the boot apps keep running."""
    units = [a['unit'] for a in APPS if clearable(a)]
    states = unit_states(units, run)
    failed = False
    for unit in units:
        if states.get(unit) in ('active', 'activating'):
            error = _systemctl('stop', unit, run)
            if error:
                log.warning('Stopping %s: %s', unit, error)
                failed = True
    # The tiles show the result; only a failure has words.
    return (False, 'Could not stop the apps.') if failed else (True, '')


def _systemctl(verb: str, unit: str, run: Callable[..., Any]) -> str:
    """Run systemctl without a password prompt; return '' or a short error."""
    try:
        r = run(
            ['systemctl', '--no-ask-password', verb, unit],
            capture_output=True,
            text=True,
            timeout=SYSTEMCTL_TIMEOUT_SEC,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return str(exc)
    if r.returncode == 0:
        return ''
    if 'auth' in (r.stderr or '').lower():
        return f'No permission to {verb} {unit}. Run scripts/setup_user_env.sh.'
    return (r.stderr or '').strip().splitlines()[-1] if r.stderr else f'{verb} failed'


def app_ready(port: int, timeout: float = READY_TIMEOUT_SEC) -> bool:
    """Return True once the app's web server answers on localhost."""
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=timeout)
    try:
        conn.request('GET', '/')
        conn.getresponse().read(0)
        return True
    except (OSError, http.client.HTTPException):
        return False
    finally:
        conn.close()


def activate(target: str, run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """Make `target` the one running exclusive app, or stop them all for 'none'."""
    labs = {a['id']: a['unit'] for a in APPS if a['exclusive']}
    if target != 'none' and target not in labs:
        return False, RELOAD
    names = {a['id']: a['name'] for a in APPS}
    states = unit_states(list(labs.values()), run)

    for lab_id, unit in labs.items():
        if lab_id != target and states.get(unit) in ('active', 'activating'):
            error = _systemctl('stop', unit, run)
            if error:
                log.warning('Stopping %s: %s', unit, error)
                return False, f'Could not stop {names[lab_id]}.'
    if target == 'none':
        return True, 'Lab dashboards stopped.'
    if states.get(labs[target]) not in ('active', 'activating'):
        error = _systemctl('start', labs[target], run)
        if error:
            log.warning('Starting %s: %s', labs[target], error)
            return False, f'Could not start {names[target]}.'
    return True, f'{names[target]} active.'


def last_run(path: Path | None = None) -> dict[str, str]:
    """Return the mode and map of the last autonomy run from its mode file, or {}."""
    from map_control import read_mode_file

    values = read_mode_file(path)
    mode, name = values.get('AUTONOMY_MODE', ''), values.get('AUTONOMY_MAP', '')
    if mode not in ('mapping', 'localization') or not name:
        return {}
    return {'mode': mode, 'map': name}


def feature_list(
    states: dict[str, str],
    wanted: dict[str, bool],
    running: dict[str, bool],
    busy: bool,
    last: dict[str, str],
) -> list[dict[str, Any]]:
    """Return one tile per feature with its state: active, activating, or inactive."""
    teleop = states.get(TELEOP_UNIT, 'unknown')
    out = []
    for item in FEATURES:
        if item['id'] == 'autonomy':
            state = states.get(AUTONOMY_UNIT, 'unknown')
            out.append({**item, 'state': state, 'last': last})
            continue
        on = teleop == 'active' and running[item['id']]
        pending = (
            busy
            or teleop in ('activating', 'reloading')
            or (teleop == 'active' and running[item['id']] != wanted[item['id']])
        )
        state = 'activating' if pending else ('active' if on else 'inactive')
        out.append({**item, 'state': state, 'wanted': wanted[item['id']]})
    return out


def map_tool(*argv: str, run: Callable[..., Any] = subprocess.run) -> tuple[int, str]:
    """Run `racecar map ARGV`; return its exit code and last output line."""
    try:
        r = run(
            [*MAP_TOOL, *argv],
            capture_output=True,
            text=True,
            timeout=MAP_TOOL_TIMEOUT_SEC,
            stdin=subprocess.DEVNULL,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 1, str(exc)
    lines = [line for line in (r.stdout + r.stderr).splitlines() if line.strip()]
    return r.returncode, lines[-1] if lines else ''


FEATURE_WORDS = {'camera': 'the camera', 'detections': 'detections'}


def feature_failure(name: str, on: bool) -> str:
    """Return the line shown when turning feature `name` on or off fails."""
    return f'Could not turn {"on" if on else "off"} {FEATURE_WORDS.get(name, name)}.'


def apply_features(
    values: dict[str, bool],
    run: Callable[..., Any] = subprocess.run,
    sleep: Callable[[float], None] = time.sleep,
    failure: str = 'Could not restart teleop.',
) -> str:
    """
    Restart teleop with `values`; a running autonomy run is stopped first and resumed after.

    Return '' when it worked (the tiles show it), else the line for the page.

    Stopping it first lets a localization run start again from the car's last
    pose rather than from where that run began.
    """
    features.write(values)
    resume = unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in ('active', 'activating')
    if resume:
        code, line = map_tool('stop', run=run)
        if code != 0:
            log.warning('Stopping autonomy: %s', line)
            return 'Could not stop autonomy.'
    error = _systemctl('restart', TELEOP_UNIT, run)
    if error:
        log.warning('Restarting teleop: %s', error)
        return failure
    if resume:
        sleep(TELEOP_SETTLE_SEC)
        code, line = map_tool('resume', run=run)
        if code != 0:
            log.warning('Resuming autonomy: %s', line)
            return 'Could not resume autonomy.'
    return ''


def autonomy_action(action: str, run: Callable[..., Any] = subprocess.run) -> str:
    """Resume, stop, or save and stop autonomy; return '' when it worked, else the line to show."""
    if action == 'resume':
        code, line = map_tool('resume', run=run)
        if code != 0:
            log.warning('Resuming autonomy: %s', line)
            return 'Could not resume autonomy.'
        return ''
    if action not in ('stop', 'save-stop'):
        raise ValueError(f'unknown autonomy action {action!r}')
    for step in ('save', 'stop') if action == 'save-stop' else ('stop',):
        code, line = map_tool(step, run=run)
        if code != 0:
            log.warning('Autonomy %s: %s', step, line)
            return 'Could not stop autonomy.'
    return ''


class FeatureJob:
    """One feature change at a time, in a thread; its message is shown on the page."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.busy = False
        self.message = ''

    def start(self, work: Callable[[], str], failure: str) -> bool:
        """Run `work` in a thread; it returns '' or the line to show, `failure` if it raises."""
        with self._lock:
            if self.busy:
                return False
            self.busy, self.message = True, ''
        threading.Thread(target=self._run, args=(work, failure), daemon=True).start()
        return True

    def _run(self, work: Callable[[], str], failure: str) -> None:
        try:
            message = work()
        except Exception:  # noqa: BLE001  the page shows `failure`, the log the cause
            log.exception('feature change failed')
            message = failure
        log.info('features: %s', message or 'done')
        with self._lock:
            self.busy, self.message = False, message

    def state(self) -> dict[str, Any]:
        with self._lock:
            return {'busy': self.busy, 'message': self.message}


_features_job = FeatureJob()


def features_view() -> dict[str, Any]:
    job = _features_job.state()
    items = feature_list(
        unit_states([TELEOP_UNIT, AUTONOMY_UNIT]),
        features.read(),
        features.running(),
        job['busy'],
        last_run(),
    )
    return {'items': items, 'job': job}


def change_feature(name: str, on: bool, action: str = '') -> tuple[bool, str]:
    """Start a feature change in the background; return whether it started."""
    if name == 'autonomy':
        if action not in ('resume', 'stop', 'save-stop'):
            return False, RELOAD
        verb = 'resume' if action == 'resume' else 'stop'
        failure = f'Could not {verb} autonomy.'
        work: Callable[[], str] = lambda: autonomy_action(action)  # noqa: E731
    else:
        try:
            values = features.change(features.read(), name, on)
        except ValueError:
            return False, RELOAD
        failure = feature_failure(name, on)
        work = lambda: apply_features(values, failure=failure)  # noqa: E731
    if not _features_job.start(work, failure):
        return False, 'Another change is running.'
    # The tiles gray out while it runs; only a failure has words.
    return True, ''


def _refresh_apps() -> None:
    apps = app_list(unit_states(_app_units()))
    with _status_lock:
        _latest_status['apps'] = apps


_view = webui.IdleGate(VIEW_IDLE_SEC)
_wake = threading.Event()


def note_view() -> bool:
    """Record a page request; return True when monitoring was idle until now."""
    viewing()
    opened = _view.touch()
    if opened:
        _wake.set()
    return opened


def viewing() -> bool:
    return _view.check()


def _monitor_loop() -> None:
    """Background thread that refreshes the cached status snapshot while a page polls."""
    last_system_health = 0.0
    slow_health = _collect_system_health()
    last_network = 0.0
    network: list[dict[str, str]] = []
    while _monitor_running:
        try:
            sample_system(time.time())
            if not viewing():
                if _sampler is not None and _sampler.attached_at is not None:
                    _sampler.detach_subscriptions()
                    log.info('No page open; rate sampling stopped')
                _wake.wait(MONITOR_PERIOD_SEC)
                _wake.clear()
                continue
            # Publishers can appear after the dashboard starts, so retry the
            # topic-to-type lookup each tick.
            if _sampler is not None:
                _sampler.attach_subscriptions()

            topics = _get_topic_list()
            nodes = _get_node_list()

            watchdog = read_watchdog_state()
            watched = (
                (watchdog or {}).get('nodes', {}) if not (watchdog or {}).get('stale') else {}
            )
            node_status = {}
            for name, cfg in MONITORED.items():
                if cfg.get('publisher'):
                    # pit_node subscribes, so the topic exists without a driver.
                    present = (
                        _sampler is not None and _sampler.count_publishers(str(cfg['topic'])) > 0
                    )
                else:
                    present = cfg['topic'] in topics
                if present:
                    status = 'healthy'
                elif cfg['supervised']:
                    status = 'dead'
                else:
                    status = 'unsupervised'
                status, detail = watchdog_view(status, watched.get(name))
                node_status[name] = {
                    'label': cfg['label'],
                    'topic': cfg['topic'],
                    'alive': present,
                    'supervised': cfg['supervised'],
                    'status': status,
                    'detail': detail,
                }

            rates: dict[str, dict[str, Any]] = {}
            warming = _sampler is not None and _sampler.warming()
            for topic in DISPLAY_RATE_TOPICS:
                hz = _measure_hz(topic)
                if warming and hz is None and topic not in DIAGNOSTIC_RATE_NAMES.values():
                    rates[topic] = {'hz': None, 'stale': False, 'warming': True}
                else:
                    rates[topic] = {'hz': hz, 'stale': hz is None or hz < 0.5}

            now = time.monotonic()
            if now - last_network >= NETWORK_REFRESH_SEC:
                network = network_view()
                last_network = now
            if now - last_system_health >= SYSTEM_HEALTH_REFRESH_SEC:
                slow_health = _collect_system_health()
                last_system_health = now
            _ext5v.sample()
            system_health = {
                **slow_health,
                'power': power_view(
                    *_ext5v.take(), _read_throttled()[0], _read_under_voltage_alarm()
                ),
                'link': link_view(*(_sampler.link() if _sampler else (None, None, None))),
                'firmware': firmware_view(*(_sampler.firmware() if _sampler else (None, None))),
                'stall': stall_view(*(_sampler.stall() if _sampler else (None, None))),
            }

            snapshot = {
                'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
                'nodes': node_status,
                'node_list': nodes,
                'topic_list': topics,
                'rates': rates,
                'system_health': system_health,
                'watchdog_log': _read_watchdog_tail(),
                'log_dir': str(fileio.latest_log_dir()),
                'autonomy': autonomy_view(*(_sampler.autonomy() if _sampler else (None, None))),
                'apps': app_list(unit_states(_app_units())),
                'battery': current_battery(),
                'network': network,
                'host': socket.gethostname(),
            }

            with _status_lock:
                _latest_status.update(snapshot)

        except Exception:  # noqa: BLE001
            log.exception('Error in monitor loop')

        _wake.wait(MONITOR_PERIOD_SEC)
        _wake.clear()


def get_status() -> dict[str, Any]:
    """Return the most recent status snapshot (non-blocking)."""
    with _status_lock:
        return dict(_latest_status)


# ---------------------------------------------------------------------------
# HTTP handler; the page is scripts/dashboard.html
# ---------------------------------------------------------------------------

_HTML_PATH = Path(__file__).resolve().parent / 'dashboard.html'
_CONNECTIONS_PATH = Path(__file__).resolve().parent / 'connections.html'
_net_jobs = netconfig.Jobs()
_LAUNCH_PATH = Path(__file__).resolve().parent / 'dashboard_launch.html'


class DashboardHandler(webui.AppHandler):
    """Serve GET / (HTML) and GET /api/status (JSON snapshot)."""

    def do_GET(self) -> None:
        if self.serve_asset():
            return
        url = urlparse(self.path)
        query = parse_qs(url.query)
        if url.path == '/':
            self.page(_HTML_PATH)
        elif url.path == '/launch':
            self.page(_LAUNCH_PATH)
        elif url.path == '/connections':
            self.page(_CONNECTIONS_PATH)
        elif url.path == '/api/connections':
            rescan = query.get('rescan', [''])[0] == '1'
            view = netconfig.view(self.client_ip(), rescan=rescan)
            self.send_json({**view, 'job': _net_jobs.view()}, 200)
        elif url.path == '/api/connections/job':
            self.send_json(_net_jobs.view(), 200)
        elif url.path == '/api/status':
            if note_view():
                # The cached snapshot may be minutes old; refresh what is cheap.
                _refresh_apps()
            if query.get('refresh') == ['1']:
                _refresh_apps()
            self.send_json(
                {
                    **get_status(),
                    'battery': current_battery(),
                    'clock': clock_view(time.time()),
                    'override': _override.view(time.monotonic()),
                    'features': features_view(),
                    'setup': setup_view(),
                },
            )
        elif url.path == '/api/features':
            # For Car Follow's Detections button; does not start the monitor.
            self.send_json(features_view())
        elif url.path == '/api/battery':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json({'battery': current_battery()}, 200, cors)
        elif url.path == '/api/driver':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json({'driver': driver_view()}, 200, cors)
        elif url.path == '/api/recording':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json({'recording': recording_banner()}, 200, cors)
        elif url.path == '/api/stall':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json(
                {'stall': stall_banner(*(_sampler.stall() if _sampler else (None, None)))},
                200,
                cors,
            )
        elif url.path == '/api/about':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json(
                about_view(*(_sampler.firmware() if _sampler else (None, None))), 200, cors
            )
        elif url.path == '/api/history':
            now = time.time()
            self.send_json(
                {
                    'now': now,
                    'window_sec': BATTERY_WINDOW_SEC,
                    'battery': _battery.buckets(now),
                    'system': _system.buckets(now),
                },
            )
        elif url.path == '/api/overview':
            if _overview is None:
                self.send_json({}, 503)
            else:
                _overview.touch()
                self.send_json(_overview.state(), 200)
        elif url.path in ('/api/overview/color.jpg', '/api/overview/depth.jpg'):
            name = url.path.rsplit('/', 1)[1].split('.')[0]
            self._camera(name)
        elif url.path == '/api/camera.jpg':
            # The camera panel of the Mapper and the Planner.
            self._camera('color', panel=True)
        elif url.path == '/api/ready':
            app = next((a for a in APPS if a['id'] == query.get('app', [''])[0]), None)
            if app is None:
                self.send_json({'ready': False}, 404)
            else:
                self.send_json({'ready': app_ready(app['port']), 'port': app['port']}, 200)
        else:
            self.send_error(404)

    def do_POST(self) -> None:  # noqa: N802
        if not may_post(self.path, self.headers.get('Origin'), self.headers.get('Host')):
            self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
            return
        if self.path == '/api/clear-apps':
            ok, message = clear_apps()
            _refresh_apps()
            log.info('clear apps: %s', message)
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        if self.path == '/api/clear-log':
            ok, message = clear_watchdog_log()
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        if self.path in ('/api/shutdown', '/api/battery/cancel'):
            if not page_origin(self.headers.get('Origin'), self.headers.get('Host')):
                self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
                return
            if self.path == '/api/battery/cancel':
                if _sampler is not None:
                    _sampler.cancel_shutdown()
                log.warning('Shutdown cancel requested from %s', self.client_ip())
                self.send_json({'ok': True, 'message': 'Shutdown canceled.'}, 200)
                return
            log.warning('Shut down requested from %s', self.client_ip())
            self.send_json({'ok': True, 'message': FINAL_MESSAGE}, 200)
            threading.Thread(target=turn_off, daemon=True).start()
            return
        if self.path == '/api/connections':
            self._connections()
            return
        if self.path == '/api/connections/ping':
            if not page_origin(self.headers.get('Origin'), self.headers.get('Host')):
                self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
                return
            self.send_json(netconfig.ping_test(), 200)
            return
        if self.path not in ('/api/open', '/api/override', '/api/feature', '/api/clear-app'):
            self.send_error(404)
            return
        try:
            body = self.read_json()
            target = str(body.get('app', ''))
            action = str(body.get('action', ''))
            feature, on = str(body.get('feature', '')), bool(body.get('on'))
        except (ValueError, AttributeError):
            target = action = feature = ''
            on = False
        if self.path == '/api/feature':
            ok, message = change_feature(feature, on, action)
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        if self.path == '/api/override':
            self._override(action)
            return
        clear = self.path == '/api/clear-app'
        ok, message = clear_app(target) if clear else open_app(target)
        _refresh_apps()
        log.info('%s %s: %s', 'clear' if clear else 'open', target, message)
        self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)

    def _camera(self, name: str, panel: bool = False) -> None:
        frame = None
        if _overview is not None:
            _overview.touch_camera(name)
            frame = _overview.panel_jpeg() if panel else _overview.jpeg(name)
        if frame is None:
            self.send_error(404)
        else:
            self.send(200, frame, 'image/jpeg', cache='no-store')

    def _connections(self) -> None:
        if not page_origin(self.headers.get('Origin'), self.headers.get('Host')):
            self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
            return
        try:
            body = self.read_json()
            action = str(body.get('action', ''))
        except (ValueError, AttributeError):
            self.send_json({'ok': False, 'message': RELOAD}, 400)
            return
        if action == 'names':
            self._device_names(body.get('names'))
            return
        job = connection_job(action, body)
        if isinstance(job, str):
            self.send_json({'ok': False, 'message': job}, 400)
            return
        target, failure = job
        if not _net_jobs.start(action, target, failure):
            self.send_json({'ok': False, 'message': 'Another change is running.'}, 409)
            return
        # Names only; passwords are never logged.
        log.info('Connections %s from %s', action, self.client_ip())
        self.send_json({'ok': True, 'job': _net_jobs.view()}, 202)

    def _device_names(self, names: Any) -> None:
        if not isinstance(names, dict) or not all(isinstance(v, str) for v in names.values()):
            self.send_json({'ok': False, 'message': RELOAD}, 400)
            return
        try:
            netconfig.save_names(names)
        except ValueError:
            self.send_json({'ok': False, 'message': RELOAD}, 400)
            return
        except OSError:
            log.exception('Saving device names failed')
            self.send_json({'ok': False, 'message': 'Could not save the names.'}, 500)
            return
        self.send_json({'ok': True}, 200)

    def _override(self, action: str) -> None:
        now = time.monotonic()
        origin = override_origin(self.headers.get('Origin'), self.headers.get('Host'))
        cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
        if action == 'start':
            _override.start(now)
            log.warning('Safety override turned on from %s', self.client_ip())
        elif action == 'keep':
            _override.keep(now)
        elif action == 'stop':
            if _override.number:
                log.info('Safety override turned off')
            _override.stop()
        else:
            self.send_json({'ok': False, 'message': 'Unknown action.'}, 400, cors)
            return
        self.send_json({'ok': True, **_override.view(now)}, 200, cors)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def main() -> None:
    global _monitor_running, _sampler, _overview

    logdir = fileio.latest_log_dir()
    handlers: list[logging.Handler] = [logging.StreamHandler(sys.stderr)]
    try:
        if logdir.exists():
            handlers.append(logging.FileHandler(logdir / 'dashboard.log'))
    except OSError:
        pass

    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s [%(levelname)s] %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
        handlers=handlers,
    )

    rclpy.init()
    sampler = _RateSampler(RATE_TOPICS)
    _sampler = sampler
    from overview import Overview

    _overview = Overview(sampler)

    monitor = threading.Thread(target=_monitor_loop, daemon=True)
    monitor.start()
    threading.Thread(target=_ext5v_loop, daemon=True).start()
    log.info('Background monitor started')

    def stop() -> None:
        global _monitor_running
        log.info('Stopping')
        _monitor_running = False

    def cleanup() -> None:
        global _monitor_running
        _monitor_running = False
        monitor.join(timeout=5)
        webui.ros_shutdown()
        log.info('Dashboard stopped')

    log.info('Dashboard listening on http://0.0.0.0:%d', PORT)
    # The executor spins once at a time: subscriptions are created and
    # destroyed from other threads (rates while a page is open, Overview
    # frames), and a destroy that lands while it builds its wait set raises
    # once; the next spin rebuilds the set without it.
    webui.serve(
        PORT, DashboardHandler, spin=webui.ros_spinner(sampler), on_stop=stop, cleanup=cleanup
    )


if __name__ == '__main__':
    main()
