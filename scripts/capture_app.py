#!/usr/bin/env python3
"""
Data Capture on port 8091 (/capture/): the page form of `racecar log`.

Starts and stops recordings, picks the topics (groups and single topics),
and shows the running recording's status and per-topic counts. Every action
runs `racecar log` (racecar_log.py), so the page does nothing the CLI cannot,
and a recording started here is the same as one started there. The recording
runs in the supervisor's own session; racecar-capture.service stops only this
server (KillMode=process), so closing the app leaves a recording running.

Run by scripts/racecar-capture.service. The page is scripts/capture.html.
"""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import racecar_log  # noqa: E402, I100  sibling scripts, after the path insert
from racecar_neo_ros2_driver import apps, mission_data, record_lease  # noqa: E402
import webui  # noqa: E402

PAGE = HERE / 'capture.html'
LOG = [sys.executable, str(HERE / 'racecar_log.py')]
START_TIMEOUT_SEC = 20.0
STOP_TIMEOUT_SEC = 25.0
TOPICS_TIMEOUT_SEC = 10.0
TOPICS_CACHE_SEC = 10.0
SD_SUSTAINED_MBPS = racecar_log.SD_SUSTAINED_MBPS
NAME_MAX = 64
TEXT_MAX = 500

# Rough write rates for the topics that dominate a bag, MB/s; others are small.
TOPIC_MBPS = {
    **racecar_log.HIGH_RATE_TOPICS,
    '/camera/color/image_raw/compressed': 6.5,
    '/camera/depth/image_rect_raw/compressedDepth': 6.0,
    '/scan': 0.07,
}

MESSAGES = {
    'busy': 'Recording by {name}',
    'space': 'Not enough free space',
    'start': 'Could not start',
    'stop': 'Could not stop',
    'preset': 'Could not save the preset',
}


def port() -> int:
    return apps.port('capture')


def run_log(*args: str, timeout: float) -> tuple[int, str]:
    """Run `racecar log ARGS`; return its exit code and output."""
    try:
        done = subprocess.run(
            [*LOG, *args], capture_output=True, text=True, timeout=timeout,
            stdin=subprocess.DEVNULL,
        )  # fmt: skip
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 1, str(exc)
    return done.returncode, (done.stdout or '') + (done.stderr or '')


def groups_view() -> list[dict[str, Any]]:
    """Return every recording group with its topics and estimated MB/s."""
    config = mission_data.load_config()
    return [
        {
            'id': key,
            'name': str(g.get('name') or key),
            'kind': str(g.get('kind') or 'preset'),
            'user': bool(g.get('user')),
            'topics': [str(t) for t in g.get('topics') or []],
            'mbps': float(g.get('mbps') or 0.0),
        }
        for key, g in config['groups'].items()
    ]


def bag_root() -> Path:
    return racecar_log.resolve_log_root(racecar_log.load_config().get('DIR'))


def space_view(root: Path) -> dict[str, Any]:
    """Return free space on the bag drive and whether it is low or on the SD card."""
    try:
        usage = shutil.disk_usage(root if root.exists() else root.parent)
    except OSError:
        return {'free_bytes': None, 'low': False, 'sd': False}
    used = (usage.total - usage.free) / usage.total if usage.total else 0.0
    low = used >= racecar_log.WARN_USED or usage.free < racecar_log.WARN_FREE_BYTES
    return {'free_bytes': usage.free, 'low': low, 'sd': racecar_log.root_is_sd(root)}


def recording_view() -> dict[str, Any] | None:
    """Return the running recording's status record, or the lease holder's name alone."""
    state = racecar_log.active_state()
    if state is not None:
        record = racecar_log.status_record(state, racecar_log.min_free_bytes())
        record['topic_counts'] = racecar_log.topic_counts(state, record['elapsed_sec'])
        return record
    held = record_lease.holder()
    if held is None:
        return None
    kind, _, name = held.owner.partition(':')
    return {'recording': True, 'owner': kind, 'owner_name': held.name, 'name': name,
            'lease_only': True}  # fmt: skip


def state_view() -> dict[str, Any]:
    cfg = racecar_log.load_config()
    last = racecar_log.read_json(racecar_log.last_file())
    return {
        'recording': recording_view(),
        'last': last if last and last.get('reason') not in (None, 'stopped') else None,
        'groups': groups_view(),
        'defaults': {
            'storage': cfg.get('STORAGE', racecar_log.DEFAULT_STORAGE),
            'compression': cfg.get('COMPRESSION', 'none'),
        },
        'space': space_view(bag_root()),
        'endings': racecar_log.ENDINGS,
    }


class TopicList:
    """The car's live topics and types, from `ros2 topic list -t`, cached a few seconds."""

    def __init__(self, run: Any = subprocess.run) -> None:
        self._run = run
        self._lock = threading.Lock()
        self._at = -1e9
        self._topics: list[dict[str, Any]] = []

    def get(self) -> list[dict[str, Any]]:
        with self._lock:
            if time.monotonic() - self._at < TOPICS_CACHE_SEC:
                return self._topics
            try:
                done = self._run(
                    ['ros2', 'topic', 'list', '-t'], capture_output=True, text=True,
                    timeout=TOPICS_TIMEOUT_SEC,
                )  # fmt: skip
                text = done.stdout if done.returncode == 0 else ''
            except (OSError, subprocess.TimeoutExpired):
                text = ''
            self._topics = parse_topic_list(text)
            self._at = time.monotonic()
            return self._topics


def parse_topic_list(text: str) -> list[dict[str, Any]]:
    """Read `ros2 topic list -t` lines (`/scan [sensor_msgs/msg/LaserScan]`)."""
    out = []
    for line in text.splitlines():
        name, _, rest = line.strip().partition(' ')
        if not name.startswith('/') or name in ('/rosout', '/parameter_events'):
            continue
        kind = rest.strip().strip('[]')
        out.append({'name': name, 'type': kind, 'mbps': TOPIC_MBPS.get(name)})
    return out


def clean(text: Any, limit: int = TEXT_MAX) -> str:
    return ' '.join(str(text or '').split())[:limit]


def start_argv(body: dict[str, Any]) -> list[str]:
    """Return `racecar log start` arguments for the page's choices."""
    argv = ['start']
    name = racecar_log.sanitize_name(clean(body.get('name'), NAME_MAX)) if body.get('name') else ''
    if name:
        argv.append(name)
    argv += ['--owner', 'capture']
    groups = [str(g) for g in body.get('groups') or [] if str(g).isidentifier()]
    topics = [str(t) for t in body.get('topics') or [] if str(t).startswith('/')]
    if groups:
        argv += ['--groups', *groups]
    if topics:
        argv += ['--topics', *topics]
    for key, flag in (
        ('storage', '--storage'),
        ('compression', '--compression'),
        ('split_size', '--split-size'),
        ('split_time', '--split-time'),
        ('stop_size', '--stop-size'),
        ('stop_after', '--stop-after'),
    ):
        value = clean(body.get(key), 32)
        if value:
            argv += [flag, value]
    exclude = clean(body.get('exclude'), 200)
    if exclude:
        argv += ['--exclude', exclude]
    for key in ('notes', 'surface'):
        value = clean(body.get(key))
        if value:
            argv += [f'--{key}', value]
    return argv


def start_message(output: str) -> str:
    """Turn a refused `racecar log start` into the page's one line."""
    held = record_lease.holder()
    if 'Recording by' in output or 'already recording' in output:
        name = held.name if held is not None else 'another app'
        return MESSAGES['busy'].format(name=name)
    if 'not enough free space' in output:
        return MESSAGES['space']
    return MESSAGES['start']


class Handler(webui.AppHandler):
    cache = 'no-store'
    topics = TopicList()

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        url = urlparse(self.path)
        if url.path in ('/', '/index.html'):
            self.page(PAGE)
        elif url.path == '/api/state':
            self.send_json(state_view())
        elif url.path == '/api/topics':
            self.send_json({'topics': self.topics.get()})
        else:
            self.send(404, b'not found', 'text/plain')

    def do_POST(self) -> None:  # noqa: N802
        if self.refuse_cross_site():
            return
        try:
            body = self.read_json()
        except ValueError:
            self.send_json({'ok': False, 'message': MESSAGES['start']}, 400)
            return
        path = urlparse(self.path).path
        if path == '/api/start':
            code, out = run_log(*start_argv(body), '--force', timeout=START_TIMEOUT_SEC)
            ok = code == 0
            self.send_json({'ok': ok, 'message': '' if ok else start_message(out)})
        elif path == '/api/stop':
            ok = racecar_log.active_state() is not None
            if ok:
                code, _ = run_log('stop', timeout=STOP_TIMEOUT_SEC)
                ok = code == 0
            self.send_json({'ok': ok, 'message': '' if ok else MESSAGES['stop']})
        elif path == '/api/preset':
            name = clean(body.get('name'), mission_data.PRESET_NAME_MAX)
            topics = [str(t) for t in body.get('topics') or [] if str(t).startswith('/')]
            code, out = run_log('preset', 'save', name, *topics, timeout=10.0) if (
                name and topics) else (1, '')  # fmt: skip
            message = (
                ''
                if code == 0
                else (
                    'Name taken by a built-in group' if 'built-in' in out else MESSAGES['preset']
                )
            )
            self.send_json({'ok': code == 0, 'message': message})
        elif path == '/api/preset/delete':
            key = str(body.get('id') or '')
            ok = key.startswith(mission_data.PRESET_PREFIX)
            if ok:
                code, _ = run_log('preset', 'delete', key, timeout=10.0)
                ok = code == 0
            self.send_json({'ok': ok})
        elif path == '/api/note':
            state = racecar_log.active_state()
            fields = []
            if 'notes' in body:
                fields.append(clean(body['notes']))
            if 'surface' in body:
                fields += ['--surface', clean(body['surface'])]
            ok = state is not None and bool(fields)
            if ok:
                code, _ = run_log('note', state['name'], *fields, timeout=10.0)
                ok = code == 0
            self.send_json({'ok': ok})
        else:
            self.send(404, b'not found', 'text/plain')


def main() -> int:
    print(f'capture: http://0.0.0.0:{port()}', flush=True)
    webui.serve(port(), Handler)
    return 0


if __name__ == '__main__':
    sys.exit(main())
