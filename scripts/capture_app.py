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

import json
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bag_review  # noqa: E402, I100  sibling scripts, after the path insert
import racecar_log  # noqa: E402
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
    'topics': 'No topics left to record',
    'pattern': 'Exclude pattern not valid',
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
    if 'no topics left' in output:
        return MESSAGES['topics']
    if 'not a pattern' in output:
        return MESSAGES['pattern']
    return MESSAGES['start']


CUT_TIMEOUT_SEC = 900.0
PLOTS_DIR = 'plots'
PLOT_MAX_BYTES = 4 * 1024 * 1024
PNG_MAGIC = b'\x89PNG\r\n\x1a\n'


def plot_images(body: dict[str, Any]) -> list[tuple[str, bytes]]:
    """Return (file name, PNG bytes) for each image the page sent; odd ones are left out."""
    import base64
    import re

    out = []
    for item in body.get('images') or []:
        name = re.sub(r'[^A-Za-z0-9_-]+', '-', str(item.get('id') or '')).strip('-')[:60]
        try:
            data = base64.b64decode(str(item.get('png') or ''), validate=True)
        except ValueError:
            continue
        if name and data.startswith(PNG_MAGIC) and len(data) <= PLOT_MAX_BYTES:
            out.append((f'{name}.png', data))
    return out


BAGS_CACHE_SEC = 5.0


def find_bag(name: str) -> Path | None:
    """Return the bag folder `name` under the bag root, None for anything else."""
    return racecar_log.bag_named(str(name or ''), bag_root())


class Bags:
    """The recordings list and free space, cached a few seconds (sizes walk every folder)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._at = -1e9
        self._view: dict[str, Any] = {}
        self._rows: dict[str, tuple[float, dict[str, Any]]] = {}

    def view(self, fresh: bool = False) -> dict[str, Any]:
        with self._lock:
            if fresh or time.monotonic() - self._at > BAGS_CACHE_SEC:
                root = bag_root()
                current = racecar_log.current_bag()
                rows = [self._row(b, current) for b in racecar_log.list_bags(root)]
                self._view = {'bags': rows, 'space': self._space(root, rows)}
                self._at = time.monotonic()
            return self._view

    def _row(self, bag: Path, current: str | None) -> dict[str, Any]:
        """Return a bag's row, read again only when its folder changed (a file added or saved)."""
        stamp = bag.stat().st_mtime
        hit = self._rows.get(str(bag))
        if hit is None or hit[0] != stamp or str(bag) == current:
            hit = (stamp, racecar_log.bag_row(bag, current))
            self._rows[str(bag)] = hit
        return {**hit[1], 'recording': str(bag) == current}

    @staticmethod
    def _space(root: Path, rows: list[dict[str, Any]]) -> dict[str, Any]:
        try:
            usage = shutil.disk_usage(root)
        except OSError:
            return {'free_bytes': None, 'low': False, 'largest': []}
        used = (usage.total - usage.free) / usage.total if usage.total else 0.0
        big = sorted(rows, key=lambda r: r['size_bytes'], reverse=True)[: racecar_log.LARGEST]
        return {
            'free_bytes': usage.free,
            'total_bytes': usage.total,
            'used': used,
            'low': used >= racecar_log.WARN_USED or usage.free < racecar_log.WARN_FREE_BYTES,
            'largest': [{'name': r['name'], 'size_bytes': r['size_bytes']} for r in big],
        }


class Summaries:
    """Summaries built one at a time on a background thread; a page asks again until ready."""

    def __init__(self, build: Any = bag_review.summary) -> None:
        self._build = build
        self._lock = threading.Lock()
        self._busy: str | None = None
        self._failed: set[str] = set()

    def get(self, bag: Path) -> dict[str, Any]:
        cached = racecar_log.read_json(bag / bag_review.SUMMARY_FILE)
        if bag_review.is_fresh(bag, cached):
            return {'ready': True, 'summary': self._build(bag)}
        with self._lock:
            if str(bag) in self._failed:
                return {'ready': False, 'failed': True}
            if self._busy is None:
                self._busy = str(bag)
                threading.Thread(target=self._run, args=(bag,), daemon=True).start()
        return {'ready': False}

    def _run(self, bag: Path) -> None:
        import os

        try:
            os.nice(10)
        except OSError:
            pass
        try:
            self._build(bag)
        except Exception:  # noqa: BLE001  the page shows the failure, the server keeps running
            with self._lock:
                self._failed.add(str(bag))
        finally:
            with self._lock:
                self._busy = None


class Handler(webui.AppHandler):
    cache = 'no-store'
    max_body = 16 * 1024 * 1024  # plot images for Save all
    topics = TopicList()
    bags = Bags()
    summaries = Summaries()

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        url = urlparse(self.path)
        query = {k: v[0] for k, v in parse_qs(url.query).items()}
        if url.path in ('/', '/index.html'):
            self.page(PAGE)
        elif url.path == '/api/state':
            self.send_json(state_view())
        elif url.path == '/api/topics':
            self.send_json({'topics': self.topics.get()})
        elif url.path == '/api/bags':
            self.send_json(self.bags.view())
        elif url.path == '/api/maps':
            self.send_json({'maps': bag_review.saved_maps()})
        elif url.path in ('/api/timeline', '/api/series'):
            bag = find_bag(query.get('name', ''))
            try:
                lo, hi = float(query.get('from', '0')), float(query.get('to', '0'))
            except ValueError:
                lo = hi = 0.0
            if bag is None or not 0 <= lo < hi:
                self.send_json({'message': 'No such recording'}, 404)
            elif url.path == '/api/series':
                lines = bag_review.window_series(bag, query.get('plot', ''), lo, hi)
                self.send_json({'series': lines}, 200 if lines is not None else 404)
            else:
                self.send_json(bag_review.window_timeline(bag, lo, hi))
        elif url.path in ('/api/bag', '/api/download'):
            bag = find_bag(query.get('name', ''))
            if bag is None:
                self.send_json({'message': 'No such recording'}, 404)
            elif url.path == '/api/bag':
                self.send_json(self.summaries.get(bag))
            else:
                self._download(bag)
        elif url.path == '/api/map.png':
            found = bag_review.map_png(query.get('name', ''))
            if found is None:
                self.send(404, b'not found', 'text/plain')
            else:
                png, info = found
                self.send(200, png, 'image/png', cache='max-age=60',
                          headers={'X-Map-Info': json.dumps(info)})  # fmt: skip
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
        elif path == '/api/plots':
            self._plots(body)
        elif path in ('/api/delete', '/api/bagnote', '/api/bagmap', '/api/trim', '/api/split'):
            self._bag_action(path, body)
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

    def _bag_action(self, path: str, body: dict[str, Any]) -> None:
        bag = find_bag(body.get('name', ''))
        if bag is None:
            self.send_json({'ok': False, 'message': 'No such recording'})
            return
        if path == '/api/delete':
            argv, timeout = ['delete', bag.name, '--yes'], 30.0
        elif path == '/api/bagnote':
            argv, timeout = ['note', bag.name, clean(body.get('notes'))], 10.0
        elif path == '/api/bagmap':
            argv, timeout = ['note', bag.name, '--map', clean(body.get('map'), 64)], 10.0
        elif path == '/api/trim':
            try:
                lo, hi = float(body.get('from')), float(body.get('to'))
            except (TypeError, ValueError):
                self.send_json({'ok': False, 'message': 'Could not trim'})
                return
            argv, timeout = ['trim', bag.name, '--from', str(lo), '--to', str(hi)], CUT_TIMEOUT_SEC
        else:
            try:
                cuts = ','.join(str(float(v)) for v in body.get('at') or [])
            except (TypeError, ValueError):
                cuts = ''
            if not cuts:
                self.send_json({'ok': False, 'message': 'Could not split'})
                return
            argv, timeout = ['split', bag.name, '--at', cuts], CUT_TIMEOUT_SEC
        code, out = run_log(*argv, '--dir', str(bag.parent), timeout=timeout)
        self.bags.view(fresh=True)
        words = {'/api/delete': 'Could not delete', '/api/trim': 'Could not trim',
                 '/api/split': 'Could not split'}  # fmt: skip
        message = '' if code == 0 else words.get(path, 'Could not save')
        if code and 'is recording' in out:
            message = 'Recording now'
        self.send_json({'ok': code == 0, 'message': message})

    def _plots(self, body: dict[str, Any]) -> None:
        """Save plot images in the bag's plots/ folder, or send them back as one .zip."""
        import io
        import zipfile

        bag = find_bag(body.get('name', ''))
        images = plot_images(body)
        if bag is None or not images:
            self.send_json({'ok': False, 'message': 'Could not save'})
            return
        if body.get('keep'):
            folder = bag / PLOTS_DIR
            try:
                folder.mkdir(exist_ok=True)
                for name, data in images:
                    (folder / name).write_bytes(data)
            except OSError:
                self.send_json({'ok': False, 'message': 'Could not save'})
                return
            self.bags.view(fresh=True)
            self.send_json({'ok': True, 'saved': [f'{PLOTS_DIR}/{n}' for n, _ in images]})
            return
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, 'w', zipfile.ZIP_STORED) as zf:
            for name, data in images:
                zf.writestr(name, data)
        disposition = f'attachment; filename="{bag.name}_plots.zip"'
        self.send(
            200, buf.getvalue(), 'application/zip', headers={'Content-Disposition': disposition}
        )

    def _download(self, bag: Path) -> None:
        """Stream the data package; no length is known, so the connection closes after it."""
        try:
            data = bag_review.summary(bag)
        except bag_review.PackageError:
            self.send(404, b'Could not read this recording', 'text/plain')
            return
        if data.get('chunk_compression') in ('zstd', 'mixed'):
            self.send(409, b'zstd recordings cannot be downloaded', 'text/plain')
            return
        self.close_connection = True
        self.send_response(200)
        self.send_header('Content-Type', 'application/zip')
        self.send_header('Content-Disposition', f'attachment; filename="{bag.name}.zip"')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        try:
            bag_review.write_package(bag, self.wfile, bag_review.firmware_now())
        except (OSError, bag_review.PackageError):
            pass


def main() -> int:
    print(f'capture: http://0.0.0.0:{port()}', flush=True)
    webui.serve(port(), Handler)
    return 0


if __name__ == '__main__':
    sys.exit(main())
