#!/usr/bin/env python3
"""
Data Review on port 8092 (/review/): a recording opened, seen and cut.

The recordings list, and for one of them the map with its replay, the message
timeline, plots, sensor frames, mission, notes, trim, split, saved ranges, the
data package and delete. Reading is bag_review.py, bag_plots.py and
bag_sensors.py; every change runs `racecar log`.

Run by scripts/racecar-review.service. The page is scripts/review.html.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import threading
from typing import Any
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bag_api  # noqa: E402, I100  sibling scripts, after the path insert
import bag_review  # noqa: E402
import bag_sensors  # noqa: E402
import car_model  # noqa: E402
import racecar_log  # noqa: E402
from racecar_neo_ros2_driver import apps  # noqa: E402
import webui  # noqa: E402

PAGE = HERE / 'review.html'
CUT_TIMEOUT_SEC = 900.0
NAME_MAX = 64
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


def port() -> int:
    return apps.port('review')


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
    bags = bag_api.Bags()
    summaries = Summaries()
    frames = bag_sensors.Frames()

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        url = urlparse(self.path)
        query = {k: v[0] for k, v in parse_qs(url.query).items()}
        if url.path in ('/', '/index.html'):
            self.page(PAGE)
        elif url.path == '/api/bags':
            self.send_json(self.bags.view())
        elif url.path == '/api/car.glb':
            car_model.send(self, car_model.file_of(car_model.small_path()))
        elif url.path == '/api/maps':
            self.send_json({'maps': bag_review.saved_maps()})
        elif url.path in ('/api/frame', '/api/body'):
            bag = bag_api.find_bag(query.get('name', ''))
            try:
                t = float(query.get('t', '0'))
            except ValueError:
                t = 0.0
            if bag is None or not math.isfinite(t):
                self.send_json({'message': 'No such recording'}, 404)
            elif url.path == '/api/body':
                self.send_json({'body': bag_review.body(bag)})
            else:
                self._frame(bag, query.get('sensor', ''), t)
        elif url.path in ('/api/timeline', '/api/series', '/api/csv'):
            bag = bag_api.find_bag(query.get('name', ''))
            try:
                lo, hi = float(query.get('from', '0')), float(query.get('to', '0'))
            except ValueError:
                lo = hi = 0.0
            if bag is None or not 0 <= lo < hi < math.inf:
                self.send_json({'message': 'No such recording'}, 404)
            elif url.path == '/api/csv':
                plot = query.get('plot', '')
                text = bag_review.plot_csv(bag, plot, lo, hi)
                if text is None:
                    self.send_json({'message': 'No such plot'}, 404)
                else:
                    name = f'attachment; filename="{bag.name}_{plot}.csv"'
                    self.send(200, text.encode(), 'text/csv; charset=utf-8',
                              headers={'Content-Disposition': name})  # fmt: skip
            elif url.path == '/api/series':
                lines = bag_review.window_series(bag, query.get('plot', ''), lo, hi)
                self.send_json({'series': lines}, 200 if lines is not None else 404)
            else:
                self.send_json(bag_review.window_timeline(bag, lo, hi))
        elif url.path in ('/api/bag', '/api/download'):
            bag = bag_api.find_bag(query.get('name', ''))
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
            self.send_json({'ok': False, 'message': 'Could not save'}, 400)
            return
        path = urlparse(self.path).path
        if path == '/api/plots':
            self._plots(body)
        elif path in ('/api/delete', '/api/bagnote', '/api/bagmap', '/api/trim', '/api/split'):
            self._bag_action(path, body)
        else:
            self.send(404, b'not found', 'text/plain')

    def _bag_action(self, path: str, body: dict[str, Any]) -> None:
        bag = bag_api.find_bag(body.get('name', ''))
        if bag is None:
            self.send_json({'ok': False, 'message': 'No such recording'})
            return
        if path == '/api/delete':
            argv, timeout = ['delete', bag.name, '--yes'], 30.0
        elif path == '/api/bagnote':
            argv, timeout = ['note', bag.name, bag_api.clean(body.get('notes'))], 10.0
        elif path == '/api/bagmap':
            argv, timeout = ['note', bag.name, '--map', bag_api.clean(body.get('map'), 64)], 10.0
        elif path == '/api/trim':
            try:
                lo, hi = float(body.get('from')), float(body.get('to'))
            except (TypeError, ValueError):
                self.send_json({'ok': False, 'message': 'Could not trim'})
                return
            argv, timeout = ['trim', bag.name, '--from', str(lo), '--to', str(hi)], CUT_TIMEOUT_SEC
            topics = [str(t) for t in body.get('topics') or [] if str(t).startswith('/')]
            if topics:
                argv += ['--topics', *topics]
            if bag_api.clean(body.get('as'), NAME_MAX):
                argv += ['--as', bag_api.clean(body.get('as'), NAME_MAX)]
        else:
            try:
                cuts = ','.join(str(float(v)) for v in body.get('at') or [])
            except (TypeError, ValueError):
                cuts = ''
            if not cuts:
                self.send_json({'ok': False, 'message': 'Could not split'})
                return
            argv, timeout = ['split', bag.name, '--at', cuts], CUT_TIMEOUT_SEC
        if path == '/api/delete':
            self.frames.forget(bag)
        code, out = bag_api.run_log(*argv, '--dir', str(bag.parent), timeout=timeout)
        self.bags.view(fresh=True)
        words = {'/api/delete': 'Could not delete', '/api/trim': 'Could not trim',
                 '/api/split': 'Could not split'}  # fmt: skip
        message = '' if code == 0 else words.get(path, 'Could not save')
        if code and 'is recording' in out:
            message = 'Stop the recording first'
        wrote = [line.split()[1] for line in out.splitlines() if line.startswith('wrote ')]
        self.send_json({'ok': code == 0, 'message': message, 'wrote': wrote})

    def _frame(self, bag: Path, key: str, t: float) -> None:
        """Send a sensor's frame at `t`: an image, or a scan's points as JSON."""
        counts = bag_review.message_counts(bag)
        topic = bag_sensors.topic_of(key, counts)
        frame = self.frames.at(bag, topic, t) if topic and key != 'imu' else None
        if frame is None:
            self.send(204 if topic else 404, b'', 'text/plain')
            return
        headers = {'X-Frame-Time': f'{frame.t:.4f}'}
        if frame.next_t is not None:
            headers['X-Next-Time'] = f'{frame.next_t:.4f}'
        msg = bag_sensors.message(frame)
        if key == 'lidar':
            laser, body = bag_review.car_geometry()
            points = bag_sensors.scan_points(msg, laser)
            self.send_json({'points': points, 'body': body}, headers=headers)
            return
        data = bag_sensors.color_jpeg(msg) if key == 'color' else bag_sensors.depth_jpeg(msg)
        if data is None:
            self.send(415, b'', 'text/plain')
        else:
            self.send(200, data, 'image/jpeg', headers=headers)

    def _plots(self, body: dict[str, Any]) -> None:
        """Save plot images in the bag's plots/ folder, or send them back as one .zip."""
        import io
        import zipfile

        bag = bag_api.find_bag(body.get('name', ''))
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
    print(f'review: http://0.0.0.0:{port()}', flush=True)
    webui.serve(port(), Handler)
    return 0


if __name__ == '__main__':
    sys.exit(main())
