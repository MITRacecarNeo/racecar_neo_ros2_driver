#!/usr/bin/env python3
"""
RACECAR Neo camera label dashboard: collect pictures, label them, download a YOLO dataset.

Port 8085 (stdlib HTTP + rclpy):
  Collect: Capture saves the current camera frame to the chosen dataset.
  Label:   open a picture, draw boxes, save. An unlabeled picture moves from
           unlabeled/ to images/, with a YOLO label file in labels/
           (class_id cx cy w h, normalized); classes.txt stays in sync.
  Train:   /dataset.zip downloads one dataset's labeled pictures; the page
           links the training notebook (camlabel.yaml), which runs off the car.

Everything is under datasets/camlabel in the data root. That folder is itself
the Unsorted dataset (named '' in the requests); each other dataset is a
folder in it with the same layout, so any of them trains on its own.

camlabel.yaml sets the live-preview resolution sent to the browser. Saved
pictures are always the full camera frame. Thumbnails, immutable addresses
with long browser caching, and one combined /info endpoint keep the
many-cars-one-room WiFi load low.
"""

import os
from pathlib import Path
import re
import sys
import tempfile
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse
import zipfile

import cv2
import numpy as np
from racecar_neo_ros2_driver import apps, data_root, imaging
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import yaml

PORT = apps.port('camlabel')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import webui  # noqa: E402, I100

# Pictures live under the data root (data_root.py), outside the code tree, so
# reinstalling or re-cloning never touches them.
ROOT = data_root.current()[0] / 'datasets' / 'camlabel'
UNLABELED, IMAGES, LABELS = 'unlabeled', 'images', 'labels'
PARTS = (UNLABELED, IMAGES, LABELS)
UNSORTED = ''  # the dataset ROOT itself is
RESERVED = (*PARTS, 'unsorted')
VALID_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,39}')
PICTURE_ID = re.compile(r'(u|img)(\d+)')

CACHE_FOREVER = 'max-age=31536000, immutable'

_lock = threading.Lock()  # latest frame
_fs_lock = threading.Lock()  # every read and change of the datasets
_live = b''
_preview = b''
_cam_res = [0, 0]
_thumbs: dict[str, bytes] = {}
_box_counts: dict[str, int] = {}

_cfg: dict[str, Any] = {'preview_width': 320, 'preview_quality': 45, 'notebook': ''}
try:
    _cfg.update(yaml.safe_load((BASE / 'camlabel.yaml').read_text()) or {})
except OSError:
    pass


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__('camlabel')
        self.create_subscription(Image, '/camera/color', self._cb, qos_profile_sensor_data)

    def _cb(self, msg: Image) -> None:
        global _live, _preview, _cam_res
        arr = imaging.bgr(msg)
        if arr is None:
            return
        # A JPEG frame is saved as it came; a raw one is encoded once.
        data = bytes(msg.data) if msg.encoding == 'jpeg' else imaging.jpeg(arr, 95)
        h, w = arr.shape[:2]
        res = [w, h]
        prev = imaging.jpeg(
            imaging.fit_width(arr, int(_cfg['preview_width'])), _cfg['preview_quality']
        )
        with _lock:
            _live = data
            _preview = prev
            _cam_res = res


class Refused(Exception):
    """A request the car does not carry out; the text goes to the page."""


# -- datasets; callers hold _fs_lock --


def dataset_names() -> list[str]:
    """Return the datasets' names, Unsorted ('') first."""
    found = [
        d.name
        for d in ROOT.iterdir()
        if d.is_dir() and VALID_NAME.fullmatch(d.name) and d.name.lower() not in RESERVED
    ]
    return [UNSORTED, *sorted(found, key=str.lower)]


def folder(name: Any) -> Path:
    """Return a dataset's folder; only an existing dataset's name passes."""
    if name not in dataset_names():
        raise Refused('The dataset is no longer on the car.')
    return ROOT / name if name else ROOT


def _make(path: Path) -> None:
    for part in PARTS:
        (path / part).mkdir(parents=True, exist_ok=True)


def new_name(wanted: Any, current: str | None = None) -> str:
    """Return a valid, unused dataset name; `current` is the one being renamed."""
    name = ' '.join(str(wanted or '').split())
    if not VALID_NAME.fullmatch(name):
        raise Refused('Use 1 to 40 letters, digits, spaces, - or _. Start with a letter or digit.')
    taken = {n.lower() for n in dataset_names() if n != current}
    if name.lower() in taken or name.lower() in RESERVED or (ROOT / name.lower()).is_file():
        raise Refused(f'{name} is already in use.')
    return name


def create_dataset(wanted: Any) -> str:
    name = new_name(wanted)
    _make(ROOT / name)
    return name


def rename_dataset(name: Any, wanted: Any) -> str:
    source = folder(name)
    if not name:
        raise Refused('Unsorted keeps its name.')
    new = new_name(wanted, current=name)
    if new != name:
        source.rename(ROOT / new)
    return new


def delete_dataset(name: Any) -> None:
    """Delete a dataset's own files one by one; refuse when it holds anything else."""
    path = folder(name)
    if not name:
        raise Refused('Unsorted cannot be deleted.')
    files = [path / 'classes.txt'] if (path / 'classes.txt').is_file() else []
    for part, pattern in ((UNLABELED, 'u*.jpg'), (IMAGES, 'img*.jpg'), (LABELS, 'img*.txt')):
        files += (path / part).glob(pattern)
    known = {*files, *(path / part for part in PARTS)}
    if any(f not in known for f in path.rglob('*')):
        raise Refused('The dataset holds files Camera Label did not make.')
    for f in files:
        f.unlink()
    for part in PARTS:
        if (path / part).is_dir():
            (path / part).rmdir()
    path.rmdir()


def classes(path: Path) -> list[str]:
    f = path / 'classes.txt'
    return f.read_text().splitlines() if f.is_file() else []


def _class_id(path: Path, name: str) -> int:
    """Index of name in the dataset's classes.txt, appending it if new."""
    names = classes(path)
    if name not in names:
        names.append(name)
        (path / 'classes.txt').write_text('\n'.join(names) + '\n')
    return names.index(name)


# -- pictures; callers hold _fs_lock --


def _numbers(where: Path, stem: str) -> list[int]:
    found = (PICTURE_ID.fullmatch(f.stem) for f in where.glob(f'{stem}*.jpg'))
    return sorted(int(m[2]) for m in found if m)


def picture(path: Path, pid: Any) -> Path:
    """Return the file of picture `pid` (u7 or img7) in a dataset's folder."""
    m = PICTURE_ID.fullmatch(str(pid))
    f = path / (UNLABELED if m and m[1] == 'u' else IMAGES) / f'{pid}.jpg'
    if m is None or not f.is_file():
        raise Refused('The picture is no longer on the car.')
    return f


def _label_file(path: Path, pid: str) -> Path:
    return path / LABELS / f'{pid}.txt'


def _next_unlabeled_number() -> int:
    """
    Return the next unlabeled number, counted over all datasets and never reused.

    An unlabeled picture keeps its name when it moves to another dataset.
    """
    f = ROOT / 'ucounter'
    n = int(f.read_text()) if f.exists() else 0
    used = [
        i for name in dataset_names() for i in _numbers(ROOT / name / UNLABELED, 'u')[-1:]
    ]  # fmt: skip
    n = max([n, *used]) + 1
    f.write_text(str(n))
    return n


def _next_labeled(path: Path) -> str:
    return f'img{max(_numbers(path / IMAGES, "img"), default=0) + 1}'


def boxes(path: Path, pid: str) -> list[dict[str, Any]]:
    """Return a labeled picture's boxes with their class names."""
    f, names, out = _label_file(path, pid), classes(path), []
    for line in f.read_text().splitlines() if f.is_file() else []:
        i, *place = line.split()
        name = names[int(i)] if int(i) < len(names) else i
        out.append(
            {'cls': name, **dict(zip(('cx', 'cy', 'w', 'h'), map(float, place), strict=True))}
        )
    return out


def _box_count(path: Path, pid: str) -> int:
    f = _label_file(path, pid)
    if not f.is_file():
        return 0
    key = f'{f}:{f.stat().st_mtime_ns}'
    if key not in _box_counts:
        if len(_box_counts) > 5000:
            _box_counts.clear()
        _box_counts[key] = len(f.read_text().splitlines())
    return _box_counts[key]


def pictures(path: Path) -> list[dict[str, Any]]:
    """
    Return a dataset's pictures, newest first; `boxes` is None on an unlabeled one.

    `v` is the file's time, kept through labeling and moves: it orders the
    list, and an address with it never shows an older picture of that name.
    """
    out = []
    for part, stem in ((UNLABELED, 'u'), (IMAGES, 'img')):
        for n in _numbers(path / part, stem):
            pid = f'{stem}{n}'
            v = (path / part / f'{pid}.jpg').stat().st_mtime_ns
            out.append(
                {'id': pid, 'v': str(v), 'boxes': None if stem == 'u' else _box_count(path, pid)}
            )
    return sorted(out, key=lambda p: int(p['v']), reverse=True)


def _write_labels(path: Path, pid: str, found: list[dict[str, Any]]) -> None:
    names = [' '.join(str(b['cls']).split()) for b in found]
    if not all(names):
        raise Refused('A box has no class name.')
    lines = []
    for name, b in zip(names, found, strict=True):
        place = ' '.join(f'{max(0.0, min(1.0, float(b[k]))):.6f}' for k in ('cx', 'cy', 'w', 'h'))
        lines.append(f'{_class_id(path, name)} {place}\n')
    _label_file(path, pid).write_text(''.join(lines))


def save_labels(path: Path, pid: str, found: list[dict[str, Any]]) -> str:
    """Write a picture's boxes; an unlabeled one becomes labeled. Return its id."""
    source = picture(path, pid)
    _make(path)
    new = _next_labeled(path) if pid.startswith('u') else pid
    # Labels first: a labeled picture without them would count as one with no objects.
    _write_labels(path, new, found)
    if new != pid:
        source.rename(path / IMAGES / f'{new}.jpg')
    return new


def move(source: Path, target: Path, pid: str) -> None:
    """Move a picture with its labels; class numbers are rewritten for the target."""
    f = picture(source, pid)
    if source == target:
        return
    _make(target)
    if pid.startswith('u'):
        f.rename(target / UNLABELED / f.name)
        return
    new = _next_labeled(target)
    _write_labels(target, new, boxes(source, pid))
    f.rename(target / IMAGES / f'{new}.jpg')
    _label_file(source, pid).unlink(missing_ok=True)


def delete(path: Path, pid: str) -> None:
    picture(path, pid).unlink()
    if not pid.startswith('u'):
        _label_file(path, pid).unlink(missing_ok=True)


def snap(path: Path, data: bytes) -> str:
    _make(path)
    pid = f'u{_next_unlabeled_number()}'
    f = path / UNLABELED / f'{pid}.jpg'
    f.write_bytes(data)
    # The file system's own clock moves in steps of milliseconds: two pictures could tie.
    now = time.time_ns()
    os.utime(f, ns=(now, now))
    return pid


def _thumb(path: Path) -> bytes:
    """Return a 240-wide JPEG thumbnail, cached in memory."""
    key = f'{path}:{path.stat().st_mtime_ns}'
    t = _thumbs.get(key)
    if t is None:
        arr = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        if arr is None:
            return b''
        t = imaging.jpeg(imaging.fit_width(arr, 240), 55)
        if len(_thumbs) > 600:
            _thumbs.clear()
        _thumbs[key] = t
    return t


def zip_name(name: str) -> str:
    return f'camlabel_{name.replace(" ", "_") or "dataset"}.zip'


def write_dataset(path: Path, target: Path) -> None:
    """Write the training set as a ZIP file; a picture without boxes keeps its empty label file."""
    with zipfile.ZipFile(target, 'w') as z:  # stored: a JPEG does not compress further
        f = path / 'classes.txt'
        z.writestr('classes.txt', f.read_text() if f.is_file() else '')
        for n in _numbers(path / IMAGES, 'img'):
            z.write(path / IMAGES / f'img{n}.jpg', f'images/img{n}.jpg')
            label = _label_file(path, f'img{n}')
            z.writestr(f'labels/img{n}.txt', label.read_text() if label.is_file() else '')


def info(name: str) -> dict[str, Any]:
    """Return everything the page lists, for the open dataset; Unsorted when it is gone."""
    with _lock:
        res = list(_cam_res)
    with _fs_lock:
        names = dataset_names()
        name = name if name in names else UNSORTED
        path = folder(name)
        counts = [
            {
                'name': n,
                'unlabeled': len(_numbers(ROOT / n / UNLABELED, 'u')),
                'labeled': len(_numbers(ROOT / n / IMAGES, 'img')),
            }
            for n in names
        ]
        return {
            'cam': res,
            'notebook': str(_cfg['notebook'] or ''),
            'datasets': counts,
            'open': name,
            'classes': classes(path),
            'pictures': pictures(path),
        }


class Handler(webui.AppHandler):
    def do_GET(self) -> None:
        if self.serve_asset():
            return
        url = urlparse(self.path)
        query = {k: v[0] for k, v in parse_qs(url.query).items()}
        name, pid = query.get('dataset', UNSORTED), query.get('id', '')
        try:
            if url.path == '/':
                self.page(BASE / 'camlabel.html')
            elif url.path == '/frame':
                with _lock:
                    data = _preview
                if data:
                    self.send(200, data, 'image/jpeg', cache='no-store')
                else:
                    self.send_error(503)
            elif url.path == '/info':
                self.send_json(info(name))
            elif url.path == '/dataset.zip':
                self._send_dataset(name)
            elif url.path in ('/picture', '/thumb'):
                with _fs_lock:
                    f = picture(folder(name), pid)
                data = _thumb(f) if url.path == '/thumb' else f.read_bytes()
                self.send(200, data, 'image/jpeg', cache=CACHE_FOREVER)
            elif url.path == '/label':
                with _fs_lock:
                    path = folder(name)
                    picture(path, pid)
                    found = boxes(path, pid)
                self.send_json({'boxes': found}, headers={'Cache-Control': 'no-store'})
            else:
                self.send_error(404)
        except (Refused, FileNotFoundError):  # moved or deleted meanwhile
            self.send_error(404)

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        try:
            with _fs_lock:
                reply = self._change(self.read_json())
        except Refused as e:
            self.send_json({'ok': False, 'message': str(e)}, 409)
        except (KeyError, TypeError, ValueError):
            self.send_json({'ok': False, 'message': 'Reload the page.'}, 400)
        except OSError as e:
            self.send_json({'ok': False, 'message': f'Could not save: {e.strerror}.'}, 500)
        else:
            if reply is None:
                self.send_error(404)
            else:
                self.send_json({'ok': True, **reply})

    def _change(self, req: dict[str, Any]) -> dict[str, Any] | None:
        """Carry out a POST; return what the page needs back, None for an unknown path."""
        if self.path == '/datasets/create':
            return {'name': create_dataset(req['name'])}
        name = req['dataset']
        if self.path == '/datasets/rename':
            return {'name': rename_dataset(name, req['name'])}
        if self.path == '/datasets/delete':
            delete_dataset(name)
            return {}
        path = folder(name)
        if self.path == '/snap':
            with _lock:
                data = _live
            if not data:
                raise Refused('No camera picture.')
            return {'id': snap(path, data)}
        if self.path == '/label':
            return {'id': save_labels(path, str(req['id']), req['boxes'])}
        if self.path in ('/move', '/delete'):
            ids = [str(i) for i in req['ids']]
            target = folder(req['to']) if self.path == '/move' else None
            for pid in ids:
                if target is None:
                    delete(path, pid)
                else:
                    move(path, target, pid)
            return {}
        return None

    def _send_dataset(self, name: str) -> None:
        """Send a dataset's labeled pictures, their labels and classes.txt as one ZIP file."""
        with tempfile.NamedTemporaryFile(dir=ROOT, prefix='.dataset-', suffix='.zip') as f:
            with _fs_lock:
                path = folder(name)
                if not _numbers(path / IMAGES, 'img'):
                    raise Refused('No labeled pictures.')
                write_dataset(path, Path(f.name))
            self.send_file(Path(f.name), 'application/zip', download=zip_name(name))


def main() -> None:
    _make(ROOT)
    rclpy.init()
    node = CameraNode()
    print(
        f'Camera label dashboard on http://0.0.0.0:{PORT} '
        f'(preview {_cfg["preview_width"]}px, pictures in {ROOT})'
    )
    webui.serve(PORT, Handler, spin=webui.ros_spinner(node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
