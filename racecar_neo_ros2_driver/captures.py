"""
Pictures that a program takes while it drives, saved as a Camera Label dataset.

Captures encodes and saves on a thread of its own, so the drive loop never waits
for it. A picture that cannot be saved is a warning, never an error of the
program. No ROS dependency.

A lidar picture is the scan from above at a fixed scale: the car is in the
center, ahead is up, and the picture is LIDAR_WIDE_M wide.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from pathlib import Path
import queue
import shutil
import threading
from typing import Any

import cv2
import numpy as np

from racecar_neo_ros2_driver import imaging, picture_sets

JPEG_QUALITY = 95
DEPTH_FAR_M = 4.0  # the dark end of a depth picture
LIDAR_PX = 640
LIDAR_WIDE_M = 10.0
LIDAR_DOT_PX = 2
MAX_WAITING = 16  # pictures not saved yet; more are left out
MIN_FREE_BYTES = 2e9
CAR_BGR = (75, 154, 244)


def color_jpeg(frame: np.ndarray) -> bytes:
    return imaging.jpeg(frame, JPEG_QUALITY)


def depth_jpeg(msg: Any) -> bytes:
    """Return a depth message as a colored JPEG: bright is near, gray is no reading."""
    meters = imaging.depth_m(msg)
    if meters is None:
        raise ValueError('The depth format is unknown.')
    return depth_picture_jpeg(meters)


def depth_picture_jpeg(meters: np.ndarray) -> bytes:
    return imaging.jpeg(imaging.colorize_depth(meters, DEPTH_FAR_M), JPEG_QUALITY)


def lidar_picture(msg: Any, mount: Sequence[float]) -> np.ndarray:
    """Return a scan message from above; mount is the lidar's (x, y, yaw) on the car."""
    r = np.asarray(msg.ranges, dtype=np.float64)
    a = msg.angle_min + np.arange(r.size) * msg.angle_increment + mount[2]
    good = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
    x, y = r[good] * np.cos(a[good]) + mount[0], r[good] * np.sin(a[good]) + mount[1]
    k, mid = LIDAR_PX / LIDAR_WIDE_M, LIDAR_PX / 2
    out = np.zeros((LIDAR_PX, LIDAR_PX, 3), np.uint8)
    for u, v in np.rint(np.stack([mid - y * k, mid - x * k], 1)).astype(int).tolist():
        if 0 <= u < LIDAR_PX and 0 <= v < LIDAR_PX:
            cv2.circle(out, (u, v), LIDAR_DOT_PX, (255, 255, 255), -1)
    nose = [(mid, mid - 12), (mid - 7, mid + 8), (mid + 7, mid + 8)]
    cv2.fillPoly(out, [np.array(nose, np.int32)], CAR_BGR)
    return out


def lidar_jpeg(msg: Any, mount: Sequence[float]) -> bytes:
    return imaging.jpeg(lidar_picture(msg, mount), JPEG_QUALITY)


class Captures:
    """Saves pictures one after the other; `count` is how many since start()."""

    def __init__(self, root: Callable[[], Path] = picture_sets.root) -> None:
        self._root = root
        self._lock = picture_sets.SetLock(root)
        self._waiting: queue.Queue[tuple[int, str, Callable[[], bytes]]] = queue.Queue(MAX_WAITING)
        self._thread: threading.Thread | None = None
        self._run = 0
        self.dataset = picture_sets.program_set('')
        self.count = 0
        self.problem = ''  # why the newest picture that failed was not saved

    def start(self, program: str) -> None:
        """Begin a run of a program; its pictures go to the dataset of its name."""
        self._run += 1
        self.dataset = picture_sets.program_set(program)
        self.count, self.problem = 0, ''

    def fail(self, why: str) -> None:
        self.problem = f'Image not saved. {why}'

    def add(self, encode: Callable[[], bytes]) -> None:
        """Save what `encode` returns, a JPEG; it is called on the saving thread."""
        if self._thread is None:
            self._thread = threading.Thread(target=self._work, daemon=True)
            self._thread.start()
        try:
            self._waiting.put_nowait((self._run, self.dataset, encode))
        except queue.Full:
            self.fail('Too many at once.')

    def finish(self) -> None:
        """Wait until every picture is saved."""
        self._waiting.join()

    def _work(self) -> None:
        while True:
            run, dataset, encode = self._waiting.get()
            try:
                self._save(dataset, encode())
                self.count += run == self._run
            except OSError as e:
                self.fail(f'{e.strerror or e}.')
            except Exception as e:  # the thread must live on for the next picture
                self.fail(str(e))
            finally:
                self._waiting.task_done()

    def _save(self, dataset: str, data: bytes) -> None:
        with self._lock:
            where = self._root()
            if shutil.disk_usage(where).free < MIN_FREE_BYTES:
                raise ValueError('The storage is full.')
            picture_sets.add(where, picture_sets.folder_of(where, dataset), data)
