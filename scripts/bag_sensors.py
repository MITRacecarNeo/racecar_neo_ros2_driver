"""
Sensor frames of a recording at a moment, for Data Review's Sensors tab.

SENSORS declares the panes and the topics each needs (the first recorded
choice is read, as in bag_plots). Frames keeps a few bags open and reads one
message at a time: a jump seeks, the next message in line is just read, so a
frame from anywhere in a bag takes milliseconds and nothing is unpacked first.

Times are seconds from the bag's first message. Needs a sourced ROS
environment (rosbag2_py, message types).
"""

from __future__ import annotations

from collections import OrderedDict
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
import sys
import threading
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import bag_review  # noqa: E402, I100  sibling scripts, after the path insert
import racecar_log as rl  # noqa: E402

DEPTH_FAR_M = 5.0
SCAN_POINTS = 540
OPEN_READERS = 4
PNG = b'\x89PNG\r\n\x1a\n'


@dataclass(frozen=True)
class Sensor:
    key: str
    title: str
    needs: tuple[tuple[str, ...], ...]


SENSORS = (
    Sensor('color', 'Color camera', (('/camera/color/image_raw/compressed', '/camera/color'),)),
    Sensor('depth', 'Depth camera', (
        ('/camera/depth/image_rect_raw/compressedDepth', '/camera/depth'),)),
    Sensor('lidar', 'Lidar', (('/scan',),)),
    Sensor('imu', 'IMU body', (('/imu/fused',),)),
)  # fmt: skip


def topic_of(key: str, counts: Mapping[str, int]) -> str | None:
    """Return the topic a pane reads in a bag with these message counts, or None."""
    sensor = next((s for s in SENSORS if s.key == key), None)
    if sensor is None:
        return None
    return next((t for t in sensor.needs[0] if counts.get(t, 0) > 0), None)


@dataclass
class Frame:
    t: float
    next_t: float | None  # when the following message comes, None for the last
    kind: str
    data: bytes


@dataclass
class _Open:
    stamp: float
    reader: Any
    kind: str
    t0: int
    times: np.ndarray
    at: int = -1  # the message `last` holds
    last: bytes = b''
    lock: threading.Lock = field(default_factory=threading.Lock)


class Frames:
    """One message of a topic at a time, from the last few bags and topics asked for."""

    def __init__(self, limit: int = OPEN_READERS) -> None:
        self._limit = limit
        self._open: OrderedDict[tuple[str, str], _Open] = OrderedDict()
        self._lock = threading.Lock()

    def at(self, bag: Path, topic: str, t: float) -> Frame | None:
        """Return the topic's last message at or before `t`, None before the first."""
        entry = self._entry(bag, topic)
        if entry is None:
            return None
        want = entry.t0 + round(t * 1e9)
        i = int(np.searchsorted(entry.times, want, side='right')) - 1
        if i < 0:
            return None
        with entry.lock:
            if i != entry.at:
                if i != entry.at + 1 or entry.at < 0:
                    entry.reader.seek(int(entry.times[i]))
                if not entry.reader.has_next():
                    entry.at = -1
                    return None
                entry.last, entry.at = entry.reader.read_next()[1], i
            data = entry.last
        after = float(entry.times[i + 1] - entry.t0) / 1e9 if i + 1 < len(entry.times) else None
        return Frame(float(entry.times[i] - entry.t0) / 1e9, after, entry.kind, data)

    def _entry(self, bag: Path, topic: str) -> _Open | None:
        stamp = max((p.stat().st_mtime for p in rl.storage_files(bag)), default=0.0)
        with self._lock:
            entry = self._open.get((str(bag), topic))
            if entry is not None and entry.stamp == stamp:
                self._open.move_to_end((str(bag), topic))
                return entry
            info = rl.read_metadata_yaml(bag)
            kind = next((r['topic_metadata']['type']
                         for r in info.get('topics_with_message_count') or []
                         if r['topic_metadata']['name'] == topic), None)  # fmt: skip
            times = bag_review.message_times(bag).get(topic)
            if kind is None or not times:
                return None
            t0 = int(info['starting_time']['nanoseconds_since_epoch'])
            entry = _Open(stamp, bag_review.open_reader(bag, [topic]), kind, t0,
                          np.sort(np.array(times, dtype=np.int64)))  # fmt: skip
            self._open[(str(bag), topic)] = entry
            while len(self._open) > self._limit:
                self._open.popitem(last=False)
            return entry

    def forget(self, bag: Path) -> None:
        """Close a bag's readers, before it is deleted."""
        with self._lock:
            for key in [k for k in self._open if k[0] == str(bag)]:
                del self._open[key]


def message(frame: Frame) -> Any:
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    return deserialize_message(frame.data, get_message(frame.kind))


def color_jpeg(msg: Any) -> bytes | None:
    """Return a color frame as JPEG; one recorded as JPEG is passed on untouched."""
    import cv2
    from racecar_neo_ros2_driver import imaging

    if hasattr(msg, 'format'):
        data = bytes(msg.data)
        if data.startswith(b'\xff\xd8'):
            return data
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    else:
        img = imaging.bgr(msg)
    return None if img is None else imaging.jpeg(img)


def depth_jpeg(msg: Any, far_m: float = DEPTH_FAR_M) -> bytes | None:
    """Return a depth frame as a colored JPEG: bright near, dark far, gray without a return."""
    import cv2
    from racecar_neo_ros2_driver import imaging

    if hasattr(msg, 'format'):
        # compressedDepth puts a short header before a 16-bit PNG in millimeters.
        data = bytes(msg.data)
        start = data.find(PNG)
        if start < 0 or not msg.format.startswith(('16UC1', 'mono16')):
            return None
        raw = cv2.imdecode(np.frombuffer(data[start:], np.uint8), cv2.IMREAD_UNCHANGED)
        meters = None if raw is None else raw.astype(np.float32) / 1000.0
    else:
        meters = imaging.depth_m(msg)
    return None if meters is None else imaging.jpeg(imaging.colorize_depth(meters, far_m))


def scan_points(msg: Any, laser: tuple[float, float, float]) -> list[list[float]]:
    """Return a scan's returns as [x, y] in base_link, meters, at most about SCAN_POINTS."""
    r = np.asarray(msg.ranges, dtype=float)
    step = max(1, len(r) // SCAN_POINTS)
    angle = msg.angle_min + msg.angle_increment * np.arange(len(r)) + laser[2]
    ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
    ok &= np.arange(len(r)) % step == 0
    x, y = laser[0] + r[ok] * np.cos(angle[ok]), laser[1] + r[ok] * np.sin(angle[ok])
    return [[round(float(a), 2), round(float(b), 2)] for a, b in zip(x, y, strict=True)]
