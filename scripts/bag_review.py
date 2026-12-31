"""
Reading finished recordings for Data Review and `racecar log`.

summary(bag)       what the details view shows, cached in the bag as summary.json:
                   topics with counts and rates, a message timeline per topic, the
                   car's path, the speed, battery and motion series, the map it
                   ran on, frame ids, the firmware, mission events and summary.
manifest(bag)      the data package's manifest.json (schema racecar-data-package,
                   version 1).
write_package()    the package as one .zip: manifest.json, the bag folder, map/.
cut(bag, ranges)   new bags holding time ranges of one (trim, split).

Times in a summary are seconds from the bag's first message. Needs a sourced
ROS environment (rosbag2_py, message types).
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Sequence
import datetime as dt
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any, BinaryIO
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parent))

import bag_plots  # noqa: E402  sibling scripts, after the path insert
import racecar_log as rl  # noqa: E402

SUMMARY_FILE = 'summary.json'
SUMMARY_VERSION = 6
# Every chart line at full rate, for a zoomed chart; rebuilt with the summary.
SERIES_FILE = 'series.npz'
MANIFEST_SCHEMA = 'racecar-data-package'
MANIFEST_VERSION = 1
TIMELINE_BINS = 200
COPY_BLOCK = 1024 * 1024
ZIP_EPOCH = 315532800.0  # 1980-01-01, the earliest a .zip can hold
SERIES_POINTS = 800
# Fine enough to replay the run: a point every 5 cm or a quarter second.
TRACK_STEP_M = 0.05
TRACK_STEP_SEC = 0.25
MAP_FILES = ('{name}.pgm', '{name}.yaml', 'meta.yaml')

# The car's outline in base_link when its frames cannot be read.
BODY_MM = {'front_x': 287.5, 'rear_x': -59.7, 'left_y': 104.5, 'right_y': -104.5}

# Topics read for the series, the path, and the facts the manifest needs.
POSE_TOPICS = ('/autonomy/pose', '/odom/integrated')
SERIES_TOPICS = tuple(dict.fromkeys((
    *bag_plots.TOPICS, *POSE_TOPICS, '/autonomy/status', '/tf', '/tf_static', '/pit/firmware',
)))  # fmt: skip


class PackageError(Exception):
    """A recording that cannot be packaged; the message is for the page."""


# -- MCAP indexes: message times per topic without reading the messages --


def chunk_compression(bag: Path) -> str:
    """Return the chunk compression of the bag's MCAP files: 'none', 'lz4', 'zstd' or 'mixed'."""
    seen: set[str] = set()
    for path in rl.storage_files(bag):
        if path.suffix != '.mcap':
            continue
        with open(path, 'rb') as f:
            if f.read(len(rl.MCAP_MAGIC)) != rl.MCAP_MAGIC:
                continue
            for op, offset, _length in _records(f):
                if op == rl.MCAP_CHUNK:
                    f.seek(offset + 28)
                    n = struct.unpack('<I', f.read(4))[0]
                    seen.add(f.read(n).decode(errors='replace') or 'none')
    if not seen:
        return 'none'
    return seen.pop() if len(seen) == 1 else 'mixed'


def _records(f: BinaryIO) -> Iterable[tuple[int, int, int]]:
    """Yield (opcode, body offset, body length) of a finished MCAP file's top-level records."""
    import os

    size = os.fstat(f.fileno()).st_size
    at = len(rl.MCAP_MAGIC)
    while at + 9 <= size:
        f.seek(at)
        op, length = struct.unpack('<BQ', f.read(9))
        if at + 9 + length > size:
            return
        yield op, at + 9, length
        at += 9 + length


def index_times(bag: Path) -> dict[str, list[int]]:
    """Return each topic's message times (ns) from the MCAP message indexes."""
    out: dict[str, list[int]] = {}
    for path in rl.storage_files(bag):
        if path.suffix != '.mcap':
            continue
        channels: dict[int, str] = {}
        chunk: tuple[int, int] | None = None
        with open(path, 'rb') as f:
            if f.read(len(rl.MCAP_MAGIC)) != rl.MCAP_MAGIC:
                continue
            for op, offset, length in _records(f):
                f.seek(offset)
                if op == rl.MCAP_CHANNEL:
                    channels.update(rl.channel_names(f.read(length)))
                elif op == rl.MCAP_CHUNK:
                    chunk = (offset, length)
                elif op == rl.MCAP_MESSAGE_INDEX:
                    body = f.read(length)
                    cid, n = struct.unpack_from('<HI', body)
                    if cid not in channels and chunk is not None:
                        f.seek(chunk[0])
                        channels.update(rl.chunk_channels(f.read(chunk[1])))
                    times = out.setdefault(channels.get(cid, str(cid)), [])
                    for k in range(n // rl.MCAP_INDEX_ENTRY):
                        times.append(
                            struct.unpack_from('<Q', body, 6 + k * rl.MCAP_INDEX_ENTRY)[0]
                        )
    return out


def timeline(times: dict[str, list[int]], t0: int, t1: int, bins: int = TIMELINE_BINS) -> dict:
    """Return message counts per topic in `bins` equal slices of [t0, t1] (ns)."""
    span = max(1, t1 - t0)
    rows = {}
    for topic, ts in times.items():
        counts = [0] * bins
        for t in ts:
            counts[min(bins - 1, max(0, (t - t0) * bins // span))] += 1
        rows[topic] = counts
    return {'bins': bins, 'bin_sec': span / bins / 1e9, 'topics': rows}


# -- reading messages --


def open_reader(bag: Path, topics: Sequence[str] | None = None) -> Any:
    """Return a reader of the bag's messages, or of the named topics alone."""
    import rosbag2_py

    info = rl.read_metadata_yaml(bag)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=info.get('storage_identifier', '')),
        rosbag2_py.ConverterOptions('', ''),
    )
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return reader


class _Collector:
    """Turns the messages of SERIES_TOPICS into chart signals, a path and facts."""

    def __init__(self, t0: int, signals: bag_plots.Signals) -> None:
        self.t0 = t0
        self.signals = signals
        self.tracks: dict[str, list[list[float]]] = {t: [] for t in POSE_TOPICS}
        self.frames: set[str] = set()
        self.map = ''
        self.firmware = ''

    def add(self, topic: str, msg: Any, t_ns: int) -> None:
        t = (t_ns - self.t0) / 1e9
        if topic in bag_plots.TOPICS:
            self.signals.add(topic, msg, t)
        if topic == '/autonomy/status':
            for kv in msg.values:
                if kv.key == 'map' and kv.value:
                    self.map = kv.value
        elif topic in ('/tf', '/tf_static'):
            for tr in msg.transforms:
                self.frames.update((tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/')))
        elif topic == '/pit/firmware':
            from racecar_neo_ros2_driver import pit_info

            self.firmware = pit_info.parse_info(msg.data.encode()).get('fw.version', '')
        if topic in POSE_TOPICS:
            p = msg.pose.pose.position
            yaw = 2 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
            self._step(self.tracks[topic], [t, p.x, p.y, yaw])

    @staticmethod
    def _step(track: list[list[float]], point: list[float]) -> None:
        if track:
            last = track[-1]
            moved = math.hypot(point[1] - last[1], point[2] - last[2])
            if moved < TRACK_STEP_M and point[0] - last[0] < TRACK_STEP_SEC:
                return
        track.append([round(v, 3) for v in point])


def car_geometry() -> tuple[tuple[float, float, float], list[float]]:
    """Return the lidar's x, y, yaw and the car's front, rear, left, right in base_link."""
    from racecar_neo_ros2_driver import frames

    car = frames.current() or {}
    outline = [car.get(f'footprint_{k}_mm', mm) / 1000.0 for k, mm in BODY_MM.items()]
    return frames.laser_mount(), outline


def message_counts(bag: Path) -> dict[str, int]:
    """Return the number of messages per topic from the bag's metadata."""
    rows = rl.read_metadata_yaml(bag).get('topics_with_message_count') or []
    return {r['topic_metadata']['name']: int(r.get('message_count') or 0) for r in rows}


def displays(
    counts: dict[str, int], series: dict[str, Any], mission: bool
) -> list[dict[str, Any]]:
    """Return every display of Data Review: ready with its topics, or with what it lacks."""
    import bag_sensors

    def row(tab: str, key: str, title: str, needs: Any) -> dict[str, Any]:
        found = [next((t for t in choice if counts.get(t, 0) > 0), None) for choice in needs]
        lacks = [choice[0] for choice, t in zip(needs, found, strict=True) if t is None]
        return {'tab': tab, 'id': key, 'title': title, 'ready': not lacks,
                'topics': [t for t in found if t], 'needs': lacks}  # fmt: skip

    out = [row('map', 'map', 'Map', (POSE_TOPICS,))]
    ready = {p['id'] for p in bag_plots.available(counts, series)}
    for plot in bag_plots.PLOTS:
        out.append(row('plots', plot.key, plot.title, plot.needs))
        # Its topics are there but gave no values, such as a plan the car never followed.
        out[-1]['ready'] = plot.key in ready
    out += [row('sensors', s.key, s.title, s.needs) for s in bag_sensors.SENSORS]
    out.append({'tab': 'mission', 'id': 'mission', 'title': 'Mission', 'ready': mission,
                'topics': [], 'needs': [] if mission else ['a Planner mission']})  # fmt: skip
    return out


def build_summary(bag: Path) -> dict[str, Any]:
    """Read a finished bag and return its summary (see the module docstring)."""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    from racecar_neo_ros2_driver import mission_data, nav, steering

    info = rl.read_metadata_yaml(bag)
    if not info:
        raise PackageError('Could not read this recording')
    t0 = int((info.get('starting_time') or {}).get('nanoseconds_since_epoch') or 0)
    duration_ns = int((info.get('duration') or {}).get('nanoseconds') or 0)
    topics = []
    types = {}
    start, length = t0 / 1e9, duration_ns / 1e9
    recorded = rl.recorded_sec(bag, start, length)
    for row in info.get('topics_with_message_count') or []:
        meta = row.get('topic_metadata') or {}
        types[meta.get('name')] = meta.get('type')
        count = int(row.get('message_count') or 0)
        rate = count / recorded if recorded else 0.0
        topics.append({'name': meta.get('name'), 'type': meta.get('type'), 'count': count,
                       'mean_rate_hz': round(rate, 3)})  # fmt: skip
    topics.sort(key=lambda r: r['name'] or '')

    times = index_times(bag)
    if not times and duration_ns:
        times = _reader_times(bag)
    laser, outline = car_geometry()
    signals = bag_plots.Signals(laser, outline, steering.load(), nav.SpeedMap().speed_of)
    collector = _Collector(t0, signals)
    wanted = [t for t in SERIES_TOPICS if t in types]
    if wanted:
        reader = open_reader(bag, wanted)
        classes = {t: get_message(types[t]) for t in wanted}
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            try:
                collector.add(topic, deserialize_message(data, classes[topic]), t_ns)
            except (AttributeError, TypeError, ValueError):
                continue
    series = signals.series()
    save_series(bag, {**series, **signals.attitude()})
    counts = {t['name']: t['count'] for t in topics}
    track_topic = next((t for t in POSE_TOPICS if collector.tracks[t]), None)
    events = mission_data.read_events(bag)
    meta = rl.read_recording(bag)
    return {
        'version': SUMMARY_VERSION,
        'name': bag.name,
        'start': t0 / 1e9,
        'duration_sec': duration_ns / 1e9,
        'pauses': rl.pauses_in(rl.read_pauses(bag), start, start + length),
        'size_bytes': rl.dir_size(bag),
        'messages': int(info.get('message_count') or 0),
        'storage': info.get('storage_identifier'),
        'chunk_compression': chunk_compression(bag),
        'files': len(rl.storage_files(bag)),
        'topics': topics,
        'timeline': timeline(times, t0, t0 + duration_ns),
        'track': {'frame': 'map' if track_topic == '/autonomy/pose' else 'odom',
                  'points': collector.tracks[track_topic] if track_topic else []},  # fmt: skip
        'plots': bag_plots.available(counts, series),
        'displays': displays(counts, series, bool(events)),
        'series': thin_series(series),
        'map': meta.get('map') or collector.map or None,
        'frames': sorted(f for f in collector.frames if f),
        'firmware': collector.firmware,
        'events': [{**e, 't': round(e['t'] - t0 / 1e9, 3)} for e in events],
        'mission': mission_data.summarize(events) if events else None,
        'waypoints': mission_waypoints(bag),
        'notes': meta.get('notes', ''),
        'surface': meta.get('surface', ''),
        'owner': meta.get('owner'),
    }


def thin_series(
    series: dict[str, Any], start: float | None = None, end: float | None = None
) -> dict[str, list[list[float]]]:
    """Return the chart lines, or their part in [start, end] seconds, thinned for the page."""
    out = {}
    for key, points in series.items():
        if start is not None and end is not None:
            points = points[(points[:, 0] >= start) & (points[:, 0] <= end)]
        line = bag_plots.LINES.get(key)
        out[key] = bag_plots.thin(points, SERIES_POINTS, line.keep if line else 'mean')
    return out


def save_series(bag: Path, series: dict[str, Any]) -> None:
    import numpy as np

    part = bag / f'.{SERIES_FILE}'
    with open(part, 'wb') as f:
        np.savez_compressed(f, **{k: v.astype(np.float32) for k, v in series.items()})
    part.replace(bag / SERIES_FILE)


def window_series(
    bag: Path, plot: str, start: float, end: float
) -> dict[str, list[list[float]]] | None:
    """Return one chart's lines in [start, end] seconds from the full-rate signals, or None."""
    import numpy as np

    found = next((p for p in bag_plots.PLOTS if p.key == plot), None)
    if found is None or not (bag / SERIES_FILE).is_file():
        return None
    with np.load(bag / SERIES_FILE) as data:
        lines = {n.key: data[n.key].astype(float) for n in found.lines if n.key in data.files}
    return thin_series(lines, start, end)


def body(bag: Path) -> list[list[float]]:
    """Return the car's attitude over the bag (bag_plots.BODY_COLUMNS), [] without an IMU."""
    import numpy as np

    if not (bag / SERIES_FILE).is_file():
        return []
    with np.load(bag / SERIES_FILE) as data:
        rows = data['body'].astype(float) if 'body' in data.files else []
        return [[round(float(v), 3) for v in row] for row in rows]


def plot_csv(bag: Path, plot: str, start: float, end: float) -> str | None:
    """Return a chart's full-rate lines in [start, end] seconds as CSV, None without the chart."""
    import csv
    import io

    import numpy as np

    found = next((p for p in bag_plots.PLOTS if p.key == plot), None)
    if found is None or not (bag / SERIES_FILE).is_file():
        return None
    with np.load(bag / SERIES_FILE) as data:
        lines = [n for n in found.lines if n.key in data.files]
        points = [data[n.key].astype(float) for n in lines]
    if not lines:
        return None
    rows: dict[float, list[str]] = {}
    for k, pts in enumerate(points):
        for t, v in pts[(pts[:, 0] >= start) & (pts[:, 0] <= end)]:
            rows.setdefault(round(float(t), 3), [''] * len(lines))[k] = f'{v:.6g}'
    out = io.StringIO()
    writer = csv.writer(out, lineterminator='\n')
    writer.writerow(['time (s)', *(f'{n.name} ({n.unit})' for n in lines)])
    writer.writerows([f'{t:.3f}', *rows[t]] for t in sorted(rows))
    return '\ufeff' + out.getvalue()  # the mark tells a spreadsheet the units are UTF-8


def mission_waypoints(bag: Path) -> list[list[float]]:
    """Return the mission's waypoints as [x, y] in the map frame, [] without a mission file."""
    import yaml

    from racecar_neo_ros2_driver import mission_data

    try:
        mission = yaml.safe_load((bag / mission_data.MISSION_FILE).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return []
    out = []
    for wp in mission.get('waypoints') or []:
        try:
            out.append([round(float(wp['x']), 3), round(float(wp['y']), 3)])
        except (KeyError, TypeError, ValueError):
            continue
    return out


def window_timeline(bag: Path, start: float, end: float, bins: int = TIMELINE_BINS) -> dict:
    """Return message counts per topic in `bins` slices of [start, end] seconds from the start."""
    info = rl.read_metadata_yaml(bag)
    t0 = int((info.get('starting_time') or {}).get('nanoseconds_since_epoch') or 0)
    times = message_times(bag)
    lo, hi = t0 + int(start * 1e9), t0 + int(end * 1e9)
    inside = {t: [x for x in ts if lo <= x < hi] for t, ts in times.items()}
    out = timeline(inside, lo, hi, bins)
    out['topics'] = {t: c for t, c in out['topics'].items() if t in times}
    out.update(start=start, end=end)
    return out


_TIMES: dict[str, tuple[float, dict[str, list[int]]]] = {}


def message_times(bag: Path) -> dict[str, list[int]]:
    """Message times per topic, kept for the last few bags while their files stay the same."""
    stamp = max((p.stat().st_mtime for p in rl.storage_files(bag)), default=0.0)
    hit = _TIMES.get(str(bag))
    if hit and hit[0] == stamp:
        return hit[1]
    times = index_times(bag) or _reader_times(bag)
    if len(_TIMES) >= 3:
        _TIMES.pop(next(iter(_TIMES)))
    _TIMES[str(bag)] = (stamp, times)
    return times


def _reader_times(bag: Path) -> dict[str, list[int]]:
    out: dict[str, list[int]] = {}
    reader = open_reader(bag)
    while reader.has_next():
        topic, _data, t_ns = reader.read_next()
        out.setdefault(topic, []).append(t_ns)
    return out


def is_fresh(bag: Path, cached: dict[str, Any] | None) -> bool:
    """Return True while the saved summary and signals still match the bag's files."""
    newest = max((p.stat().st_mtime for p in rl.storage_files(bag)), default=0.0)
    return bool(
        cached
        and cached.get('version') == SUMMARY_VERSION
        and (bag / SERIES_FILE).is_file()
        and (bag / SUMMARY_FILE).stat().st_mtime >= newest
    )


def summary(bag: Path, rebuild: bool = False) -> dict[str, Any]:
    """Return the bag's summary from summary.json, building and saving it when stale."""
    path = bag / SUMMARY_FILE
    cached = None if rebuild else rl.read_json(path)
    fresh = is_fresh(bag, cached)
    if fresh:
        meta = rl.read_recording(bag)
        cached.update(notes=meta.get('notes', ''), surface=meta.get('surface', ''))
        cached['map'] = meta.get('map') or cached.get('map')
        counts = {t['name']: t['count'] for t in cached['topics']}
        cached['plots'] = bag_plots.available(counts, cached['series'])
        cached['displays'] = displays(counts, cached['series'], bool(cached.get('mission')))
        return cached
    data = build_summary(bag)
    rl.write_json(path, data)
    if data.get('map') and not rl.read_recording(bag).get('map'):
        rl.update_recording(bag, map=data['map'])  # the list shows it without the summary
    return data


# -- the data package --


def _calibration(frames_block: dict[str, Any]) -> dict[str, Any]:
    from racecar_neo_ros2_driver import car_profile

    def param(name: str, key: str) -> float | None:
        raw = car_profile.read_yaml(car_profile.param_path(name))
        for node in raw.values():
            values = (node or {}).get('ros__parameters') or {}
            if key in values:
                return float(values[key])
        return None

    return {
        'frames': frames_block,
        'steering_trim': param('throttle', 'steering_trim'),
        'wheel_radius_m': None,
        'encoder_scale': None,
        'odometry_speed_scale': param('odom', 'odometry.speed_scale'),
        'odometry_yaw_rate_scale': param('odom', 'odometry.yaw_rate_scale'),
    }


def map_files(name: str | None) -> dict[str, Path]:
    """Return the saved map's package files by their name in map/, {} without a saved map."""
    from racecar_neo_ros2_driver import maps

    if not name or not maps.valid_name(name):
        return {}
    folder = maps.map_root() / name
    found = {f.format(name=name): folder / f.format(name=name) for f in MAP_FILES}
    return found if all(p.is_file() for p in found.values()) else {}


def _iso(epoch: float) -> str:
    return (
        dt.datetime.fromtimestamp(epoch, dt.UTC)
        .isoformat(timespec='milliseconds')
        .replace('+00:00', 'Z')
    )


def manifest(bag: Path, data: dict[str, Any], firmware_now: str = '') -> dict[str, Any]:
    """Return manifest.json for the bag's package (schema racecar-data-package 1)."""
    import socket

    import yaml

    from racecar_neo_ros2_driver import car_profile, frames

    import webui

    files = map_files(data.get('map'))
    frames_block: dict[str, Any] = {}
    if files:
        meta = yaml.safe_load(files['meta.yaml'].read_text()) or {}
        frames_block = dict(meta.get('frames') or {})
    if not frames_block:
        frames_block = dict(frames.current() or {})
    car = car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml')
    name = data.get('map')
    out: dict[str, Any] = {
        'schema': MANIFEST_SCHEMA,
        'schema_version': MANIFEST_VERSION,
        # The recording's end, so the same recording packages to the same bytes.
        'created': _iso(round(data['start'] + data['duration_sec'])).replace('.000Z', 'Z'),
        'recording': {'name': bag.name, 'start': _iso(data['start']),
                      'duration_s': round(data['duration_sec'], 3)},  # fmt: skip
        'car': {'hostname': socket.gethostname(), 'id': car.get('id')},
        'driver_version': webui.driver_version(),
        'firmware_version': data.get('firmware') or firmware_now or None,
        'time_base': 'ros_epoch',
        'frames': data.get('frames') or ['map', 'odom', 'base_link'],
        'bag': {'path': bag.name, 'storage': data.get('storage') or 'mcap',
                'chunk_compression': data.get('chunk_compression') or 'none'},  # fmt: skip
        'map': (
            {'pgm': f'map/{name}.pgm', 'yaml': f'map/{name}.yaml', 'meta': 'map/meta.yaml'}
            if files
            else None
        ),
        'topics': [{k: t[k] for k in ('name', 'type', 'count', 'mean_rate_hz')}
                   for t in data['topics']],  # fmt: skip
        'calibration': _calibration(frames_block),
    }
    for key in ('surface', 'notes'):
        if data.get(key):
            out[key] = data[key]
    return out


def bag_entries(bag: Path) -> list[tuple[Path, str]]:
    """Return (file, name in the zip) for the bag folder's files, the chart signals left out."""
    return [(p, f'{bag.name}/{p.relative_to(bag).as_posix()}')
            for p in sorted(bag.rglob('*'))
            if p.is_file() and not p.name.endswith(SERIES_FILE)]  # fmt: skip


def package_entries(bag: Path, map_name: str | None) -> list[tuple[Path, str]]:
    """Return (file, name in the zip) for everything in a package but its manifest."""
    maps = [(path, f'map/{name}') for name, path in map_files(map_name).items()]
    return bag_entries(bag) + maps


def _zip_time(epoch: float) -> tuple[int, int, int, int, int, int]:
    when = dt.datetime.fromtimestamp(max(epoch, ZIP_EPOCH), dt.UTC)
    return when.year, when.month, when.day, when.hour, when.minute, when.second


def write_package(
    bag: Path,
    out: BinaryIO,
    firmware_now: str = '',
    progress: Callable[[int], None] | None = None,
) -> None:
    """
    Write the bag's data package to `out` as a .zip (stored, not compressed again).

    Every entry carries the recording's start time, so the bytes depend on the
    contents alone. `progress` gets the size of each block written.
    Raises PackageError for a bag compressed with zstd, which the simulator
    cannot read.
    """
    data = summary(bag)
    if data.get('chunk_compression') in ('zstd', 'mixed'):
        raise PackageError('zstd recordings cannot be downloaded')
    doc = manifest(bag, data, firmware_now)
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_STORED, allowZip64=True) as zf:
        stamp = _zip_time(data['start'])
        zf.writestr(zipfile.ZipInfo('manifest.json', stamp), json.dumps(doc, indent=2) + '\n')
        for path, name in package_entries(bag, data.get('map')):
            info = zipfile.ZipInfo.from_file(path, name)
            info.date_time = stamp
            with open(path, 'rb') as src, zf.open(info, 'w') as dst:
                while block := src.read(COPY_BLOCK):
                    dst.write(block)
                    if progress is not None:
                        progress(len(block))


def package_size(bag: Path) -> int:
    """Return about how large the package is, for a free-space check before export."""
    data = summary(bag)
    return rl.dir_size(bag) + sum(p.stat().st_size for p in map_files(data.get('map')).values())


# -- trim and split --


def cut(
    bag: Path,
    ranges: Sequence[tuple[float, float]],
    names: Sequence[str],
    only: Sequence[str] | None = None,
) -> list[Path]:
    """
    Write new bags beside `bag`, one per (start, end) range in seconds from its first message.

    Raw messages are copied, so nothing is converted; `only` keeps those topics
    alone. The event log and the mission file follow; recording.json names the
    source and the range.
    """
    import rosbag2_py

    from racecar_neo_ros2_driver import mission_data

    info = rl.read_metadata_yaml(bag)
    if not info:
        raise PackageError('Could not read this recording')
    storage = info.get('storage_identifier') or 'mcap'
    t0 = int((info.get('starting_time') or {}).get('nanoseconds_since_epoch') or 0)
    outs = [bag.parent / n for n in names]
    if any(p.exists() for p in outs):
        raise PackageError('A recording with that name exists')
    bounds = [(t0 + int(a * 1e9), t0 + int(b * 1e9)) for a, b in ranges]
    reader = open_reader(bag, only)
    topics = [t for t in reader.get_all_topics_and_types() if only is None or t.name in only]
    if not topics:
        raise PackageError('None of these topics are in the recording')
    writers = []
    for out in outs:
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(out), storage_id=storage),
                    rosbag2_py.ConverterOptions('', ''))  # fmt: skip
        for meta in topics:
            writer.create_topic(meta)
        writers.append(writer)
    try:
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            for (lo, hi), writer in zip(bounds, writers, strict=True):
                if lo <= t_ns < hi:
                    writer.write(topic, data, t_ns)
    finally:
        for writer in writers:
            writer.close()  # finalizes the bag: metadata.yaml and the summary section
        reader.close()
    source = rl.read_recording(bag)
    events = mission_data.read_events(bag)
    for out, (a, b), (lo, hi) in zip(outs, ranges, bounds, strict=True):
        rl.update_recording(out, **{**source, 'name': out.name, 'source': bag.name,
                                    'range_sec': [a, b]})  # fmt: skip
        kept = [e for e in events if lo / 1e9 <= e['t'] < hi / 1e9]
        if kept:
            (out / mission_data.EVENTS_FILE).write_text(
                ''.join(json.dumps(e) + '\n' for e in kept)
            )
        paused = rl.pauses_in(rl.read_pauses(bag), lo / 1e9, hi / 1e9)
        if paused:
            rl.write_json(
                out / rl.PAUSES_FILE, {'pauses': [[lo / 1e9 + a, lo / 1e9 + b] for a, b in paused]}
            )
        mission = bag / mission_data.MISSION_FILE
        if mission.is_file():
            (out / mission_data.MISSION_FILE).write_text(mission.read_text())
    return outs


def firmware_now(timeout: float = 2.0) -> str:
    """Return the car's firmware version from the 8080 home page, '' when it does not answer."""
    import http.client

    try:
        conn = http.client.HTTPConnection('127.0.0.1', 8080, timeout=timeout)
        conn.request('GET', '/api/about')
        return str(json.loads(conn.getresponse().read()).get('firmware') or '')
    except (OSError, ValueError, http.client.HTTPException):
        return ''


def parse_cuts(text: str) -> list[float]:
    """Read split points '30,75.5' (seconds); raises ValueError."""
    cuts = sorted(float(v) for v in text.split(',') if v.strip())
    if not cuts or any(c <= 0 for c in cuts):
        raise ValueError('split points are seconds after the start, above 0')
    return cuts


# -- saved maps for the details view --

MAP_RGB = {'unknown': (0x23, 0x22, 0x28), 'free': (0x42, 0x3F, 0x52), 'wall': (0xFF, 0xFF, 0xFF)}


def saved_maps() -> list[str]:
    """Return the names of the saved maps, sorted."""
    from racecar_neo_ros2_driver import maps

    root = maps.map_root()
    if not root.is_dir():
        return []
    return sorted(p.name for p in root.iterdir() if map_files(p.name))


def map_png(name: str) -> tuple[bytes, dict[str, Any]] | None:
    """Return a saved map as a PNG (Mapper colors) and its geometry, or None."""
    import io

    import numpy as np
    from PIL import Image
    import yaml

    files = map_files(name)
    if not files:
        return None
    try:
        meta = yaml.safe_load(files[f'{name}.yaml'].read_text()) or {}
        pixels = np.asarray(Image.open(files[f'{name}.pgm']).convert('L'), dtype=float)
    except (OSError, yaml.YAMLError, ValueError):
        return None
    p = pixels / 255.0 if meta.get('negate', 0) else (255.0 - pixels) / 255.0
    rgb = np.empty(pixels.shape + (3,), dtype=np.uint8)
    rgb[:] = MAP_RGB['unknown']
    rgb[p < float(meta.get('free_thresh', 0.196))] = MAP_RGB['free']
    rgb[p > float(meta.get('occupied_thresh', 0.65))] = MAP_RGB['wall']
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format='PNG')
    origin = meta.get('origin') or [0.0, 0.0, 0.0]
    info = {
        'resolution': float(meta.get('resolution', 0.05)),
        'origin': [float(origin[0]), float(origin[1])],
        'width': int(pixels.shape[1]),
        'height': int(pixels.shape[0]),
    }
    return buf.getvalue(), info
