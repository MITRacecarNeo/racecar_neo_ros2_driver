#!/usr/bin/env python3
"""
ROS 2 bag recording and analysis, behind `racecar log`.

One recording runs at a time, held by the record lease (record_lease.py).
`start` spawns log_supervisor.py in its own session; the supervisor runs
`ros2 bag record`, keeps the lease, writes the status once a second, and stops
the recording at the free-space floor or a set size or time. `status` reports
on it without attaching to it; `stop` sends SIGINT, which is what lets rosbag2
finalize the bag rather than leaving it unindexed.

Bags go to bags/ under the data root (racecar_neo_ros2_driver.data_root):
/mnt/nvme/data on a car with the NVMe set up, else ~/data on the SD card.
Recording the camera topics to an SD card outruns the card, so `start` says so
instead of letting the bag quietly drop messages.
"""

import argparse
from collections.abc import Mapping, Sequence
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from typing import Any


def config_file() -> Path:
    from racecar_neo_ros2_driver import car_profile

    return car_profile.profile_dir() / 'log.conf'


def state_file() -> Path:
    from racecar_neo_ros2_driver import car_profile

    return car_profile.profile_dir() / 'log.state'


def status_file() -> Path:
    from racecar_neo_ros2_driver import car_profile

    return car_profile.profile_dir() / 'log.status'


def last_file() -> Path:
    from racecar_neo_ros2_driver import car_profile

    return car_profile.profile_dir() / 'log.last'


def storage_config_file() -> Path:
    from racecar_neo_ros2_driver import car_profile

    return car_profile.profile_dir() / 'log.storage.yaml'


TIMESTAMP_FMT = '%Y%m%d_%H%M%S'
DEFAULT_STORAGE = 'mcap'
COMPRESSIONS = ('none', 'lz4')
OWNERS = ('cli', 'capture', 'planner', 'mapper', 'modules', 'simlink')
SUPERVISOR = Path(__file__).resolve().parent / 'log_supervisor.py'
START_WAIT_SEC = 10.0
# Beside the bag's own files: who recorded it, why it ended, notes.
RECORDING_FILE = 'recording.json'
# When a recording was paused: {"pauses": [[from, to], ...]}, seconds since 1970.
PAUSES_FILE = 'pauses.json'
DAY_SEC = 86400.0
# Storage warning, as the storage watch: over 80% used or under 10 GB free.
WARN_USED = 0.8
WARN_FREE_BYTES = 10e9
LARGEST = 5
# Bags the calibration runs recorded before they wrote recording.json.
CALIBRATION_NAME = re.compile(r'^\d{8}_\d{6}_(dyn|steer|lidar)_')
ENDINGS = {
    'stopped': 'stopped',
    'storage': 'stopped at the storage limit',
    'time': 'stopped at the time limit',
    'size': 'stopped at the size limit',
    'recorder': 'recording stopped unexpectedly',
    'map': 'stopped when mapping ended',
}

# Image topics dominate the write rate; these are the ones worth warning about.
# Rough uncompressed rates for the shipped RealSense stream profiles, in MB/s.
HIGH_RATE_TOPICS = {
    '/camera/color': 55.0,
    '/camera/depth': 18.0,
}
# Sustained write a decent SD card manages, in MB/s. NVMe is far above this.
SD_SUSTAINED_MBPS = 30.0


def sanitize_name(name: str | None) -> str:
    """Reduce a test name to something safe for a directory name."""
    cleaned = re.sub(r'[^A-Za-z0-9._-]+', '-', (name or '').strip())
    return cleaned.strip('-.') or 'run'


def build_bag_name(test_name: str | None, now: float, prefix_fmt: str = TIMESTAMP_FMT) -> str:
    """Compose the bag directory name: timestamp first, then the test name."""
    stamp = time.strftime(prefix_fmt, time.localtime(now))
    return f'{stamp}_{sanitize_name(test_name)}'


def resolve_log_root(
    explicit: str | Path | None = None,
    environ: Mapping[str, str] | None = None,
) -> Path:
    """
    Pick where bags are written, most specific source first.

    An explicit --dir wins, then RACECAR_LOG_DIR, then bags/ under the data
    root, which gets created.
    """
    if explicit:
        return Path(explicit).expanduser()
    environ = os.environ if environ is None else environ
    if environ.get('RACECAR_LOG_DIR'):
        return Path(environ['RACECAR_LOG_DIR']).expanduser()
    from racecar_neo_ros2_driver.data_root import data_dir

    return data_dir('bags')


def find_bag(name: str | None = None, root: Path | None = None) -> Path:
    """
    Return the bag a tool was asked for: a path, a name under the bag root, or the newest.

    A name that is not a path to an existing bag is looked up under the bag
    root. With no name, the newest recording there; FileNotFoundError when
    there is none.
    """
    root = resolve_log_root(load_config().get('DIR')) if root is None else root
    if name:
        bag = Path(name).expanduser()
        return bag if bag.exists() or bag.is_absolute() else root / name
    bags = list_bags(root)
    if not bags:
        raise FileNotFoundError(f'no bags in {root}')
    return bags[0]


def build_record_argv(
    bag_dir: str | Path,
    topics: Sequence[str] | None = None,
    exclude: Sequence[str] | None = None,
    storage: str = DEFAULT_STORAGE,
    split_bytes: int | None = None,
    split_sec: int | None = None,
    storage_config: str | Path | None = None,
    cache_bytes: int | None = None,
    node_name: str = '',
) -> list[str]:
    """Assemble the `ros2 bag record` command line."""
    argv = ['ros2', 'bag', 'record', '--output', str(bag_dir), '--storage', storage]
    if node_name:
        argv += ['--node-name', node_name, '--disable-keyboard-controls']
    if cache_bytes:
        argv += ['--max-cache-size', str(int(cache_bytes))]
    if split_bytes:
        argv += ['--max-bag-size', str(int(split_bytes))]
    if split_sec:
        argv += ['--max-bag-duration', str(int(split_sec))]
    if storage_config:
        argv += ['--storage-config-file', str(storage_config)]
    if topics:
        # rosbag2 refuses an exclude pattern beside a topic list; without_excluded applies it.
        argv += ['--topics', *topics]
    else:
        for pattern in exclude or []:
            argv += ['--exclude-regex', pattern]
        argv.append('--all-topics')
    return argv


def without_excluded(topics: Sequence[str], exclude: Sequence[str]) -> list[str]:
    """Return the topics no pattern is found in; ValueError for a bad pattern or none left."""
    try:
        patterns = [re.compile(p) for p in exclude]
    except re.error as exc:
        raise ValueError(f'not a pattern: {exc.pattern!r}') from exc
    kept = [t for t in topics if not any(p.search(t) for p in patterns)]
    if topics and not kept:
        raise ValueError('no topics left to record')
    return kept


def storage_config_text(compression: str) -> str | None:
    """Return the MCAP writer settings for a chunk compression, or None for the default."""
    if compression == 'lz4':
        return 'compression: "Lz4"\n'
    return None


UNITS = {'': 1, 's': 1, 'm': 60, 'h': 3600, 'k': 1e3, 'kb': 1e3, 'mb': 1e6, 'gb': 1e9}


def parse_amount(text: str, kind: str) -> float:
    """
    Read a time ('90', '90s', '10m', '1h') or a size ('500mb', '2gb') as seconds or bytes.

    Raises ValueError for an empty, negative or unknown amount.
    """
    match = re.fullmatch(r'\s*(\d+(?:\.\d+)?)\s*([a-zA-Z]*)\s*', text or '')
    allowed = {'time': ('', 's', 'm', 'h'), 'size': ('k', 'kb', 'mb', 'gb')}[kind]
    unit = match.group(2).lower() if match else None
    if kind == 'size' and unit in ('m', 'g'):
        unit += 'b'
    if not match or unit not in allowed:
        raise ValueError(f'not a {kind}: {text!r}')
    value = float(match.group(1)) * UNITS[unit]
    if value <= 0:
        raise ValueError(f'not a {kind}: {text!r}')
    return value


# rosbag2 holds messages in memory until its cache fills (100 MiB by default),
# so a small recording would reach the disk minutes late and its live size and
# counts lag. About a second of the expected rate, within these bounds.
CACHE_MIN_BYTES = 1 << 20
CACHE_MAX_BYTES = 100 << 20


def cache_bytes(topics: Sequence[str] | None) -> int:
    """Return the recorder's cache size: about one second of data."""
    return int(min(CACHE_MAX_BYTES, max(CACHE_MIN_BYTES, estimate_mbps(topics) * 1e6)))


def estimate_mbps(topics: Sequence[str] | None) -> float:
    """Estimate the write rate for a topic selection, in MB/s."""
    if not topics:
        return sum(HIGH_RATE_TOPICS.values())
    return sum(HIGH_RATE_TOPICS.get(t, 0.0) for t in topics)


def format_size(num_bytes: float) -> str:
    """Render a byte count in the largest unit that keeps it above 1."""
    value = float(num_bytes)
    if value < 1024.0:
        return f'{int(value)} B'
    for unit in ('KB', 'MB', 'GB', 'TB'):
        value /= 1024.0
        if value < 1024.0 or unit == 'TB':
            break
    return f'{value:.1f} {unit}'


def format_duration(seconds: float) -> str:
    """Render an elapsed time as h:mm:ss, dropping empty leading units."""
    seconds = int(max(0, seconds))
    hours, rem = divmod(seconds, 3600)
    minutes, secs = divmod(rem, 60)
    return f'{hours}:{minutes:02d}:{secs:02d}' if hours else f'{minutes}:{secs:02d}'


def unmounted_nvme(lsblk_output: str | None = None) -> str | None:
    """
    Name an NVMe disk that carries no mounted filesystem, or None.

    The intended data root is on the NVMe. A raw NVMe means bags fall back to
    the SD card, which is slower and smaller.
    """
    if lsblk_output is None:
        try:
            lsblk_output = subprocess.run(
                ['lsblk', '-rno', 'NAME,TYPE,MOUNTPOINT'],
                capture_output=True,
                text=True,
                timeout=5,
            ).stdout
        except (OSError, subprocess.SubprocessError):
            return None
    disks, mounted = [], set()
    for line in lsblk_output.splitlines():
        parts = line.split()
        if not parts:
            continue
        name = parts[0]
        kind = parts[1] if len(parts) > 1 else ''
        mountpoint = parts[2] if len(parts) > 2 else ''
        if kind == 'disk' and name.startswith('nvme'):
            disks.append(name)
        if mountpoint:
            mounted.add(name)
    for disk in disks:
        if not any(m.startswith(disk) for m in mounted):
            return disk
    return None


def storage_hint(root: str | Path) -> str | None:
    """Suggest `racecar disk setup` when the NVMe is present but unused."""
    from racecar_neo_ros2_driver.data_root import NVME_MOUNT

    if Path(root).resolve().is_relative_to(NVME_MOUNT):
        return None
    disk = unmounted_nvme()
    if not disk:
        return None
    return (
        f'/dev/{disk} is present but not mounted, so bags are going to {root} '
        f'on the SD card. Run racecar disk setup to use it.'
    )


def root_is_sd(root: str | Path) -> bool:
    """Report whether the bag root sits on an SD card rather than NVMe."""
    try:
        dev = subprocess.run(
            ['findmnt', '-no', 'SOURCE', '--target', str(root)],
            capture_output=True,
            text=True,
            timeout=5,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return False
    return 'mmcblk' in dev


def bandwidth_warning(
    topics: Sequence[str] | None,
    root: str | Path,
    sustained: float = SD_SUSTAINED_MBPS,
    free_bytes: int | None = None,
) -> str | None:
    """
    Return a warning when the selection outruns the disk, else None.

    Recording every topic pulls in the RealSense color and depth streams,
    which together outrun an SD card by roughly two to one. rosbag2 drops
    messages rather than blocking, so the bag looks healthy until it is read.
    """
    rate = estimate_mbps(topics)
    if rate <= sustained or not root_is_sd(root):
        return None
    if free_bytes is None:
        try:
            free_bytes = shutil.disk_usage(root).free
        except OSError:
            free_bytes = 0
    fill = format_duration(free_bytes / 1e6 / rate)
    return (
        f'{rate:.0f} MB/s of image topics onto an SD card that sustains about '
        f'{sustained:.0f} MB/s. Messages will be dropped, and the disk fills in '
        f'about {fill}. Pass --exclude, or name the topics you need.'
    )


def dir_size(path: str | Path) -> int:
    """Total size of a directory tree, in bytes."""
    total = 0
    for dirpath, _dirnames, filenames in os.walk(path):
        for name in filenames:
            try:
                total += os.path.getsize(os.path.join(dirpath, name))
            except OSError:
                pass
    return total


def load_config(path: str | Path | None = None) -> dict[str, str]:
    """Read the persisted KEY=VALUE defaults."""
    from racecar_neo_ros2_driver import fileio

    return fileio.read_keyvals(Path(path) if path else config_file())


def save_config(cfg: dict[str, str], path: str | Path | None = None) -> None:
    """Persist the defaults, replacing the file."""
    from racecar_neo_ros2_driver import fileio

    body = ''.join(f'{k}={v}\n' for k, v in sorted(cfg.items()) if v != '')
    fileio.write_atomic(Path(path) if path else config_file(), '# racecar log defaults\n' + body)


def read_state(path: str | Path | None = None) -> dict[str, Any] | None:
    """Load the active recording's state, or None when nothing is recording."""
    path = Path(path) if path else state_file()
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def write_state(state: dict[str, Any], path: str | Path | None = None) -> None:
    """Record where the running bag went, so status and stop can find it."""
    path = Path(path) if path else state_file()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(state, indent=2) + '\n')


def clear_state(path: str | Path | None = None) -> None:
    """Forget the active recording."""
    path = Path(path) if path else state_file()
    try:
        path.unlink()
    except OSError:
        pass


def pid_alive(pid: Any) -> bool:
    """Report whether a PID is still running, without signalling it."""
    try:
        os.kill(int(pid), 0)
    except (OSError, TypeError, ValueError):
        return False
    return True


def read_pauses(bag: Path) -> list[list[float]]:
    """Return when a recording was paused, [] when it never was."""
    found = (read_json(Path(bag) / PAUSES_FILE) or {}).get('pauses')
    try:
        return [[float(a), float(b)] for a, b in found or []]
    except (TypeError, ValueError):
        return []


def pauses_in(pauses: Sequence[Sequence[float]], start: float, end: float) -> list[list[float]]:
    """Return the parts of the pauses between two times, as seconds after `start`."""
    cut = ((max(a, start), min(b, end)) for a, b in pauses)
    return [[round(a - start, 3), round(b - start, 3)] for a, b in cut if b > a]


def recorded_sec(bag: Path, start: float, duration: float) -> float:
    """Return how long a bag was recording, its pauses left out."""
    paused = pauses_in(read_pauses(bag), start, start + duration)
    return max(0.0, duration - sum(b - a for a, b in paused))


def summarize_topics(counts: dict[str, int], duration_sec: float) -> list[dict[str, Any]]:
    """
    Build per-topic rows of message count and mean rate.

    Sorted by count, descending, so the topics that dominate a bag come first.
    """
    rows = []
    for topic, count in counts.items():
        rate = (count / duration_sec) if duration_sec > 0 else 0.0
        rows.append({'topic': topic, 'count': count, 'hz': rate})
    return sorted(rows, key=lambda r: r['count'], reverse=True)


def active_state() -> dict[str, Any] | None:
    """
    Return the running recording's state, clearing it when the process is gone.

    A recorder that died (OOM, a reboot mid-run) leaves a state file behind;
    it is cleared here so stop and status report "not recording".
    """
    state = read_state()
    if state is None:
        return None
    if not (pid_alive(state.get('pid')) or pid_alive(state.get('recorder_pid'))):
        clear_state()
        return None
    return state


def owner_name(kind: str | None) -> str:
    from racecar_neo_ros2_driver import record_lease

    return record_lease.KINDS.get(kind or 'cli', kind or '')


def lease_holder() -> Any:
    """Return the record lease holder (a calibration run included), or None."""
    from racecar_neo_ros2_driver import record_lease

    return record_lease.holder()


def write_json(path: Path, data: Mapping[str, Any]) -> None:
    from racecar_neo_ros2_driver import fileio

    fileio.write_atomic(path, json.dumps(data, indent=2) + '\n')


def read_json(path: Path) -> dict[str, Any] | None:
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def read_recording(bag: Path) -> dict[str, Any]:
    """Return a bag's recording.json, {} without one."""
    return read_json(Path(bag) / RECORDING_FILE) or {}


def update_recording(bag: Path, **fields: Any) -> bool:
    """Merge fields into a bag's recording.json; False while the folder does not exist."""
    bag = Path(bag)
    if not bag.is_dir():
        return False
    write_json(bag / RECORDING_FILE, {**read_recording(bag), **fields})
    return True


def storage_files(bag: Path) -> list[Path]:
    """Return the bag's storage files (one per split)."""
    if not Path(bag).is_dir():
        return []
    return sorted(p for p in Path(bag).iterdir() if p.suffix in ('.mcap', '.db3'))


def subscribed(stdout: str | Path | None, topics: Sequence[str]) -> int:
    """Count the asked topics the recorder reports subscribing to."""
    try:
        text = Path(stdout).read_text(errors='replace') if stdout else ''
    except OSError:
        return 0
    return sum(f"Subscribed to topic '{t}'" in text for t in topics)


def status_record(state: Mapping[str, Any], min_free: float = 0.0) -> dict[str, Any]:
    """
    Return the one status record of a running recording.

    Read by `racecar log status`, the supervisor's status file, and the pages.
    seconds_to_floor is the time until free space reaches `min_free`, None
    when the rate is zero or it is over a day.
    """
    bag = Path(state['bag'])
    now = progress(state)
    rate = now['rate_bytes_per_sec']
    left = max(0.0, now['free_bytes'] - min_free) / rate if rate > 0 else None
    topics = list(state.get('topics') or [])
    meta = read_recording(bag)
    return {
        'recording': True,
        'bag': str(bag),
        'name': state.get('name', bag.name),
        'owner': state.get('owner', 'cli'),
        'owner_name': owner_name(state.get('owner')),
        'pid': state.get('pid'),
        'started': state.get('started'),
        'elapsed_sec': now['elapsed_sec'],
        'size_bytes': now['size_bytes'],
        'rate_bytes_per_sec': rate,
        'free_bytes': now['free_bytes'],
        'seconds_to_floor': None if left is None or left >= DAY_SEC else left,
        'files': len(storage_files(bag)),
        'groups': list(state.get('groups') or []),
        'topics': topics or 'all',
        'subscribed': subscribed(state.get('stdout'), topics) if topics else None,
        'asked': len(topics) if topics else None,
        'limits': dict(state.get('limits') or {}),
        'notes': meta.get('notes', state.get('notes', '')),
        'surface': meta.get('surface', state.get('surface', '')),
    }


def read_metadata_yaml(bag: Path) -> dict[str, Any]:
    """Return rosbag2's metadata.yaml contents, {} before the bag is finalized."""
    import yaml

    # libyaml's loader is about ten times faster; metadata.yaml spells out every message type.
    loader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
    try:
        raw = yaml.load((Path(bag) / 'metadata.yaml').read_text(), Loader=loader) or {}
    except (OSError, yaml.YAMLError):
        return {}
    return raw.get('rosbag2_bagfile_information') or {}


def is_calibration(bag: Path, meta: Mapping[str, Any] | None = None) -> bool:
    meta = read_recording(bag) if meta is None else meta
    return meta.get('owner') == 'calibration' or bool(CALIBRATION_NAME.match(Path(bag).name))


def started_at(info: Mapping[str, Any], meta: Mapping[str, Any]) -> float | None:
    """Return when a bag begins (seconds since 1970), None before it is finalized."""
    ns = (info.get('starting_time') or {}).get('nanoseconds_since_epoch')
    return ns / 1e9 if ns else meta.get('started')


def bag_row(bag: Path, recording: str | None = None) -> dict[str, Any]:
    """Return one bag as `list --json` gives it."""
    from racecar_neo_ros2_driver import mission_data

    info = read_metadata_yaml(bag)
    meta = read_recording(bag)
    duration = (info.get('duration') or {}).get('nanoseconds')
    files = (mission_data.EVENTS_FILE, mission_data.MISSION_FILE)
    mission = any((bag / f).exists() for f in files)
    return {
        'name': bag.name,
        'path': str(bag),
        'start': started_at(info, meta),
        'size_bytes': dir_size(bag),
        'modified': recorded_at(bag)[0],
        'duration_sec': duration / 1e9 if duration is not None else None,
        'messages': info.get('message_count'),
        'topics': len(info.get('topics_with_message_count') or []) or None,
        'storage': info.get('storage_identifier'),
        'files': len(storage_files(bag)),
        'owner': meta.get('owner'),
        'mission': mission,
        'map': meta.get('map'),
        'mapping_session': None if meta.get('source') else meta.get('mapping_session'),
        'calibration': is_calibration(bag, meta),
        'notes': meta.get('notes', ''),
        'surface': meta.get('surface', ''),
        'ended': meta.get('ended_reason'),
        'recording': recording is not None and str(bag) == recording,
    }


def recorded_at(bag: Path) -> tuple[float, float]:
    """
    Return a bag's sort key: when it was recorded, then when it was written.

    The time in its name, else its metadata's date. The folder's own date moves
    whenever a review file is saved in it. A cut keeps its source's name, so the
    second part puts it above the source.
    """
    meta = bag / 'metadata.yaml'
    wrote = (meta if meta.is_file() else bag).stat().st_mtime
    try:
        return time.mktime(time.strptime(bag.name[:15], TIMESTAMP_FMT)), wrote
    except (ValueError, OverflowError):
        return wrote, wrote


def list_bags(root: Path) -> list[Path]:
    """Return the bag folders under the root, newest first."""
    bags = [p for p in root.iterdir() if p.is_dir()] if root.is_dir() else []
    return sorted(bags, key=recorded_at, reverse=True)


def current_bag() -> str | None:
    state = active_state()
    return state['bag'] if state else None


def space_report(root: Path) -> dict[str, Any]:
    """Return free space on the bag drive, whether it warrants a warning, and the largest bags."""
    try:
        usage = shutil.disk_usage(root)
    except OSError:
        return {'root': str(root), 'free_bytes': None, 'total_bytes': None, 'used': None,
                'low': False, 'largest': []}  # fmt: skip
    used = (usage.total - usage.free) / usage.total if usage.total else 0.0
    sizes = [(dir_size(b), b) for b in list_bags(root)]
    largest = sorted(sizes, key=lambda s: s[0], reverse=True)[:LARGEST]
    return {
        'root': str(root),
        'free_bytes': usage.free,
        'total_bytes': usage.total,
        'used': used,
        'low': used >= WARN_USED or usage.free < WARN_FREE_BYTES,
        'largest': [{'name': b.name, 'size_bytes': s} for s, b in largest],
    }


# ---------------------------------------------------------------- subcommands


def min_free_bytes() -> float:
    from racecar_neo_ros2_driver import mission_data

    return mission_data.min_free_bytes(mission_data.load_config())


def resolve_topics(groups: Sequence[str], topics: Sequence[str]) -> tuple[list[str], str | None]:
    """Return the topics of the groups plus the named ones, each once, or an error."""
    from racecar_neo_ros2_driver import mission_data

    config = mission_data.load_config()
    unknown = [g for g in groups if g not in config['groups']]
    if unknown:
        return [], f'no such group: {", ".join(unknown)} (see racecar log groups)'
    out = mission_data.topics(config, groups)
    out += [t for t in topics if t and t not in out]
    return out, None


def start_spec(args: argparse.Namespace) -> tuple[dict[str, Any] | None, str | None]:
    """Turn start's arguments and the saved defaults into the supervisor's spec, or an error."""
    cfg = load_config()
    groups = [g for g in ','.join(args.groups or []).split(',') if g]
    named = args.topics or (cfg.get('TOPICS', '').split(',') if cfg.get('TOPICS') else [])
    if groups:
        named = args.topics or []
    topics, problem = resolve_topics(groups, [t for t in named if t])
    if problem:
        return None, problem
    storage = args.storage or cfg.get('STORAGE', DEFAULT_STORAGE)
    compression = args.compression or cfg.get('COMPRESSION', 'none')
    if compression != 'none' and storage != 'mcap':
        return None, f'{compression} compression needs mcap storage'
    limits: dict[str, float] = {}
    try:
        for key, text, kind in (
            ('split_bytes', args.split_size, 'size'),
            ('split_sec', args.split_time, 'time'),
            ('stop_bytes', args.stop_size, 'size'),
            ('stop_sec', args.stop_after, 'time'),
        ):
            if text:
                limits[key] = parse_amount(text, kind)
        topics = without_excluded(topics, args.exclude or [])
    except ValueError as exc:
        return None, str(exc)
    return {
        'groups': groups,
        'topics': topics,
        'exclude': args.exclude or [],
        'storage': storage,
        'compression': compression,
        'limits': limits,
        'notes': args.notes or '',
        'surface': args.surface or '',
        'owner': args.owner,
        'map': args.map or '',
        'mapping_session': args.mapping_session or '',
    }, None


def recorder_error(stdout: str | Path) -> str:
    """Return the recorder's last line of output, '' without one."""
    try:
        lines = Path(stdout).read_text(errors='replace').strip().splitlines()
    except OSError:
        return ''
    return f'  {lines[-1]}\n' if lines else ''


def cmd_start(args: argparse.Namespace) -> int:
    """Start the supervisor, which records, and wait until it runs."""
    running = active_state()
    if running is not None:
        print(f"Recording by {owner_name(running.get('owner'))}.", file=sys.stderr)
        print('stop it first with: racecar log stop', file=sys.stderr)
        return 1
    held = lease_holder()
    if held is not None:
        from racecar_neo_ros2_driver import record_lease

        print(record_lease.refused(held), file=sys.stderr)
        return 1

    spec, problem = start_spec(args)
    if problem or spec is None:
        print(problem, file=sys.stderr)
        return 1
    cfg = load_config()
    if not (args.dir or cfg.get('DIR')):
        from racecar_neo_ros2_driver.data_root import session_problem

        problem = session_problem()
        if problem:
            print(problem, file=sys.stderr)
            return 1
    root = resolve_log_root(args.dir or cfg.get('DIR'))

    try:
        root.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f'cannot create {root}: {exc}', file=sys.stderr)
        return 1

    name = args.name or build_bag_name(args.test_name, time.time())
    bag = root / name
    if bag.exists():
        print(f'{bag} already exists', file=sys.stderr)
        return 1

    hint = storage_hint(root)
    if hint:
        print(f'note: {hint}')

    topics = spec['topics']
    warning = bandwidth_warning(topics, root)
    if warning:
        print(f'warning: {warning}')
        if not args.force:
            print('re-run with --force to record anyway.')
            return 1

    floor = min_free_bytes()
    try:
        free = shutil.disk_usage(root).free
    except OSError:
        free = 0
    if free < floor:
        print(f'not enough free space: {format_size(free)} free, '
              f'recording stops under {format_size(floor)}', file=sys.stderr)  # fmt: skip
        return 1

    config_text = storage_config_text(spec['compression'])
    storage_config = None
    if config_text:
        from racecar_neo_ros2_driver import fileio

        storage_config = fileio.write_atomic(storage_config_file(), config_text)
    limits = spec['limits']
    spec.update(
        name=name,
        bag=str(bag),
        stdout=str(root / f'{name}.record.log'),
        min_free=floor,
        argv=build_record_argv(
            bag,
            topics,
            spec['exclude'],
            spec['storage'],
            split_bytes=limits.get('split_bytes'),
            split_sec=limits.get('split_sec'),
            storage_config=storage_config,
            cache_bytes=cache_bytes(topics),
            node_name=args.node_name or '',
        ),
    )
    with open(spec['stdout'], 'wb') as out:
        proc = subprocess.Popen(
            [sys.executable, str(SUPERVISOR), json.dumps(spec)],
            stdout=out,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    deadline = time.time() + START_WAIT_SEC
    state = None
    # The recorder makes the bag folder once it accepts its arguments; before that it may quit.
    while time.time() < deadline and proc.poll() is None:
        state = read_state()
        if state is not None and state.get('pid') == proc.pid and bag.is_dir():
            break
        time.sleep(0.05)
    if state is None or state.get('pid') != proc.pid or not bag.is_dir():
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        held = lease_holder()
        from racecar_neo_ros2_driver import record_lease

        if held is not None and not held.owner.endswith(':' + name):
            print(record_lease.refused(held), file=sys.stderr)
        else:
            print('could not start the recorder', file=sys.stderr)
            print(recorder_error(spec['stdout']), end='', file=sys.stderr)
        return 1
    what = f'{len(topics)} topics' if topics else 'all topics'
    print(f'recording {what} to {bag}')
    print(f'  pid {proc.pid}; stop with: racecar log stop')
    return 0


def stop_running(state: Mapping[str, Any], timeout: float) -> None:
    """Send SIGINT to the recording's process group and wait for it to finish."""
    pids = [p for p in (state.get('pid'), state.get('recorder_pid')) if p]
    # SIGINT is what rosbag2 finalizes on. SIGTERM leaves the bag unindexed,
    # which ros2 bag info then refuses to read.
    for sig in (signal.SIGINT, signal.SIGTERM):
        for pid in pids:
            try:
                os.killpg(os.getpgid(int(pid)), sig)
                break
            except (OSError, ValueError):
                continue
        deadline = time.time() + (timeout if sig == signal.SIGINT else 2.0)
        while time.time() < deadline and any(pid_alive(p) for p in pids):
            time.sleep(0.2)
        if not any(pid_alive(p) for p in pids):
            return
        if sig == signal.SIGINT:
            print(f'recorder did not exit within {timeout:.0f}s; sending SIGTERM', file=sys.stderr)


def cmd_stop(args: argparse.Namespace) -> int:
    """Signal the recording and wait for rosbag2 to finalize the bag."""
    state = active_state()
    if state is None:
        held = lease_holder()
        if held is not None:
            from racecar_neo_ros2_driver import record_lease

            print(f'{record_lease.refused(held)} Stop it there.')
            return 1
        print('not recording')
        return 0

    stop_running(state, args.timeout)
    bag = Path(state['bag'])
    if read_state() is not None:  # the supervisor did not get to its own ending
        clear_state()
        update_recording(bag, ended=time.time(), ended_reason='stopped')
    size = dir_size(bag) if bag.exists() else 0
    elapsed = time.time() - state['started']
    print(f'stopped {bag.name}: {format_size(size)} over {format_duration(elapsed)}')
    print(f'  {bag}')
    return 0


MCAP_MAGIC = b'\x89MCAP0\r\n'
MCAP_CHANNEL = 0x04
MCAP_CHUNK = 0x06
MCAP_MESSAGE_INDEX = 0x07
MCAP_INDEX_ENTRY = 16  # timestamp and offset, 8 bytes each


class TopicCounter:
    """
    Messages per topic in a bag's files while they are written.

    MCAP: walks the record headers from where the last call stopped, reading
    only Channel records (topic names) and the Message Index after each chunk
    (its entry count), so chunk data is never decompressed. A chunk counts once
    it is flushed to the file. SQLite: a count per topic.
    """

    def __init__(self) -> None:
        self._mcap: dict[Path, tuple[int, dict[int, str], dict[int, int]]] = {}

    def counts(self, bag: Path) -> dict[str, int]:
        total: dict[str, int] = {}
        for path in storage_files(bag):
            found = self._scan_mcap(path) if path.suffix == '.mcap' else sqlite_counts(path)
            for topic, n in found.items():
                total[topic] = total.get(topic, 0) + n
        return total

    def _scan_mcap(self, path: Path) -> dict[str, int]:
        import struct

        offset, channels, counts = self._mcap.get(path, (len(MCAP_MAGIC), {}, {}))
        chunk = None  # offset and length of the chunk before the next message indexes
        try:
            with open(path, 'rb') as f:
                if f.read(len(MCAP_MAGIC)) != MCAP_MAGIC:
                    return {}
                size = os.fstat(f.fileno()).st_size
                while offset + 9 <= size:
                    f.seek(offset)
                    op, length = struct.unpack('<BQ', f.read(9))
                    if offset + 9 + length > size:
                        break
                    if op == MCAP_CHANNEL:
                        channels.update(channel_names(f.read(length)))
                    elif op == MCAP_CHUNK:
                        chunk = (offset + 9, length)
                    elif op == MCAP_MESSAGE_INDEX:
                        cid, n = struct.unpack('<HI', f.read(6))
                        counts[cid] = counts.get(cid, 0) + n // MCAP_INDEX_ENTRY
                        if cid not in channels and chunk is not None:
                            # While a file is written, channels are inside the chunks.
                            f.seek(chunk[0])
                            channels.update(chunk_channels(f.read(chunk[1])))
                            chunk = None
                    offset += 9 + length
        except (OSError, struct.error):
            pass
        self._mcap[path] = (offset, channels, counts)
        return {channels.get(cid, str(cid)): n for cid, n in counts.items()}


def channel_names(body: bytes) -> dict[int, str]:
    """Return {id: topic} of one MCAP Channel record body."""
    import struct

    cid, _schema, n = struct.unpack_from('<HHI', body)
    end = 8 + n
    return {cid: body[8:end].decode(errors='replace')}


def chunk_channels(body: bytes) -> dict[int, str]:
    """Return the Channel records inside one MCAP Chunk body (none, or lz4 compressed)."""
    import struct

    try:
        n = struct.unpack_from('<I', body, 28)[0]
        start = 32
        stop = start + n
        compression = body[start:stop].decode()
        length = struct.unpack_from('<Q', body, start + n)[0]
        begin = start + n + 8
        finish = begin + length
        records = body[begin:finish]
        if compression == 'lz4':
            import lz4.frame

            records = lz4.frame.decompress(records)
        elif compression:
            return {}
    except (struct.error, ImportError, RuntimeError, UnicodeDecodeError):
        return {}
    out: dict[int, str] = {}
    at = 0
    while at + 9 <= len(records):
        op, size = struct.unpack_from('<BQ', records, at)
        if op == MCAP_CHANNEL:
            end = at + 9 + size
            first = at + 9
            out.update(channel_names(records[first:end]))
        at += 9 + size
    return out


def sqlite_counts(path: Path) -> dict[str, int]:
    import sqlite3

    try:
        with sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=0.5) as db:
            rows = db.execute(
                'SELECT topics.name, COUNT(*) FROM messages '
                'JOIN topics ON messages.topic_id = topics.id GROUP BY topics.name'
            ).fetchall()
    except sqlite3.Error:
        return {}
    return {name: int(n) for name, n in rows}


class TopicRates:
    """Per-topic message counts and their rate over the last few seconds."""

    def __init__(self, window_sec: float = 5.0) -> None:
        self.counter = TopicCounter()
        self._window = window_sec
        self._seen: list[tuple[float, dict[str, int]]] = []

    def rows(
        self, bag: Path, asked: Sequence[str], now: float | None = None
    ) -> list[dict[str, Any]]:
        now = time.monotonic() if now is None else now
        counts = self.counter.counts(bag)
        self._seen = [s for s in self._seen if now - s[0] <= self._window] + [(now, counts)]
        start_t, start = self._seen[0]
        dt = now - start_t
        names = list(asked) + sorted(t for t in counts if t not in asked)
        return [
            {
                'topic': t,
                'messages': counts.get(t, 0),
                'hz': (counts.get(t, 0) - start.get(t, 0)) / dt if dt > 0 else None,
            }
            for t in names
        ]


def progress(state: Mapping[str, Any]) -> dict[str, Any]:
    """Return how far a recording is: elapsed_sec, size_bytes, rate_bytes_per_sec, free_bytes."""
    bag = Path(state['bag'])
    size = dir_size(bag) if bag.exists() else 0
    elapsed = time.time() - state['started']
    try:
        free = shutil.disk_usage(bag.parent).free
    except OSError:
        free = 0
    return {
        'elapsed_sec': elapsed,
        'size_bytes': size,
        'rate_bytes_per_sec': size / elapsed if elapsed > 0 else 0.0,
        'free_bytes': free,
    }


STATUS_FRESH_SEC = 3.0


def topic_counts(state: Mapping[str, Any], elapsed: float) -> list[dict[str, Any]]:
    """
    Return the per-topic counts of the running recording.

    The supervisor's status file has them with a rate over the last seconds;
    without a fresh one the bag is read here, with the mean rate.
    """
    try:
        fresh = time.time() - status_file().stat().st_mtime <= STATUS_FRESH_SEC
    except OSError:
        fresh = False
    saved = read_json(status_file()) if fresh else None
    if saved and saved.get('bag') == state['bag'] and 'topic_counts' in saved:
        return list(saved['topic_counts'])
    counts = TopicCounter().counts(Path(state['bag']))
    asked = list(state.get('topics') or [])
    names = asked + sorted(t for t in counts if t not in asked)
    return [
        {'topic': t, 'messages': counts.get(t, 0),
         'hz': counts.get(t, 0) / elapsed if elapsed > 0 else None}
        for t in names
    ]  # fmt: skip


def cmd_status(args: argparse.Namespace) -> int:
    """Report on the running recording without attaching to it."""
    state = active_state()
    if state is None:
        held = lease_holder()
        last = read_json(last_file())
        if args.json:
            out: dict[str, Any] = {'recording': held is not None}
            if held is not None:
                from racecar_neo_ros2_driver import record_lease

                out.update(owner=record_lease.kind_of(held.owner), owner_name=held.name)
            if last:
                out['last'] = last
            print(json.dumps(out))
            return 0
        if held is not None:
            print(f'recording by {held.name}')
            return 0
        print('not recording')
        if last and last.get('reason') not in (None, 'stopped'):
            print(f"  last     {last.get('name')}: {ENDINGS.get(last['reason'], last['reason'])}")
        return 0

    now = status_record(state, min_free_bytes())
    now['topic_counts'] = topic_counts(state, now['elapsed_sec'])
    if args.json:
        print(json.dumps(now, indent=2))
        return 0

    size, elapsed = now['size_bytes'], now['elapsed_sec']
    rate, free, left = now['rate_bytes_per_sec'], now['free_bytes'], now['seconds_to_floor']
    print(f"recording  {now['name']}")
    print(f"  bag      {now['bag']}")
    print(f"  by       {now['owner_name']}")
    print(f"  pid      {now['pid']}")
    print(f'  elapsed  {format_duration(elapsed)}')
    print(f'  size     {format_size(size)}  ({format_size(rate)}/s)')
    print(
        f'  free     {format_size(free)}'
        + (f'  (stops in about {format_duration(left)})' if left else '')
    )
    print(f"  files    {now['files']}")
    if now['asked']:
        print(f"  topics   {now['subscribed']} of {now['asked']} subscribed")
    else:
        print('  topics   all')
    for row in now['topic_counts']:
        hz = f"{row['hz']:>7.1f}" if row['hz'] is not None else ''
        print(f"    {row['topic']:<40} {row['messages']:>8} {hz}")
    if now['groups']:
        print(f"  groups   {', '.join(now['groups'])}")
    for key, label in (('stop_sec', 'stop after'), ('stop_bytes', 'stop at')):
        if now['limits'].get(key):
            value = now['limits'][key]
            text = format_duration(value) if key == 'stop_sec' else format_size(value)
            print(f'  {label:<8} {text}')
    return 0


def cmd_list(args: argparse.Namespace) -> int:
    """List recorded bags under the log root, newest first."""
    root = resolve_log_root(args.dir or load_config().get('DIR'))
    bags = list_bags(root)
    current = current_bag()
    if args.json:
        print(json.dumps([bag_row(b, current) for b in bags], indent=2))
        return 0
    if not root.is_dir():
        print(f'no bags: {root} does not exist')
        return 0
    if not bags:
        print(f'no bags in {root}')
        return 0
    print(f'{root}:')
    for bag in bags:
        mark = '*' if str(bag) == current else ' '
        print(f'  {mark} {bag.name:<44} {format_size(dir_size(bag))}')
    if current:
        print('\n* currently recording')
    return 0


def cmd_groups(args: argparse.Namespace) -> int:
    """List the topic groups that start --groups takes."""
    from racecar_neo_ros2_driver import mission_data

    config = mission_data.load_config()
    rows = [
        {
            'id': key,
            'name': str(g.get('name') or key),
            'kind': str(g.get('kind') or 'preset'),
            'user': bool(g.get('user')),
            'topics': list(g.get('topics') or []),
        }
        for key, g in config['groups'].items()
    ]
    if args.json:
        print(json.dumps(rows, indent=2))
        return 0
    for row in rows:
        print(f"  {row['id']:<16} {row['kind']:<9} {row['name']:<14} {', '.join(row['topics'])}")
    return 0


def cmd_preset(args: argparse.Namespace) -> int:
    """Save or delete a preset of your own (a topic group in the car profile)."""
    from racecar_neo_ros2_driver import mission_data

    if args.preset_action == 'save':
        try:
            key = mission_data.save_preset(args.name, args.topics)
        except ValueError as exc:
            print(exc, file=sys.stderr)
            return 1
        print(f'saved {key}: racecar log start --groups {key}')
        return 0
    key = (
        args.name
        if args.name.startswith(mission_data.PRESET_PREFIX)
        else (mission_data.preset_id(args.name))
    )
    if not mission_data.delete_preset(key):
        print(f'no preset of yours named {args.name}', file=sys.stderr)
        return 1
    print(f'deleted {key}')
    return 0


def bag_named(name: str, root: Path) -> Path | None:
    """Return the bag folder `name` directly under the root, or None."""
    if not name or '/' in name or name in ('.', '..'):
        return None
    bag = root / name
    return bag if bag.is_dir() else None


def cmd_note(args: argparse.Namespace) -> int:
    """Set a bag's notes or surface; the running bag before its folder exists too."""
    root = resolve_log_root(args.dir or load_config().get('DIR'))
    pairs = (('notes', args.text), ('surface', args.surface), ('map', args.map))
    fields = {k: v for k, v in pairs if v is not None}
    if not fields:
        print('nothing to set: give the notes, --surface or --map', file=sys.stderr)
        return 1
    state = active_state()
    if state is not None and state.get('name') == args.name:
        write_state({**state, **fields})
        update_recording(Path(state['bag']), **fields)
        return 0
    bag = bag_named(args.name, root)
    if bag is None:
        print(f'no such bag: {args.name}', file=sys.stderr)
        return 1
    update_recording(bag, **fields)
    return 0


def cmd_delete(args: argparse.Namespace) -> int:
    """Delete one bag folder and its recorder log, after a confirm."""
    root = resolve_log_root(args.dir or load_config().get('DIR'))
    bag = bag_named(args.name, root)
    if bag is None:
        print(f'no such bag: {args.name}', file=sys.stderr)
        return 1
    held = lease_holder()
    if str(bag) == current_bag() or (held is not None and held.owner.endswith(':' + bag.name)):
        print(f'{bag.name} is recording. Stop it first.', file=sys.stderr)
        return 1
    if not args.yes:
        if not sys.stdin.isatty():
            print('pass --yes to delete without a prompt', file=sys.stderr)
            return 1
        if input(f'Delete {bag.name}? [y/N] ').strip().lower() not in ('y', 'yes'):
            return 1
    size = dir_size(bag)
    shutil.rmtree(bag)
    (root / f'{bag.name}.record.log').unlink(missing_ok=True)
    print(f'deleted {bag.name} ({format_size(size)})')
    return 0


def cmd_space(args: argparse.Namespace) -> int:
    """Report free space on the bag drive and the largest bags."""
    root = resolve_log_root(args.dir or load_config().get('DIR'))
    report = space_report(root)
    if args.json:
        print(json.dumps(report, indent=2))
        return 0
    if report['free_bytes'] is None:
        print(f'no bags: {root} does not exist')
        return 0
    print(f'{root}')
    print(
        f"  free     {format_size(report['free_bytes'])} of {format_size(report['total_bytes'])}"
        f" ({report['used'] * 100:.0f}% used)"
    )
    if report['low']:
        print('  storage low')
    if report['largest']:
        print('  largest')
        for row in report['largest']:
            print(f"    {row['name']:<44} {format_size(row['size_bytes'])}")
    return 0


def _read_metadata(bag: Path) -> Any:
    """Read a bag's metadata via rosbag2_py, or None when it cannot be read."""
    try:
        import rosbag2_py
    except ImportError:
        return None
    try:
        return rosbag2_py.Info().read_metadata(str(bag), '')
    except (RuntimeError, OSError):
        return None


def cmd_analyze(args: argparse.Namespace) -> int:
    """Summarize a bag: duration, size, and per-topic counts and rates."""
    try:
        bag = find_bag(args.bag)
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        return 1

    if not bag.is_dir():
        print(f'no such bag: {bag}', file=sys.stderr)
        return 1

    if getattr(args, 'summary', False):
        import bag_review

        try:
            bag_review.summary(bag, rebuild=True)
        except bag_review.PackageError as exc:
            print(exc, file=sys.stderr)
            return 1
    meta = _read_metadata(bag)
    if meta is None:
        print(f'cannot read bag metadata for {bag}', file=sys.stderr)
        return 1

    duration = meta.duration.nanoseconds / 1e9
    counts = {t.topic_metadata.name: t.message_count for t in meta.topics_with_message_count}
    recorded = recorded_sec(bag, meta.starting_time.nanoseconds / 1e9, duration)
    rows = summarize_topics(counts, recorded)
    size = dir_size(bag)

    from racecar_neo_ros2_driver import mission_data

    events = mission_data.read_events(bag)
    mission = mission_data.summarize(events) if events else None

    if args.json:
        print(
            json.dumps(
                {
                    'bag': str(bag),
                    'duration_sec': duration,
                    'recorded_sec': round(recorded, 3),
                    'size_bytes': size,
                    'messages': meta.message_count,
                    'topics': rows,
                    **({'mission': mission} if mission else {}),
                },
                indent=2,
            )
        )
        return 0

    print(f'{bag.name}')
    print(f'  path      {bag}')
    paused = f' ({format_duration(duration - recorded)} paused)' if duration > recorded else ''
    print(f'  duration  {format_duration(duration)}{paused}')
    print(f'  size      {format_size(size)}')
    print(f'  messages  {meta.message_count}')
    print(f'  topics    {len(rows)}')
    if rows:
        print()
        print(f'  {"topic":<40} {"messages":>10} {"mean Hz":>9}')
        for row in rows:
            print(f'  {row["topic"]:<40} {row["count"]:>10} {row["hz"]:>9.1f}')
    empty = [r['topic'] for r in rows if r['count'] == 0]
    if empty:
        print(f'\n  {len(empty)} topic(s) recorded no messages: {", ".join(empty)}')
    if mission:
        print()
        print('\n'.join(mission_data.summary_lines(mission)))
    return 0


def _bag_arg(name: str, args: argparse.Namespace) -> Path | None:
    root = resolve_log_root(getattr(args, 'dir', None) or load_config().get('DIR'))
    bag = bag_named(name, root)
    if bag is None:
        print(f'no such bag: {name}', file=sys.stderr)
    elif str(bag) == current_bag():
        print(f'{bag.name} is recording. Stop it first.', file=sys.stderr)
        return None
    return bag


def free_names(bag: Path, names: Any) -> list[str]:
    """Return names(''), else names('2'), names('3'), ... whose bags do not exist yet."""
    for n in ['', *(str(k) for k in range(2, 100))]:
        found = names(n)
        if not any((bag.parent / name).exists() for name in found):
            return found
    raise ValueError('too many cuts of this recording')


def cmd_export(args: argparse.Namespace) -> int:
    """Write a bag's data package (.zip with manifest.json) to a folder."""
    import bag_review

    bag = _bag_arg(args.name, args)
    if bag is None:
        return 1
    folder = Path(args.to).expanduser()
    target = folder / f'{bag.name}.zip'
    try:
        need = bag_review.package_size(bag)
        free = shutil.disk_usage(folder).free
    except (OSError, bag_review.PackageError) as exc:
        print(exc, file=sys.stderr)
        return 1
    if need > free:
        print(f'not enough space in {folder}: {format_size(need)} needed, '
              f'{format_size(free)} free', file=sys.stderr)  # fmt: skip
        return 1
    try:
        with open(target, 'xb') as out:
            bag_review.write_package(bag, out, bag_review.firmware_now())
    except FileExistsError:
        print(f'{target} already exists', file=sys.stderr)
        return 1
    except bag_review.PackageError as exc:
        target.unlink(missing_ok=True)
        print(exc, file=sys.stderr)
        return 1
    print(f'exported {target} ({format_size(target.stat().st_size)})')
    return 0


def cmd_cut(args: argparse.Namespace) -> int:
    """Trim a bag to a time range, or split it at times; new bags beside it."""
    import bag_review

    bag = _bag_arg(args.name, args)
    if bag is None:
        return 1
    duration = (read_metadata_yaml(bag).get('duration') or {}).get('nanoseconds')
    end = (duration or 0) / 1e9 + 1.0
    try:
        if args.action == 'trim':
            lo, hi = args.start, args.end if args.end is not None else end
            if not 0 <= lo < hi:
                raise ValueError('--from must be before --to')
            ranges = [(lo, hi)]
            word = sanitize_name(args.name_as) if args.name_as else 'trim'
            names = free_names(bag, lambda n: [f'{bag.name}_{word}{n}'])
        else:
            cuts = bag_review.parse_cuts(args.at)
            edges = [0.0, *cuts, end]
            ranges = list(zip(edges[:-1], edges[1:], strict=True))
            names = free_names(
                bag, lambda n: [f'{bag.name}{n}_part{k + 1}' for k in range(len(ranges))]
            )
        outs = bag_review.cut(bag, ranges, names, getattr(args, 'topics', None) or None)
    except (ValueError, bag_review.PackageError) as exc:
        print(exc, file=sys.stderr)
        return 1
    for out in outs:
        print(f'wrote {out.name} ({format_size(dir_size(out))})')
    return 0


def cmd_csv(args: argparse.Namespace) -> int:
    """Write a plot's full-rate values to a CSV file, or list the bag's plots."""
    import bag_review

    bag = _bag_arg(args.name, args)
    if bag is None:
        return 1
    try:
        data = bag_review.summary(bag)
    except bag_review.PackageError as exc:
        print(exc, file=sys.stderr)
        return 1
    plots = {p['id']: p for p in data['plots']}
    if args.plot not in plots:
        if args.plot:
            print(f'no such plot in {bag.name}: {args.plot}', file=sys.stderr)
        for key, p in plots.items():
            print(f"  {key:<12} {p['title']:<24} {', '.join(p['topics'])}")
        return 1 if args.plot else 0
    end = args.end if args.end is not None else data['duration_sec'] + 1.0
    if not 0 <= args.start < end:
        print('--from must be before --to', file=sys.stderr)
        return 1
    target = Path(args.out).expanduser() if args.out else Path(f'{bag.name}_{args.plot}.csv')
    try:
        with open(target, 'x', encoding='utf-8') as out:
            out.write(bag_review.plot_csv(bag, args.plot, args.start, end) or '')
    except OSError as exc:
        print(f'cannot write {target}: {exc.strerror}', file=sys.stderr)
        return 1
    print(f'wrote {target}')
    return 0


def cmd_config(args: argparse.Namespace) -> int:
    """Show, set, or clear the persisted defaults."""
    if args.reset:
        try:
            config_file().unlink()
            print(f'cleared {config_file()}')
        except OSError:
            print('nothing to clear')
        return 0

    cfg = load_config()
    changed = False
    for key, value in (
        ('TOPICS', args.topics_csv),
        ('DIR', args.dir),
        ('STORAGE', args.storage),
        ('COMPRESSION', args.compression),
    ):
        if value is not None:
            cfg[key] = value
            changed = True
    if changed:
        save_config(cfg)

    root = resolve_log_root(cfg.get('DIR'))
    print(f'topics   {cfg.get("TOPICS") or "all"}')
    print(f'dir      {cfg.get("DIR") or f"{root}  (resolved)"}')
    print(f'storage  {cfg.get("STORAGE", DEFAULT_STORAGE)}')
    print(f'compress {cfg.get("COMPRESSION", "none")}')
    print(f'config   {config_file()}')
    hint = storage_hint(root)
    if hint:
        print(f'\nnote: {hint}')
    return 0


def build_parser() -> argparse.ArgumentParser:
    """Assemble the argument parser for every `racecar log` subcommand."""
    parser = argparse.ArgumentParser(
        prog='racecar log',
        description='Record and analyze ROS 2 bags.',
    )
    sub = parser.add_subparsers(dest='action')

    start = sub.add_parser('start', help='start recording')
    start.add_argument(
        'test_name', nargs='?', default='run', help='name appended after the timestamp'
    )
    start.add_argument('--topics', nargs='*', help='topics to record (default: all)')
    start.add_argument(
        '--groups', nargs='*', help='topic groups to record, from racecar log groups'
    )
    start.add_argument('--exclude', nargs='*', help='regex of topics to skip')
    start.add_argument('--dir', help='bag root (default: bags/ under the data root)')
    start.add_argument('--name', help='full bag name, replacing timestamp_testname')
    start.add_argument('--storage', choices=('mcap', 'sqlite3'), help='storage plugin')
    start.add_argument('--compression', choices=COMPRESSIONS, help='mcap chunk compression')
    start.add_argument('--split-size', help='start a new file at this size, such as 500mb')
    start.add_argument('--split-time', help='start a new file after this time, such as 5m')
    start.add_argument('--stop-size', help='stop at this size, such as 2gb')
    start.add_argument('--stop-after', help='stop after this time, such as 10m')
    start.add_argument('--notes', help='notes saved with the recording')
    start.add_argument('--surface', help='the surface driven on, such as wood floor')
    start.add_argument('--owner', choices=OWNERS, default='cli', help=argparse.SUPPRESS)
    # The recorder's ROS name; its pause and resume services are under it.
    start.add_argument('--node-name', help=argparse.SUPPRESS)
    start.add_argument('--map', help=argparse.SUPPRESS)
    # The recording stops when this mapping run ends.
    start.add_argument('--mapping-session', help=argparse.SUPPRESS)
    start.add_argument(
        '--force', action='store_true', help='record even when the rate outruns the disk'
    )
    start.set_defaults(func=cmd_start)

    stop = sub.add_parser('stop', help='stop the running recording')
    stop.add_argument(
        '--timeout',
        type=float,
        default=15.0,
        help='seconds to wait for a clean finalize (default 15)',
    )
    stop.set_defaults(func=cmd_stop)

    status = sub.add_parser('status', help='size and progress of the running bag')
    status.add_argument('--json', action='store_true')
    status.set_defaults(func=cmd_status)

    listing = sub.add_parser('list', help='list recorded bags')
    listing.add_argument('--dir')
    listing.add_argument('--json', action='store_true')
    listing.set_defaults(func=cmd_list)

    groups = sub.add_parser('groups', help='list the topic groups')
    groups.add_argument('--json', action='store_true')
    groups.set_defaults(func=cmd_groups)

    preset = sub.add_parser('preset', help='save or delete a topic preset of your own')
    preset_sub = preset.add_subparsers(dest='preset_action', required=True)
    save = preset_sub.add_parser('save', help='save topics as a preset')
    save.add_argument('name')
    save.add_argument('topics', nargs='+')
    save.set_defaults(func=cmd_preset)
    remove = preset_sub.add_parser('delete', help='delete a preset of yours')
    remove.add_argument('name')
    remove.set_defaults(func=cmd_preset)

    note = sub.add_parser('note', help='set the notes or surface of a bag')
    note.add_argument('name')
    note.add_argument('text', nargs='?')
    note.add_argument('--surface')
    note.add_argument('--map', help='the saved map the recording ran on, for its package')
    note.add_argument('--dir')
    note.set_defaults(func=cmd_note)

    delete = sub.add_parser('delete', help='delete one bag')
    delete.add_argument('name')
    delete.add_argument('--yes', action='store_true', help='skip the prompt')
    delete.add_argument('--dir')
    delete.set_defaults(func=cmd_delete)

    export = sub.add_parser('export', help='write a bag as a data package (.zip)')
    export.add_argument('name')
    export.add_argument('--to', default='.', help='folder for <bag>.zip (default: here)')
    export.add_argument('--dir')
    export.set_defaults(func=cmd_export)

    trim = sub.add_parser('trim', help='keep a time range of a bag, as a new bag')
    trim.add_argument('name')
    trim.add_argument('--from', dest='start', type=float, default=0.0, help='seconds from start')
    trim.add_argument('--to', dest='end', type=float, help='seconds from start (default: end)')
    trim.add_argument('--topics', nargs='+', help='keep these topics alone')
    trim.add_argument('--as', dest='name_as', help='name added to the bag (default: trim)')
    trim.add_argument('--dir')
    trim.set_defaults(func=cmd_cut, action='trim')

    split = sub.add_parser('split', help='cut a bag into new bags at times')
    split.add_argument('name')
    split.add_argument('--at', required=True, help='seconds from start, such as 30,75')
    split.add_argument('--dir')
    split.set_defaults(func=cmd_cut, action='split')

    table = sub.add_parser('csv', help="write a plot's values as CSV")
    table.add_argument('name')
    table.add_argument('plot', nargs='?', help='a plot of the bag; without it, lists them')
    table.add_argument('--from', dest='start', type=float, default=0.0, help='seconds from start')
    table.add_argument('--to', dest='end', type=float, help='seconds from start (default: end)')
    table.add_argument('--out', help='file to write (default: <bag>_<plot>.csv here)')
    table.add_argument('--dir')
    table.set_defaults(func=cmd_csv)

    space = sub.add_parser('space', help='free space and the largest bags')
    space.add_argument('--dir')
    space.add_argument('--json', action='store_true')
    space.set_defaults(func=cmd_space)

    analyze = sub.add_parser('analyze', help='summarize a bag (default: newest)')
    analyze.add_argument('bag', nargs='?')
    analyze.add_argument('--json', action='store_true')
    analyze.add_argument(
        '--summary', action='store_true', help='also write summary.json for Data Capture'
    )
    analyze.set_defaults(func=cmd_analyze)

    config = sub.add_parser('config', help='show or set persisted defaults')
    config.add_argument('--topics', dest='topics_csv', help='comma-separated default topic list')
    config.add_argument('--dir', help='default bag root')
    config.add_argument('--storage', choices=('mcap', 'sqlite3'))
    config.add_argument('--compression', choices=COMPRESSIONS)
    config.add_argument('--reset', action='store_true')
    config.set_defaults(func=cmd_config)

    return parser


def main(argv: list[str] | None = None) -> int:
    """Dispatch a `racecar log` subcommand; status is the default."""
    parser = build_parser()
    args = parser.parse_args(argv)
    if not getattr(args, 'func', None):
        return cmd_status(argparse.Namespace(json=False))
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
