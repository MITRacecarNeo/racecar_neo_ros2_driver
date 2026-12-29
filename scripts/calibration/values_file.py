"""
Calibration values as one YAML file: step -> profile file -> values.

`text()` holds every value stored on this car. `read(text)` accepts such a
file, the stock table, or a file of the car profile (params/*.yaml), and rates
each step in it; `write(loaded, steps)` stores the chosen steps.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field
from datetime import datetime
import math
from pathlib import Path
import re
import socket
from typing import Any

import expected
from racecar_neo_ros2_driver import car_profile, data_root, steering
import stock
import yaml

MAX_BYTES = 32768
TABLE = steering.PREFIX
TABLE_KEYS = ('command', 'curvature_per_m', 'curvature_per_m_reverse', 'speed', 'trim', 'measured')
# Numbers in each list value; the steering table's lists only have to match.
LENGTHS = {
    'accelerometer.bias': 3,
    'accelerometer.scale': 3,
    'gyroscope.bias': 3,
    'magnetometer.hard_iron_bias': 3,
    'magnetometer.soft_iron_matrix.data': 9,
    'realsense_accel_bias': 3,
    'realsense_accel_scale': 3,
    'realsense_gyro_bias': 3,
}
# Values measured together: a file holds all of a step's or none.
WHOLE = ('imu', 'mag', 'realsense', 'camera')
Parts = dict[str, dict[str, Any]]


def key_files() -> dict[str, dict[str, str]]:
    """Return step -> {key: profile file} for every calibration value."""
    import calibrate

    out = {s.key: dict.fromkeys(s.keys, s.local_name) for s in calibrate.STEPS}
    out['mag']['magnetometer.soft_iron_matrix.data'] = 'lsm9ds1_mag_cal'
    out['steering'].update(dict.fromkeys((TABLE + k for k in TABLE_KEYS), 'steering_table'))
    return out


def current() -> dict[str, Parts]:
    """Return step -> profile file -> the values stored on this car."""
    import calibrate

    out: dict[str, Parts] = {}
    for step, keys in key_files().items():
        for key, name in keys.items():
            stored = calibrate.read_values(car_profile.param_path(name))
            if key in stored:
                out.setdefault(step, {}).setdefault(name, {})[key] = stored[key]
    return out


def flat(parts: Parts) -> dict[str, Any]:
    return {k: v for part in parts.values() for k, v in part.items()}


def car_name() -> str:
    """Return the host name, which setup makes unique; cars can share a profile name."""
    return socket.gethostname()


def text() -> str:
    """Return this car's calibration file."""
    head = {
        'car': car_name(),
        'saved': datetime.now().strftime('%Y-%m-%d %H:%M'),
    }
    body = yaml.safe_dump({**head, **current()}, sort_keys=False, default_flow_style=None)
    return '# RACECAR Neo calibration values\n' + body


def file_name() -> str:
    car = re.sub(r'[^A-Za-z0-9-]+', '-', car_name()).strip('-') or 'car'
    return f'{car}_calibration_{datetime.now():%Y%m%d_%H%M%S}.yaml'


def folder() -> Path:
    return data_root.data_dir('calibration')


def saved() -> list[Path]:
    """Return the calibration files on this car, newest first."""
    files = [p for p in folder().glob('*.yaml') if p.is_file()]
    return sorted(files, key=lambda p: p.stat().st_mtime, reverse=True)


def save(path: Path | None = None) -> Path:
    path = path or folder() / file_name()
    path.write_text(text())
    return path


@dataclass
class Loaded:
    """A calibration file's values by step, with what is wrong in each."""

    car: str = ''
    saved: str = ''
    steps: dict[str, Parts] = field(default_factory=dict)
    # step -> [{key, why, limits?}]; a step with a problem is not written.
    problems: dict[str, list[dict[str, Any]]] = field(default_factory=dict)
    warnings: dict[str, list[dict[str, Any]]] = field(default_factory=dict)
    unknown: list[str] = field(default_factory=list)


def _leaves(data: dict[Any, Any], path: str = '') -> Iterator[tuple[str, str, Any]]:
    """Yield (key, dotted path, value) of every value in nested mappings."""
    for key, value in data.items():
        where = f'{path}.{key}' if path else str(key)
        if isinstance(value, dict):
            yield from _leaves(value, where)
        else:
            yield str(key), where, value


def _number(value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        raise ValueError
    number = float(value)
    if not math.isfinite(number):
        raise ValueError
    return value if isinstance(value, (int, float)) else number


def _clean(key: str, value: Any) -> tuple[Any, str]:
    """Return the value as the tools write it, and what is wrong with it."""
    if key == TABLE + 'measured':
        return str(value), ''
    try:
        if key in LENGTHS or key.startswith(TABLE) and isinstance(value, list):
            size = LENGTHS.get(key)
            if not isinstance(value, list) or (size and len(value) != size):
                return value, f'needs {size} numbers'
            return [_number(v) for v in value], ''
        return _number(value), ''
    except ValueError:
        return value, 'not a number'


def _table_problem(values: dict[str, Any]) -> str:
    command, curvature = values.get(TABLE + 'command'), values.get(TABLE + 'curvature_per_m')
    if not isinstance(command, list) or not isinstance(curvature, list):
        return 'needs commands and curvatures'
    reverse = values.get(TABLE + 'curvature_per_m_reverse')
    for table in (curvature, reverse):
        if table is None:
            continue
        if not isinstance(table, list) or len(table) != len(command):
            return 'needs one curvature for each command'
        if problem := steering.table_problem(command, table):
            return problem
    return ''


def read(raw: str) -> Loaded:
    """Return the values in a calibration file; ValueError says why it cannot be used."""
    if len(raw.encode()) > MAX_BYTES:
        raise ValueError('The file is too large.')
    try:
        # An alias can expand to any size, and no calibration file has one.
        if any(isinstance(e, yaml.AliasEvent) for e in yaml.parse(raw, Loader=yaml.SafeLoader)):
            raise ValueError('The file is not a calibration file.')
        data = yaml.safe_load(raw)
    except (yaml.YAMLError, RecursionError) as exc:
        raise ValueError('The file is not readable YAML.') from exc
    if not isinstance(data, dict):
        raise ValueError('The file has no calibration values.')
    out = Loaded(str(data.pop('car', '') or ''), str(data.pop('saved', '') or ''))
    where = {k: (step, name) for step, keys in key_files().items() for k, name in keys.items()}
    for key, path, value in _leaves(data):
        if key not in where:
            out.unknown.append(path)
            continue
        step, name = where[key]
        clean, why = _clean(key, value)
        out.steps.setdefault(step, {}).setdefault(name, {})[key] = clean
        if why:
            out.problems.setdefault(step, []).append({'key': key, 'why': why})
    if not out.steps:
        raise ValueError('The file has no calibration values.')
    for step in out.steps:
        _rate(step, out)
    return out


def _rate(step: str, out: Loaded) -> None:
    values = flat(out.steps[step])
    bad = out.problems.get(step, [])
    if step in WHOLE:
        bad += [{'key': k, 'why': 'missing'} for k in key_files()[step] if k not in values]
    table = out.steps[step].get('steering_table')
    if table is not None and not bad and (why := _table_problem(table)):
        bad.append({'key': TABLE.rstrip('.'), 'why': why})
    if not bad:
        rated = expected.verdicts(values)
        bad += [
            {'key': r['key'], 'why': 'outside', 'limits': r['fail']}
            for r in rated
            if r['verdict'] == expected.FAIL
        ]
        warn = [
            {'key': r['key'], 'why': 'outside', 'limits': r['warn']}
            for r in rated
            if r['verdict'] == expected.WARN
        ]
        if warn:
            out.warnings[step] = warn
    if bad:
        out.problems[step] = bad


def changed(loaded: Loaded) -> list[str]:
    """Return the steps whose values differ from this car's."""
    now = current()
    out = []
    for step, parts in loaded.steps.items():
        have = flat(now.get(step, {}))
        if any(have.get(k) != v for k, v in flat(parts).items()):
            out.append(step)
    return out


def write(loaded: Loaded, steps: list[str]) -> list[Path]:
    """Store the steps' values in the car profile; return the files written."""
    refused = [s for s in steps if s in loaded.problems or s not in loaded.steps]
    if refused:
        raise ValueError(f'cannot be loaded: {", ".join(refused)}')
    origin = f' of {loaded.car}' if loaded.car else ''
    header = f'# Calibration values{origin} from a file, {datetime.now():%Y-%m-%d %H:%M:%S}.\n'
    header = header.encode('ascii', 'replace').decode().replace('\r', ' ')
    return [path for s in steps for path in stock.write(loaded.steps[s], header)]
