"""
/api/v1 on the Mapper: what a simulator may read and start on the car.

The Mapper's handler passes every /api/v1 request here. With Sim Link off
everything but info answers 503. A simulator may start, save and stop a
mapping run and a recording, and download recordings and saved maps. It
cannot drive, load, replace or delete a map, or delete a recording, and it
never stops what someone at the car started, except a mapping run or a
recording made by hand.

A refusal is {"ok": false, "reason", "message"}; REASONS gives each its
status. File and recording names are looked up in the folders' listings, so
no path comes from a request.
"""

from __future__ import annotations

from collections.abc import Callable
import datetime as dt
from pathlib import Path
import re
import sys
from typing import Any
from urllib.parse import unquote

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bag_api  # noqa: E402, I100  sibling scripts, after the path insert
import link_package  # noqa: E402
import map_control as mc  # noqa: E402
import racecar_log  # noqa: E402
from racecar_neo_ros2_driver import autonomy as au  # noqa: E402
from racecar_neo_ros2_driver import drive_lease, record_lease, simlink  # noqa: E402
from racecar_neo_ros2_driver.maps import map_root, valid_name  # noqa: E402
import webui  # noqa: E402

PREFIX = '/api/v1/'
REASONS = {
    'invalid': 400,
    'not_found': 404,
    'building': 409,
    'recording': 409,
    'busy': 409,
    'exists': 409,
    'driving': 409,
    'in_use': 409,
    'not_mapping': 409,
    'failed': 500,
    'link_off': 503,
    'storage': 507,
}
MAP_ACTIONS = ('start', 'save', 'stop')
# Fields of the page's own requests that a simulator may not send.
CLOSED_FIELDS = ('from', 'source', 'pose', 'global', 'search', 'localizer', 'replace', 'force')
RECORD = ('none', 'session')
CLIENT_MAX = 40
NAME_MAX = 64
BAG_NAME = re.compile(r'[A-Za-z0-9_-][A-Za-z0-9._-]*')
# A recording these started belongs to their own run.
RUN_OWNERS = ('planner', 'calibration')
FILE_TYPES = {'.pgm': 'image/x-portable-graymap', '.yaml': 'application/yaml'}
START_TIMEOUT_SEC = 25.0
STOP_TIMEOUT_SEC = 30.0


class Refusal(Exception):
    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason
        self.message = message


def iso(epoch: float | None) -> str | None:
    """Return a time as ISO 8601 with the car's zone."""
    if epoch is None:
        return None
    return dt.datetime.fromtimestamp(epoch).astimezone().isoformat(timespec='seconds')


def client_of(body: dict[str, Any]) -> str:
    client = bag_api.clean(body.get('client'), CLIENT_MAX)
    if not client:
        raise Refusal('invalid', 'client is missing')
    return client


# -- recordings --


def is_recording(name: str) -> bool:
    held = record_lease.holder()
    return name == Path(racecar_log.current_bag() or '').name or (
        held is not None and held.owner.endswith(f':{name}')
    )


def recording_view() -> dict[str, Any] | None:
    """Return what records now, or None. A calibration run gives its name alone."""
    state = racecar_log.active_state()
    if state is None:
        held = record_lease.holder()
        if held is None:
            return None
        return {'name': held.owner.partition(':')[2], 'by': held.name, 'elapsed_s': None,
                'size_bytes': None, 'topics': None}  # fmt: skip
    # The supervisor writes this record every second.
    record = racecar_log.read_json(racecar_log.status_file())
    if record is None or record.get('bag') != state['bag']:
        record = racecar_log.status_record(state)
    return {
        'name': record['name'],
        'by': record['owner_name'],
        'elapsed_s': round(record['elapsed_sec'], 1),
        'size_bytes': record['size_bytes'],
        'topics': record['topics'] if isinstance(record['topics'], list) else None,
    }


def kind_of(row: dict[str, Any]) -> str:
    return 'calibration' if row['calibration'] else 'mission' if row['mission'] else 'recording'


def start_recording(body: dict[str, Any]) -> dict[str, Any]:
    client_of(body)
    held = record_lease.holder()
    if held is not None or racecar_log.active_state() is not None:
        name = held.name if held is not None else 'another app'
        raise Refusal('recording', f'Recording by {name}')
    argv = ['start']
    if body.get('name'):
        argv.append(racecar_log.sanitize_name(bag_api.clean(body['name'], NAME_MAX)))
    argv += ['--groups', mc.RECORD_GROUP, '--owner', 'simlink']
    # Joined with =, so a value that begins with a dash is not read as an option.
    for key in ('notes', 'surface'):
        if bag_api.clean(body.get(key)):
            argv.append(f'--{key}={bag_api.clean(body[key])}')
    code, output = bag_api.run_log(*argv, timeout=START_TIMEOUT_SEC)
    state = racecar_log.active_state()
    if code != 0 or state is None:
        if 'Recording by' in output:
            raise Refusal('recording', output.strip().splitlines()[0].rstrip('.'))
        if 'not enough free space' in output:
            raise Refusal('storage', link_package.NO_SPACE)
        raise Refusal('failed', 'Could not start the recording')
    return {'ok': True, 'name': state['name']}


def stop_recording(body: dict[str, Any]) -> dict[str, Any]:
    client_of(body)
    state = racecar_log.active_state()
    held = record_lease.holder()
    owner = state.get('owner') if state else record_lease.kind_of(held.owner) if held else None
    if owner in RUN_OWNERS:
        raise Refusal('in_use', f'Recording by {racecar_log.owner_name(owner)}')
    if state is None:
        return {'ok': True, 'name': None}
    code, _ = bag_api.run_log('stop', timeout=STOP_TIMEOUT_SEC)
    if code != 0:
        raise Refusal('failed', 'Could not stop the recording')
    return {'ok': True, 'name': state['name']}


# -- maps --


def map_file(state: au.MapState, file: str) -> Path | None:
    """Return a map's file by its listed name: the saved one, or the autosave of an unsaved map."""
    if file == au.LAST_POSE_FILE:
        path = state.folder / file
    elif file in (f'{state.name}.pgm', f'{state.name}.yaml', au.META_FILE):
        path = (state.folder if state.saved else state.folder / au.AUTOSAVE_DIR) / file
    else:
        return None
    return path if path.is_file() else None


def map_time(text: Any) -> str | None:
    """Return a map's local time as ISO 8601 with the zone, or None."""
    for pattern in (au.TIME_FORMAT, '%Y%m%d-%H%M%S'):
        try:
            return iso(dt.datetime.strptime(str(text), pattern).timestamp())
        except ValueError:
            continue
    return None


def map_entry(state: au.MapState, recordings: dict[str, str]) -> dict[str, Any]:
    meta = state.meta if state.saved else state.autosave_meta
    folder = state.folder if state.saved else state.folder / au.AUTOSAVE_DIR
    size = mc.grid_size(folder, state.name)
    return {
        'name': state.name,
        'saved': state.saved,
        'autosave': state.autosaved,
        'created': map_time(meta.get('session')) or map_time(meta.get('saved')),
        'size_m': None if size is None else [round(size[0] * size[2], 2),
                                             round(size[1] * size[2], 2)],
        'resolution': None if size is None else size[2],
        'driver_version': meta.get('driver_version'),
        'session': False,
        'rgbd': False,
        'recording': recordings.get(str(meta.get('session'))),
    }  # fmt: skip


# -- requests --


class LinkApi:
    """Answers /api/v1 for the Mapper's viewer and job."""

    def __init__(self, viewer: Any, job: Any) -> None:
        self.viewer = viewer
        self.job = job
        self.bags = bag_api.Bags()
        self.packages = link_package.Packages()

    def get(self, handler: webui.AppHandler, path: str) -> None:
        if path == PREFIX + 'info':
            handler.send_json(self.viewer.car_info())
            return
        self._answer(handler, lambda: self._get(handler, path.removeprefix(PREFIX)))

    def post(self, handler: webui.AppHandler, path: str) -> None:
        routes: dict[str, Callable[[dict[str, Any]], dict[str, Any]]] = {
            'action': self.action,
            'recording': self.recording,
        }

        def run() -> dict[str, Any]:
            route = routes.get(path.removeprefix(PREFIX))
            if route is None:
                raise Refusal('not_found', 'No such address')
            try:
                body = handler.read_json()
            except ValueError:
                raise Refusal('invalid', 'Not a JSON object') from None
            return route(body)

        self._answer(handler, run)

    @staticmethod
    def _answer(handler: webui.AppHandler, run: Callable[[], dict[str, Any] | None]) -> None:
        """Send what `run` returns, or its refusal; None means it has answered itself."""
        try:
            if not simlink.link_on():
                raise Refusal('link_off', simlink.OFF_MESSAGE)
            data = run()
        except Refusal as exc:
            handler.send_json(
                {'ok': False, 'reason': exc.reason, 'message': exc.message}, REASONS[exc.reason]
            )
            return
        if data is not None:
            handler.send_json(data)

    def _get(self, handler: webui.AppHandler, path: str) -> dict[str, Any] | None:
        parts = [unquote(p) for p in path.split('/')]
        match parts:
            case ['state']:
                return {**self.viewer.link_state(), 'recording': recording_view(),
                        'job': self.job.link_state()}  # fmt: skip
            case ['recordings']:
                return {'recordings': self.recordings()}
            case ['recordings', name, 'package']:
                self._package(handler, name)
                return None
            case ['maps']:
                recordings = self._map_recordings()
                return {'maps': [map_entry(au.map_state(map_root(), n), recordings)
                                 for n in mc.map_names(map_root())]}  # fmt: skip
            case ['maps', name]:
                state = self._map(name)
                meta = state.meta if state.saved else state.autosave_meta
                return {**map_entry(state, self._map_recordings()), 'meta': meta}
            case ['maps', name, 'files', file]:
                found = map_file(self._map(name), file)
                if found is None:
                    raise Refusal('not_found', 'No such file')
                self._send_file(handler, found, FILE_TYPES[found.suffix],
                                webui.file_sha256(found))  # fmt: skip
                return None
        raise Refusal('not_found', 'No such address')

    @staticmethod
    def _send_file(handler: webui.AppHandler, path: Path, kind: str, sha256: str) -> None:
        try:
            handler.send_file(path, kind, sha256, download=path.name)
        except FileNotFoundError:
            raise Refusal('not_found', 'No such file') from None

    @staticmethod
    def _map(name: str) -> au.MapState:
        if name not in mc.map_names(map_root()):
            raise Refusal('not_found', 'No such map')
        return au.map_state(map_root(), name)

    def _map_recordings(self) -> dict[str, str]:
        """Return the recording of each mapping session."""
        rows = self.bags.view()['bags']
        return {r['mapping_session']: r['name'] for r in rows if r['mapping_session']}

    def recordings(self) -> list[dict[str, Any]]:
        """Return every recording, newest first."""
        root = bag_api.bag_root()
        return [
            {
                'name': r['name'],
                'start': iso(r['start']),
                'duration_s': None if r['duration_sec'] is None else round(r['duration_sec'], 3),
                'size_bytes': r['size_bytes'],
                'kind': kind_of(r),
                'map': r['map'] or None,
                'notes': r['notes'],
                'surface': r['surface'],
                'package': self.packages.view(root / r['name']),
            }
            for r in self.bags.view()['bags']
            if BAG_NAME.fullmatch(r['name'])
        ]

    def _package(self, handler: webui.AppHandler, name: str) -> None:
        bag = bag_api.find_bag(name) if BAG_NAME.fullmatch(name) else None
        if bag is None:
            raise Refusal('not_found', 'No such recording')
        if is_recording(name):
            raise Refusal('recording', 'Still recording')
        found = self.packages.ready(bag)
        if found is None:
            failed = self.packages.request(bag)
            if failed is None:
                raise Refusal('building', 'Building the package')
            code, message = failed
            reason = {link_package.EXIT_NO_SPACE: 'storage',
                      link_package.EXIT_REFUSED: 'invalid'}.get(code, 'failed')  # fmt: skip
            raise Refusal(reason, message)
        self._send_file(handler, found[0], 'application/zip', found[1]['sha256'])

    def action(self, body: dict[str, Any]) -> dict[str, Any]:
        """Start, save or stop a mapping run."""
        action = body.get('action')
        if action not in MAP_ACTIONS:
            raise Refusal('invalid', 'action must be start, save or stop')
        closed = [k for k in CLOSED_FIELDS if body.get(k) is not None]
        if closed:
            raise Refusal('invalid', f'{closed[0]} is not allowed over Sim Link')
        client = client_of(body)
        if body.get('confirm') is not True:
            raise Refusal('invalid', 'confirm must be true')
        argv = self._start_argv(body) if action == 'start' else [action]
        if self.job.running:
            raise Refusal('busy', 'Another change is running')
        if action == 'start':
            self._check_start(argv[1])
        elif mc.read_mode_file().get('AUTONOMY_MODE') != 'mapping' or not mc.unit_running():
            raise Refusal('not_mapping', 'The car is not mapping')
        if not self.job.start(argv, client):
            raise Refusal('busy', 'Another change is running')
        return {'ok': True, 'job': self.job.id}

    @staticmethod
    def _start_argv(body: dict[str, Any]) -> list[str]:
        name = body.get('name')
        if (
            not isinstance(name, str)
            or not valid_name(name)
            or name.startswith('-')  # the command would read it as an option
            or name in mc.RESERVED_NAMES
        ):
            raise Refusal('invalid', 'Map names use letters, digits, - and _')
        record = body.get('record') or 'none'
        if record not in RECORD:
            raise Refusal('invalid', 'record must be none or session')
        argv = ['start', name, '--if-idle']
        return [*argv, '--record'] if record == 'session' else argv

    @staticmethod
    def _check_start(name: str) -> None:
        if (map_root() / name).exists():
            raise Refusal('exists', f'{name} exists')
        if mc.unit_running():
            mode = mc.read_mode_file().get('AUTONOMY_MODE')
            what = 'Mapping' if mode == 'mapping' else 'Localization'
            raise Refusal('in_use', f'{what} is running')
        apps = mc.running_driving_apps()
        held = drive_lease.holder()
        if held is not None:
            apps = [*apps, held.name]
        if apps:
            raise Refusal('driving', f'{apps[0]} is driving')

    @staticmethod
    def recording(body: dict[str, Any]) -> dict[str, Any]:
        """Start or stop a recording."""
        if body.get('action') == 'start':
            return start_recording(body)
        if body.get('action') == 'stop':
            return stop_recording(body)
        raise Refusal('invalid', 'action must be start or stop')
