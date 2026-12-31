"""
Modules programs: behaviors joined into a state machine, checked and completed.

A program is what the file holds (`<name>.modules.json`):

    {
      "format": "racecar-neo-modules", "version": 1,
      "max_speed": 0.25,          scales every speed, 0 to 1
      "stop_distance": 0,         safety stop in every state: the gap in meters
                                  left to an object once the car stands; 0 = off
      "start": "s1",              the state a run starts in
      "map": "hallway",           the map its waypoints are on, '' without waypoints
      "states": [
        {"id": "s1", "name": "Follow Wall", "module": "wall_follow",
         "speed": 100,            percent of max_speed
         "settings": {"kp": 0.5}, a missing setting gets its default
         "transitions": [         checked from the top; the first true one wins
           {"when": "time", "settings": {"seconds": 5}, "to": "s2"}
         ],
         "actions": [             done while the state runs
           {"do": "dot_matrix", "settings": {"text": "Hello"}}
         ]}
      ],
      "record": {"preset": "state"}   a recording of the whole run, null for none
    }

MODULES, TRANSITIONS and ACTIONS list what there is and each setting's default
and range. A setting named as in a dashboard's yaml file has the same meaning
there. Other keys of a state (its place on the page) are kept.

`lost` watches the thing its state follows, with that state's settings. In a
state that follows something else, its own settings say what to look for.

A waypoint is {"x", "y", "heading", "radius"}: meters and degrees on the map,
heading null for any. Waypoint Follow holds a list of them (`points`).

No ROS dependency.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
from typing import Any

from racecar_neo_ros2_driver import behaviors, missions, step_program

FORMAT, VERSION, SUFFIX = 'racecar-neo-modules', 1, '.modules.json'
MAX_STATES = 50
MAX_PLACE = 1e5
MAX_TRANSITIONS = 20
MAX_NAME = 40
MAX_TEXT = 80
STOP, END = 'stop', 'end'
STOP_GAP = 0.0  # meters; off


class ModuleError(ValueError):
    """What is wrong with a program, and where: the state's id and the transition's row."""

    def __init__(self, message: str, state: str | None = None, row: int | None = None) -> None:
        super().__init__(message)
        self.state = state
        self.row = row


@dataclass(frozen=True)
class Number:
    label: str
    default: float | None
    low: float
    high: float
    whole: bool = False
    optional: bool = False  # None is a value too

    def read(self, value: Any) -> float | None:
        if self.optional and value is None:
            return None
        bad = isinstance(value, bool) or not isinstance(value, (int, float))
        if bad or not self.low <= value <= self.high or (self.whole and value != int(value)):
            kind = 'a whole number' if self.whole else 'a number'
            raise ValueError(f'{self.label}: enter {kind} from {self.low:g} to {self.high:g}.')
        return int(value) if self.whole else float(value)


@dataclass(frozen=True)
class Choice:
    label: str
    default: str
    choices: tuple[str, ...]

    def read(self, value: Any) -> str:
        if value not in self.choices:
            raise ValueError(f'{self.label}: choose {", ".join(self.choices)}.')
        return str(value)


@dataclass(frozen=True)
class Text:
    label: str
    default: str = ''

    def read(self, value: Any) -> str:
        if not isinstance(value, str) or len(value) > MAX_TEXT:
            raise ValueError(f'{self.label}: enter up to {MAX_TEXT} characters.')
        return value.strip()


@dataclass(frozen=True)
class MarkerId:
    label: str
    default: str = ''  # every ID

    def read(self, value: Any) -> str:
        text = str(value).strip()
        if text and not (text.isdecimal() and int(text) < behaviors.MARKER_IDS):
            raise ValueError(
                f'{self.label}: enter an ID from 0 to {behaviors.MARKER_IDS - 1}, or none for all.'
            )
        return str(int(text)) if text else ''


@dataclass(frozen=True)
class Color:
    label: str
    default: str

    def read(self, value: Any) -> str:
        if not isinstance(value, str) or not re.fullmatch('#[0-9a-fA-F]{6}', value):
            raise ValueError(f'{self.label}: enter a color like #00a0ff.')
        return value.lower()


HEADING = Number('Heading (deg)', None, 0, 360, optional=True)  # None: any
RADIUS = Number('Radius (m)', missions.DEFAULT_RADIUS_M, *missions.RADIUS_M)
FAR = 10000.0  # meters on a map


@dataclass(frozen=True)
class Points:
    """Waypoints in the order they are driven."""

    label: str
    default: tuple[()] = ()

    def read(self, value: Any) -> list[dict[str, Any]]:
        if not isinstance(value, (list, tuple)) or len(value) > missions.MAX_WAYPOINTS:
            raise ValueError(f'{self.label}: use up to {missions.MAX_WAYPOINTS}.')
        return [_settings(POINT, _mapping(point)) for point in value]


Setting = Number | Choice | Text | MarkerId | Points | Color
POINT: dict[str, Setting] = {
    'x': Number('X (m)', None, -FAR, FAR),
    'y': Number('Y (m)', None, -FAR, FAR),
    'heading': HEADING,
    'radius': RADIUS,
}

LINE: dict[str, Setting] = {
    'h_low': Number('Hue low', 0, 0, 179, whole=True),
    'h_high': Number('Hue high', 179, 0, 179, whole=True),
    's_low': Number('Saturation low', 0, 0, 255, whole=True),
    's_high': Number('Saturation high', 255, 0, 255, whole=True),
    'v_low': Number('Value low', 0, 0, 255, whole=True),
    'v_high': Number('Value high', 255, 0, 255, whole=True),
    'crop_top': Number('Crop top', 0.6, 0, 1),
    'crop_bottom': Number('Crop bottom', 1.0, 0, 1),
    'min_area': Number('Min area', 30, 1, 100000, whole=True),
}
MARKER: dict[str, Setting] = {
    'marker_type': Choice('Marker type', '5x5', tuple(behaviors.MARKER_TYPES)),
    'target_marker': MarkerId('Target marker'),
}
OBJECT: dict[str, Setting] = {
    'target_class': Text('Target class'),
    'score_threshold': Number('Score threshold', 0.5, 0, 1),
}
STEERING: dict[str, Setting] = {
    'angle_kp': Number('Angle kp', 1.0, 0, 10),
    'angle_kd': Number('Angle kd', 0.1, 0, 10),
    'speed_kp': Number('Speed kp', 1.0, 0, 1),
}
HOLD: dict[str, Setting] = {'target_hold': Number('Target hold (s)', 0.7, 0, 10)}
SIZE = Number('Size (px)', 80, 0, 640)  # the side of a square as large as the target
SECONDS = Number('Time (s)', 1.0, 0, 3600)

# The settings of each behavior; `follows` is what its `lost` transition watches.
MODULES: dict[str, dict[str, Setting]] = {
    'line_follow': {
        **LINE,
        'angle_kp': Number('Angle kp', 1.0, 0, 10),
        'angle_kd': Number('Angle kd', 0.0, 0, 10),
        'speed_kp': Number('Speed kp', 0.0, 0, 10),
    },
    'wall_follow': {
        'mode': Number('Mode', behaviors.DYNAMIC, 0, 1, whole=True),
        'kp': Number('Kp', 0.5, 0, 10),
        'kd': Number('Kd', 4.0, 0, 20),
        'speed_kp': Number('Speed kp', 0.0, 0, 10),
        'speed_kd': Number('Speed kd', 0.0, 0, 10),
        'window': Number('Window', 10.0, 1, 90),
        'lookahead': Number('Lookahead', 3.0, 0.1, 12),
        'look_angle': Number('Look angle', 55.0, 1, 179),
        'width': Number('Width', 80.0, 2, 180),
        'side_weight': Number('Side weight', 0.0, -1, 1),
    },
    'marker_follow': {
        **MARKER,
        **STEERING,
        'safety_area': Number('Stop size', 0.0326, 0.001, 1),
        **HOLD,
    },
    'car_follow': {
        **OBJECT,
        'max_detections': Number('Max detections', 5, 1, 100, whole=True),
        **STEERING,
        'safety_area': Number('Stop size', 0.15, 0.01, 1),
        **HOLD,
    },
    'waypoint_follow': {'points': Points('Waypoints')},
    'instruction_follow': {},  # its settings hold the drive program: name, program
    'manual_drive': {
        way: Choice(way.capitalize(), control, tuple(behaviors.CONTROLS))
        for way, control in behaviors.DIRECTIONS.items()
    },
    STOP: {},
    END: {},
}
MODULE_NAMES = {
    'line_follow': 'Line Follow',
    'wall_follow': 'Wall Follow',
    'marker_follow': 'Marker Follow',
    'car_follow': 'Car Follow',
    'waypoint_follow': 'Waypoint Follow',
    'instruction_follow': 'Instructions',
    'manual_drive': 'Manual Drive',
    STOP: 'Stop',
    END: 'End',
}
FOLLOWS = {'line_follow': 'line', 'marker_follow': 'marker', 'car_follow': 'object'}
FINDERS: dict[str, dict[str, Setting]] = {'line': LINE, 'marker': MARKER, 'object': OBJECT}

TRANSITIONS: dict[str, dict[str, Setting]] = {
    'finished': {},  # REQUIRED says which behaviors have it
    'unreachable': {},
    'marker': {**MARKER, 'size': SIZE},
    'object': {**OBJECT, 'size': SIZE},
    'line': LINE,
    'lost': {'what': Choice('Lost', 'line', tuple(FINDERS)), 'seconds': SECONDS},
    'safety_stop': {'distance': Number('Distance (m)', 0.8, 0.05, 10)},
    'path_clear': {'distance': Number('Distance (m)', 1.0, 0.05, 10), 'seconds': SECONDS},
    'time': {'seconds': Number('Time (s)', 3.0, 0, 3600)},
    'distance': {'meters': Number('Distance (m)', 1.0, 0.01, 1000)},
    'turn': {
        'degrees': Number('Angle (deg)', 90.0, 1, 3600),
        'direction': Choice('Direction', 'either', ('either', 'left', 'right')),
    },
    'button': {'button': Choice('Button', 'A', ('A', 'B', 'X', 'Y'))},
    'stuck': {'seconds': SECONDS},
    'waypoint': {
        'x': Number('X (m)', None, -FAR, FAR, optional=True),  # None: not placed yet
        'y': Number('Y (m)', None, -FAR, FAR, optional=True),
        'radius': Number('Radius (m)', 0.5, 0.1, 5),
        'heading': HEADING,
        'tolerance': Number('Heading tolerance (deg)', 30, 1, 180),
    },
    'unlocalized': {'seconds': Number('Time (s)', 3.0, 0, 3600)},
    'localized': {},
}
# The transitions a behavior must have, and no other behavior can.
REQUIRED = {
    'waypoint_follow': ('finished', 'unreachable'),
    'instruction_follow': ('finished',),
}
MAP_TRANSITIONS = ('waypoint', 'unlocalized', 'localized')
TRANSITION_NAMES = {
    'finished': 'On Finish',
    'unreachable': 'On Waypoint Unreachable',
    'marker': 'On AR Marker Detect',
    'object': 'On Object Detect',
    'line': 'On Line Detect',
    'lost': 'On Target Loss',
    'safety_stop': 'On Obstacle Detect',
    'path_clear': 'On Path Clear',
    'time': 'On Time Elapsed',
    'distance': 'On Distance Driven',
    'turn': 'On Turn Angle',
    'button': 'On Button Press',
    'stuck': 'On Car Stuck',
    'waypoint': 'On Waypoint Reached',
    'unlocalized': 'On Localization Loss',
    'localized': 'On Localization Found',
}
LOSS_NAMES = {'line': 'On Line Loss', 'marker': 'On AR Marker Loss', 'object': 'On Object Loss'}

# What a state does beside its behavior, and how many of each it can have.
ACTIONS: dict[str, dict[str, Setting]] = {
    'dot_matrix': {'text': Text('Text')},
    'led_strip': {
        'pattern': Choice('Pattern', 'solid', behaviors.LED_PATTERNS),
        'color': Color('Color', '#00a0ff'),
        'rate': Number('Speed (Hz)', 1.0, *behaviors.LED_HZ),
    },
    'capture_image': {
        'picture': Choice('Image', 'color', ('color', 'depth', 'lidar')),
        'when': Choice('When', 'enter', ('enter', 'exit')),
    },
}
ACTION_NAMES = {
    'dot_matrix': 'Dot Matrix',
    'led_strip': 'LED Strip',
    'capture_image': 'Capture Image',
}
RECORD_NAME = 'Record Data'
ACTION_LIMITS = {'dot_matrix': 1, 'led_strip': 1, 'capture_image': 4}
DAMAGED = 'The program is damaged.'


def _mapping(value: Any) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(DAMAGED)
    return value


def _settings(specs: dict[str, Setting], given: dict[str, Any]) -> dict[str, Any]:
    unknown = set(given) - set(specs)
    if unknown:
        raise ValueError(f'Unknown setting: {sorted(unknown)[0]}.')
    return {k: spec.read(given.get(k, spec.default)) for k, spec in specs.items()}


def module_settings(module: str, given: dict[str, Any], draft: bool = False) -> dict[str, Any]:
    """Return a behavior's settings, complete and in range; ValueError names a wrong one."""
    if module != 'instruction_follow':
        out = _settings(MODULES[module], given)
        if module == 'waypoint_follow' and not out['points'] and not draft:
            raise ValueError('Add a waypoint.')
        if module == 'manual_drive' and not draft:
            used = list(out.values())
            twice = [control for control in used if used.count(control) > 1]
            if twice:
                raise ValueError(f'{behaviors.CONTROLS[twice[0]]} is used twice.')
        return out
    program = given.get('program')
    if draft and program is None:
        return {}
    if not isinstance(program, dict):
        raise ValueError('Choose a drive program.')
    if not step_program.queue(program) and not draft:
        raise ValueError('The drive program has no steps.')
    return {'name': str(given.get('name', ''))[:MAX_TEXT], 'program': program}


def transition_settings(when: str, given: dict[str, Any], module: str) -> dict[str, Any]:
    """Return a transition's settings; a `lost` for its own state's target has no `of`."""
    if when != 'lost':
        return _settings(TRANSITIONS[when], given)
    given = dict(given)
    own = given.pop('of', None)
    given.setdefault('what', FOLLOWS.get(module, 'line'))
    out = _settings(TRANSITIONS['lost'], given)
    if FOLLOWS.get(module) != out['what']:
        out['of'] = _settings(FINDERS[out['what']], _mapping(own or {}))
    return out


def shown_name(when: str, settings: dict[str, Any]) -> str:
    if when == 'lost':
        return LOSS_NAMES[settings['what']]
    return TRANSITION_NAMES[when]


def offered(when: str, module: str) -> bool:
    """Return whether a behavior can have a transition."""
    return all(when not in rows for rows in REQUIRED.values()) or when in REQUIRED.get(module, ())


def _transition(given: Any, module: str, ids: set[str], draft: bool) -> dict[str, Any]:
    given = _mapping(given)
    when = given.get('when')
    if not isinstance(when, str) or when not in TRANSITIONS:
        raise ValueError(DAMAGED)
    if not offered(when, module):
        raise ValueError(f'{MODULE_NAMES[module]} has no {TRANSITION_NAMES[when]}.')
    to = given.get('to')
    if to is not None and (not isinstance(to, str) or to not in ids):
        raise ValueError(DAMAGED)
    settings = transition_settings(when, _mapping(given.get('settings', {})), module)
    if given.get('to') is None and not draft:
        raise ValueError(f'Connect {shown_name(when, settings)} to a state.')
    if when == 'waypoint' and None in (settings['x'], settings['y']) and not draft:
        raise ValueError(f'Place {TRANSITION_NAMES[when]} on the map.')
    return {**given, 'when': when, 'settings': settings, 'to': given.get('to')}


def place(value: Any) -> list[float] | None:
    """Return a [x, y] place on the page's graph, None for anything else."""
    if not isinstance(value, list) or len(value) != 2:
        return None
    try:
        x, y = (float(v) for v in value)
    except (TypeError, ValueError):
        return None
    return [x, y] if abs(x) < MAX_PLACE and abs(y) < MAX_PLACE else None


def _state(given: dict[str, Any], ids: set[str], draft: bool) -> dict[str, Any]:
    module, name = given.get('module'), given.get('name')
    if not isinstance(module, str) or module not in MODULES:
        raise ModuleError(DAMAGED, given['id'])
    if name is not None and (not isinstance(name, str) or len(name) > MAX_NAME):
        raise ModuleError(f'Use up to {MAX_NAME} characters in a name.', given['id'])
    try:
        settings = module_settings(module, _mapping(given.get('settings', {})), draft)
        speed = Number('Speed (%)', 100, 0, 100).read(given.get('speed', 100))
        actions = _actions(given.get('actions', []), module, draft)
    except ValueError as e:
        raise ModuleError(str(e), given['id']) from e
    rows = given.get('transitions', [])
    if not isinstance(rows, list) or len(rows) > MAX_TRANSITIONS or (module == END and rows):
        raise ModuleError(DAMAGED, given['id'])
    done = []
    for i, row in enumerate(rows):
        try:
            done.append(_transition(row, module, ids, draft))
            if not draft and module == 'manual_drive' and row['when'] == 'button':
                pressed = done[-1]['settings']['button']
                if pressed in settings.values():
                    raise ValueError(f'The {behaviors.CONTROLS[pressed]} drives the car.')
        except ValueError as e:
            raise ModuleError(str(e), given['id'], i) from e
    for when in REQUIRED.get(module, ()):
        if not draft and all(row['when'] != when for row in done):
            raise ModuleError(f'Add the transition {TRANSITION_NAMES[when]}.', given['id'])
    return {
        **given,
        'at': place(given.get('at')),
        'name': (name or '').strip() or MODULE_NAMES[module],
        'module': module,
        'speed': speed,
        'settings': settings,
        'transitions': done,
        'actions': actions,
    }


def _actions(given: Any, module: str, draft: bool) -> list[dict[str, Any]]:
    if not isinstance(given, list) or (module == END and given):
        raise ValueError(DAMAGED)
    out = []
    for action in map(_mapping, given):
        do = action.get('do')
        if not isinstance(do, str) or do not in ACTIONS:
            raise ValueError(DAMAGED)
        settings = _settings(ACTIONS[do], _mapping(action.get('settings', {})))
        if do == 'dot_matrix' and not settings['text'] and not draft:
            raise ValueError(f'{ACTION_NAMES[do]}: enter a text.')
        out.append({'do': do, 'settings': settings})
    for do, most in ACTION_LIMITS.items():
        if sum(a['do'] == do for a in out) > most:
            raise ValueError(f'Use up to {most} {ACTION_NAMES[do]} in a state.')
    return out


def _record(given: Any, draft: bool) -> dict[str, str] | None:
    if given is None:
        return None
    if not isinstance(given, dict):
        raise ModuleError(DAMAGED)
    preset = given.get('preset') or ''
    if not isinstance(preset, str) or len(preset) > MAX_TEXT:
        raise ModuleError(DAMAGED)
    if not preset and not draft:
        raise ModuleError(f'{RECORD_NAME}: choose a preset.')
    return {'preset': preset}


def has_waypoints(program: dict[str, Any]) -> bool:
    """Return whether a checked program has places on a map."""
    return any(
        s['module'] == 'waypoint_follow' or any(t['when'] == 'waypoint' for t in s['transitions'])
        for s in program['states']
    )


def checked(program: Any, draft: bool = False) -> dict[str, Any]:
    """
    Return the program ready to run, every setting filled in; ModuleError says what is wrong.

    A draft may lack states, connections and drive programs.
    """
    if not isinstance(program, dict) or program.get('format') != FORMAT:
        raise ModuleError('The file is not a Modules program.')
    if program.get('version') != VERSION:
        raise ModuleError('The file is from another version of Modules.')
    try:
        top_speed = Number('Max speed', 0.25, 0, 1).read(program.get('max_speed', 0.25))
        stop = Number('Safety stop distance (m)', STOP_GAP, 0, 5).read(
            program.get('stop_distance', STOP_GAP)
        )
    except ValueError as e:
        raise ModuleError(str(e)) from e
    states = program.get('states')
    if not isinstance(states, list) or not (states or draft):
        raise ModuleError('Add a state to the program.')
    if len(states) > MAX_STATES:
        raise ModuleError(f'The program has more than {MAX_STATES} states.')
    ids: list[Any] = [s.get('id') if isinstance(s, dict) else None for s in states]
    if not all(isinstance(i, str) and i for i in ids) or len(set(ids)) != len(ids):
        raise ModuleError(DAMAGED)
    on_map = program.get('map') or ''
    if not isinstance(on_map, str) or len(on_map) > MAX_TEXT:
        raise ModuleError(DAMAGED)
    start = program.get('start')
    if start is None and not draft:
        raise ModuleError('Connect Start to a state.')
    if start is not None and start not in ids:
        raise ModuleError(DAMAGED)
    out = {
        **program,
        'map': on_map,
        'start': start,
        'start_at': place(program.get('start_at')),
        'max_speed': top_speed,
        'stop_distance': stop,
        'record': _record(program.get('record'), draft),
        'states': [_state(s, set(ids), draft) for s in states],
    }
    if not draft and has_waypoints(out) and not on_map:
        raise ModuleError('The waypoints have no map.')
    return out


def side(target: dict[str, Any]) -> float:
    """Return a target's size in pixels, as Marker Follow and Car Follow show it."""
    return math.sqrt(target['w'] * target['h'])


def _shown(specs: dict[str, Setting]) -> dict[str, dict[str, Any]]:
    return {k: {'kind': type(s).__name__.lower(), **vars(s)} for k, s in specs.items()}


def catalog() -> dict[str, Any]:
    """Return every behavior, transition and action with its settings, for the editor."""
    return {
        'modules': {
            k: {'name': MODULE_NAMES[k], 'settings': _shown(v), 'follows': FOLLOWS.get(k)}
            for k, v in MODULES.items()
        },
        'transitions': {
            k: {'name': TRANSITION_NAMES[k], 'settings': _shown(v), 'map': k in MAP_TRANSITIONS}
            for k, v in TRANSITIONS.items()
        },
        'actions': {
            k: {'name': ACTION_NAMES[k], 'settings': _shown(v), 'most': ACTION_LIMITS[k]}
            for k, v in ACTIONS.items()
        },
        'record': RECORD_NAME,
        'losses': LOSS_NAMES,
        'controls': behaviors.CONTROLS,
        'point': _shown(POINT),
        'required': {k: list(v) for k, v in REQUIRED.items()},
        'finders': {k: _shown(v) for k, v in FINDERS.items()},
        'limits': {
            'states': MAX_STATES,
            'transitions': MAX_TRANSITIONS,
            'waypoints': missions.MAX_WAYPOINTS,
        },
    }
