"""
Modules programs: behaviors joined into a state machine, checked and completed.

A program is what the file holds (`<name>.modules.json`):

    {
      "format": "racecar-neo-modules", "version": 1,
      "max_speed": 0.25,          scales every speed, 0 to 1
      "stop_distance": 0.5,       safety stop in every state, meters; 0 = off
      "start": "s1",              the state a run starts in
      "states": [
        {"id": "s1", "name": "Follow Wall", "module": "wall_follow",
         "speed": 100,            percent of max_speed
         "settings": {"kp": 0.5}, a missing setting gets its default
         "transitions": [         checked from the top; the first true one wins
           {"when": "time", "settings": {"seconds": 5}, "to": "s2"}
         ]}
      ]
    }

MODULES and TRANSITIONS list what there is and each setting's default and
range. A setting named as in a dashboard's yaml file has the same meaning
there. Other keys of a state (its place on the page) are kept.

`lost` watches the thing its state follows, with that state's settings. In a
state that follows something else, its own settings say what to look for.

No ROS dependency.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

from racecar_neo_ros2_driver import behaviors, step_program

FORMAT, VERSION, SUFFIX = 'racecar-neo-modules', 1, '.modules.json'
MAX_STATES = 50
MAX_PLACE = 1e5
MAX_TRANSITIONS = 20
MAX_NAME = 40
MAX_TEXT = 80
STOP, END = 'stop', 'end'


class ModuleError(ValueError):
    """What is wrong with a program, and where: the state's id and the transition's row."""

    def __init__(self, message: str, state: str | None = None, row: int | None = None) -> None:
        super().__init__(message)
        self.state = state
        self.row = row


@dataclass(frozen=True)
class Number:
    label: str
    default: float
    low: float
    high: float
    whole: bool = False

    def read(self, value: Any) -> float:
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


Setting = Number | Choice | Text | MarkerId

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
    'instruction_follow': {},  # its settings hold the drive program: name, program
    STOP: {},
    END: {},
}
MODULE_NAMES = {
    'line_follow': 'Line Follow',
    'wall_follow': 'Wall Follow',
    'marker_follow': 'Marker Follow',
    'car_follow': 'Car Follow',
    'instruction_follow': 'Instruction Follow',
    STOP: 'Stop',
    END: 'End',
}
FOLLOWS = {'line_follow': 'line', 'marker_follow': 'marker', 'car_follow': 'object'}
FINDERS: dict[str, dict[str, Setting]] = {'line': LINE, 'marker': MARKER, 'object': OBJECT}

TRANSITIONS: dict[str, dict[str, Setting]] = {
    'finished': {},  # Instruction Follow only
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
}
TRANSITION_NAMES = {
    'finished': 'Finished',
    'marker': 'Marker Switch',
    'object': 'Object Switch',
    'line': 'Line Found',
    'lost': 'Lost',
    'safety_stop': 'Safety Stop Switch',
    'path_clear': 'Path Clear',
    'time': 'Time',
    'distance': 'Distance Driven',
    'turn': 'Turn Angle',
    'button': 'Controller Button',
    'stuck': 'Car Stuck',
}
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
        return _settings(MODULES[module], given)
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
        return f'Loss of {settings["what"].title()}'
    return TRANSITION_NAMES[when]


def _transition(given: Any, module: str, ids: set[str], draft: bool) -> dict[str, Any]:
    given = _mapping(given)
    when = given.get('when')
    if when not in TRANSITIONS:
        raise ValueError(DAMAGED)
    if when == 'finished' and module != 'instruction_follow':
        raise ValueError('Finished is for Instruction Follow only.')
    if given.get('to') is not None and given['to'] not in ids:
        raise ValueError(DAMAGED)
    settings = transition_settings(when, _mapping(given.get('settings', {})), module)
    if given.get('to') is None and not draft:
        raise ValueError(f'Connect {shown_name(when, settings)} to a state.')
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
    if module not in MODULES:
        raise ModuleError(DAMAGED, given['id'])
    if name is not None and (not isinstance(name, str) or len(name) > MAX_NAME):
        raise ModuleError(f'Use up to {MAX_NAME} characters in a name.', given['id'])
    try:
        settings = module_settings(module, _mapping(given.get('settings', {})), draft)
        speed = Number('Speed (%)', 100, 0, 100).read(given.get('speed', 100))
    except ValueError as e:
        raise ModuleError(str(e), given['id']) from e
    rows = given.get('transitions', [])
    if not isinstance(rows, list) or len(rows) > MAX_TRANSITIONS or (module == END and rows):
        raise ModuleError(DAMAGED, given['id'])
    done = []
    for i, row in enumerate(rows):
        try:
            done.append(_transition(row, module, ids, draft))
        except ValueError as e:
            raise ModuleError(str(e), given['id'], i) from e
    return {
        **given,
        'at': place(given.get('at')),
        'name': (name or '').strip() or MODULE_NAMES[module],
        'module': module,
        'speed': speed,
        'settings': settings,
        'transitions': done,
    }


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
        stop = Number('Safety stop distance (m)', 0.5, 0, 5).read(
            program.get('stop_distance', 0.5)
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
    start = program.get('start')
    if start is None and not draft:
        raise ModuleError('Connect Start to a state.')
    if start is not None and start not in ids:
        raise ModuleError(DAMAGED)
    return {
        **program,
        'start': start,
        'start_at': place(program.get('start_at')),
        'max_speed': top_speed,
        'stop_distance': stop,
        'states': [_state(s, set(ids), draft) for s in states],
    }


def side(target: dict[str, Any]) -> float:
    """Return a target's size in pixels, as Marker Follow and Car Follow show it."""
    return math.sqrt(target['w'] * target['h'])


def _shown(specs: dict[str, Setting]) -> dict[str, dict[str, Any]]:
    return {k: {'kind': type(s).__name__.lower(), **vars(s)} for k, s in specs.items()}


def catalog() -> dict[str, Any]:
    """Return every behavior and transition with its settings, for the editor."""
    return {
        'modules': {
            k: {'name': MODULE_NAMES[k], 'settings': _shown(v), 'follows': FOLLOWS.get(k)}
            for k, v in MODULES.items()
        },
        'transitions': {
            k: {'name': TRANSITION_NAMES[k], 'settings': _shown(v)} for k, v in TRANSITIONS.items()
        },
        'finders': {k: _shown(v) for k, v in FINDERS.items()},
    }
