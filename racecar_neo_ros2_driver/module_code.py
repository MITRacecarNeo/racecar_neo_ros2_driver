"""
A Modules program as Python for the student library.

to_python() writes one branch per state: the behavior's call, then one
condition per transition. The calls are functions of library/racecar_modules.py
in the student library. A setting is written as a keyword when it differs from
the function's default; a marker's type is always written. The actions of a
state come after its behavior. No ROS dependency.
"""

from __future__ import annotations

from collections.abc import Iterable
import json
import math
from typing import Any

from racecar_neo_ros2_driver import module_program, step_program
from racecar_neo_ros2_driver.behaviors import DYNAMIC
from racecar_neo_ros2_driver.module_program import ACTIONS, END, FINDERS, MODULES, STOP

LINE_WIDTH = 88
# The names in the library where they differ from the program's.
NAMES = {'target_marker': 'marker_id', 'safety_area': 'stop_size'}
FOUND = {'line': 'line_seen', 'marker': 'marker_seen', 'object': 'object_seen'}
LOST = {'line': 'line_lost', 'marker': 'marker_lost', 'object': 'object_lost'}
ASKED = {
    'safety_stop': 'safety_stopped',
    'path_clear': 'path_clear',
    'time': 'time_passed',
    'distance': 'distance_driven',
    'turn': 'turned',
    'button': 'button_pressed',
    'stuck': 'car_stuck',
    'unreachable': 'waypoint_unreachable',
    'unlocalized': 'localization_lost',
    'localized': 'localization_found',
}
FINISHED = {
    'instruction_follow': 'steps_finished',
    'waypoint_follow': 'waypoints_finished',
}
# The order of the keywords in the questions about a target.
ORDER = {
    'marker': ('target_marker', 'size', 'marker_type'),
    'object': ('target_class', 'size', 'score_threshold'),
    'line': tuple(module_program.LINE),
}

_HEAD = """import racecar_core
import racecar_modules as modules

rc = racecar_core.create_racecar()
state = \"\""""
_MAIN = """if __name__ == "__main__":
    rc.set_start_update(start, update)
    rc.go()"""


def pixels(part: float) -> int:
    """Return the side of a square that covers this part of a 640x480 picture."""
    return round(math.sqrt(part * 640 * 480))


def value(key: str, v: Any) -> Any:
    """Return a setting as the library takes it."""
    if key == 'target_marker':
        return int(v) if v != '' else None
    if key == 'target_class':
        return v or None
    if key == 'safety_area':
        return pixels(v)
    if key == 'mode':
        return 'dynamic' if v == DYNAMIC else 'static'
    return v


def literal(v: Any) -> str:
    if isinstance(v, str):
        return json.dumps(v, ensure_ascii=False)
    return step_program.number_text(v) if isinstance(v, (int, float)) else repr(v)


def _keywords(
    specs: dict[str, Any], settings: dict[str, Any], order: Iterable[str] = ()
) -> list[str]:
    """Return the settings that differ from the defaults, and always a marker's type."""
    out = []
    for key in (k for k in order or specs if k in specs):
        given = value(key, settings[key])
        if key == 'marker_type' or given != value(key, specs[key].default):
            out.append(f'{NAMES.get(key, key)}={literal(given)}')
    return out


def _call(name: str, given: list[str], indent: int) -> str:
    """Return a call of the library, one argument per line when it is long."""
    text = f'modules.{name}({", ".join(given)})'
    pad = ' ' * indent
    if indent + len(text) <= LINE_WIDTH and '\n' not in text:
        return pad + text
    inner = ''.join(f'{pad}    {g}'.replace('\n', f'\n{pad}    ') + ',\n' for g in given)
    return f'{pad}modules.{name}(\n{inner}{pad})'


def _steps(program: dict[str, Any]) -> str:
    rows = [
        f'[{", ".join(step_program.number_text(v) for v in (s.time, s.speed, s.angle))}]'
        for s in step_program.queue(program)
    ]
    text = f'[{", ".join(rows)}]'
    if len(text) <= 48:
        return text
    return '[\n' + ''.join(f'    {row},\n' for row in rows) + ']'


def _points(points: list[dict[str, Any]]) -> str:
    """Return waypoints as [x, y, heading, radius], without what is the default at the end."""
    rows = []
    for p in points:
        row = [p['x'], p['y'], p['heading'], p['radius']]
        if row[3] == module_program.RADIUS.default:
            row.pop()
            if row[2] is None:
                row.pop()
        rows.append(f'[{", ".join(literal(v) for v in row)}]')
    text = f'[{", ".join(rows)}]'
    if len(text) <= 48:
        return text
    return '[\n' + ''.join(f'    {row},\n' for row in rows) + ']'


def behavior(state: dict[str, Any], indent: int = 8) -> str:
    module = state['module']
    if module in (STOP, END):
        return _call('stop', [], indent)
    given = []
    if module == 'instruction_follow':
        given.append(_steps(state['settings']['program']))
    if module == 'waypoint_follow':
        given.append(_points(state['settings']['points']))
    if state['speed'] != 100:
        given.append(f'speed={literal(round(state["speed"] / 100, 4))}')
    if module != 'waypoint_follow':
        given += _keywords(MODULES[module], state['settings'])
    return _call(module, given, indent)


def action(given: dict[str, Any], indent: int = 8) -> str:
    """Return a state's action as a call; what it shows or saves is always written."""
    s = given['settings']
    if given['do'] == 'dot_matrix':
        return _call('show_text', [literal(s['text'])], indent)
    if given['do'] == 'capture_image':
        when = [] if s['when'] == 'enter' else [f'when={literal(s["when"])}']
        return _call('capture_image', [literal(s['picture']), *when], indent)
    out = [literal(s['pattern'])]
    if s['pattern'] != 'rainbow':
        out.append(literal(s['color']))
    if s['pattern'] != 'solid' and s['rate'] != ACTIONS['led_strip']['rate'].default:
        out.append(f'speed={literal(s["rate"])}')
    return _call('led_pattern', out, indent)


def condition(transition: dict[str, Any], module: str = STOP) -> str:
    when, s = transition['when'], transition['settings']
    if when in FOUND:
        specs = module_program.TRANSITIONS[when]
        return f'modules.{FOUND[when]}({", ".join(_keywords(specs, s, ORDER[when]))})'
    if when == 'lost':
        given = [literal(s['seconds'])]
        if 'of' in s:
            given += _keywords(FINDERS[s['what']], s['of'], ORDER[s['what']])
        return f'modules.{LOST[s["what"]]}({", ".join(given)})'
    if when == 'finished':
        return f'modules.{FINISHED[module]}()'
    if when == 'waypoint':
        rest = {k: v for k, v in module_program.TRANSITIONS[when].items() if k not in ('x', 'y')}
        given = [literal(s['x']), literal(s['y']), *_keywords(rest, s)]
        return f'modules.at_waypoint({", ".join(given)})'
    given = [literal(v) for k, v in s.items() if (k, v) != ('direction', 'either')]
    return f'modules.{ASKED[when]}({", ".join(given)})'


def state_names(states: list[dict[str, Any]]) -> dict[str, str]:
    """Return each state's name by its id, a number added to a name used before."""
    used: set[str] = set()
    names = {}
    for s in states:
        name, n = s['name'], 2
        while name in used:
            name, n = f'{s["name"]} {n}', n + 1
        used.add(name)
        names[s['id']] = name
    return names


def to_python(program: dict[str, Any]) -> str:
    """Return a checked program as Python."""
    names = state_names(program['states'])
    start = f"""def start():
    global state
    state = {literal(names[program['start']])}
    modules.restart()
    rc.drive.set_max_speed({literal(program['max_speed'])})
    modules.set_safety_stop({literal(program['stop_distance'])})"""
    if module_program.has_waypoints(program):
        start += f'\n    modules.set_map({literal(program["map"])})'
    if program['record'] is not None:
        start += f'\n    modules.record({literal(program["record"]["preset"])})'
    branches = []
    for i, s in enumerate(program['states']):
        lines = [f'    {"elif" if i else "if"} state == {literal(names[s["id"]])}:', behavior(s)]
        lines += [action(a) for a in s['actions']]
        if s['module'] == END and program['record'] is not None:
            lines.append(_call('stop_recording', [], 8))
        for row, t in enumerate(s['transitions']):
            lines.append(f'        {"elif" if row else "if"} {condition(t, s['module'])}:')
            lines.append(f'            state = {literal(names[t["to"]])}')
            if t['to'] == s['id']:  # the name stays the same, so begin() sees no change
                lines.append('            modules.restart()')
        branches.append('\n'.join(lines))
    branches.append('    else:\n        modules.stop()')
    update = 'def update():\n    global state\n    modules.begin(rc, state)\n\n'
    return '\n\n\n'.join([_HEAD, start, update + '\n\n'.join(branches), _MAIN]) + '\n'
