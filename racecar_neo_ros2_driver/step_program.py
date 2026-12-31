"""
Drive step programs: the modblocks file format, the queue they fill, and their ideal path.

A program is {'steps': stack, 'functions': [{'name', 'body': stack}]}. A stack
is a list of modblocks blocks (racecar-neo-modblocks v0.3.0, format version 1):

    steps.add      inputs time (s), speed, angle
    logic.repeat   inputs count, bodies do
    functions.run  inputs name

to_file() adds what the Instructions page does not show: start() sets
the maximum speed, and update() fills the queue when A is pressed and follows
it. from_file() refuses a file with anything else, since saving it again
would lose that part.

Speed and angle are in [-1, 1] as in the student library: speed is scaled by
the maximum speed, and a positive angle turns right. No ROS dependency.
"""

from __future__ import annotations

from dataclasses import dataclass
from decimal import Decimal
import keyword
import math
import re
from typing import Any

from racecar_neo_ros2_driver.nav import SpeedMap
from racecar_neo_ros2_driver.steering import SteeringTable

FORMAT, VERSION, LIBRARY = 'racecar-neo-modblocks', 1, 'v0.9.4-bot'
STEP, REPEAT, RUN = 'steps.add', 'logic.repeat', 'functions.run'
MAX_STEPS = 500  # after repeats and functions
MAX_DEPTH = 40
MAX_VISITS = 20000  # blocks read while the program is unrolled
MAX_REPEAT = 1000
PATH_STEP_M = 0.03
NAME = re.compile(r'[A-Za-z_][A-Za-z0-9_]{0,39}')
# RESERVED in modblocks' src/generator/validate.ts, and the names its step blocks use.
RESERVED = frozenset(keyword.kwlist) | frozenset(
    'rc rc_utils racecar_core racecar_utils cv cv2 start update update_slow print range len list '
    'str abs min max round int _ _____ __name__ queue add_step follow_steps'.split()
)
LIMITS = {'time': (0.0, None), 'speed': (-1.0, 1.0), 'angle': (-1.0, 1.0)}


class ProgramError(ValueError):
    """A program that cannot run or be opened; `block` is the id of the block at fault."""

    def __init__(self, message: str, block: str | None = None) -> None:
        super().__init__(message)
        self.block = block


@dataclass(frozen=True)
class Step:
    time: float
    speed: float
    angle: float
    function: str = ''  # the function the program ran it from, '' for the program itself
    block: str | None = None


def _number(value: Any, low: float, high: float | None, what: str, block: str | None) -> float:
    limits = f'{low:g} or more' if high is None else f'from {low:g} to {high:g}'
    good = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    if not good or value < low or (high is not None and value > high):
        raise ProgramError(f'Enter {"an" if what[0] in "aeiou" else "a"} {what} {limits}.', block)
    return float(value)


def _fields(block: Any, inputs: set[str], bodies: set[str]) -> tuple[dict[str, Any], str | None]:
    """Return the block's inputs and id; refuse a block with other parts than expected."""
    at = block.get('id')
    held = block.get('inputs', {})
    if (
        not isinstance(held, dict)
        or set(held) != inputs
        or set(block.get('bodies', {})) != bodies
        or set(block) - {'block', 'id', 'inputs', 'bodies'}
    ):
        raise ProgramError('The program is damaged.', at)
    return held, at


def max_speed(value: Any) -> float:
    return _number(value, 0.0, 1.0, 'max speed', None)


def functions(program: dict[str, Any]) -> dict[str, list[Any]]:
    """Return the functions by name; refuse a name that Python or modblocks cannot use."""
    found: dict[str, list[Any]] = {}
    for f in program.get('functions', []):
        name, at = f.get('name'), f.get('id')
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ProgramError(
                'Use letters, digits and underscores in a function name, a letter first.', at
            )
        if name in RESERVED:
            raise ProgramError(f'Python uses the name "{name}". Choose another name.', at)
        if name in found:
            raise ProgramError(f'Two functions are named "{name}".', at)
        found[name] = f.get('body', [])
    return found


def queue(program: dict[str, Any]) -> list[Step]:
    """Return the steps in the order the car runs them, with repeats and functions unrolled."""
    known = functions(program)
    out: list[Step] = []
    visits = 0

    def walk(stack: Any, inside: tuple[str, ...], depth: int) -> None:
        nonlocal visits
        if not isinstance(stack, list) or depth > MAX_DEPTH:
            raise ProgramError('The program is damaged.')
        for block in stack:
            visits += 1
            if visits > MAX_VISITS:
                raise ProgramError('The program has too many repeats and functions.')
            kind = block.get('block') if isinstance(block, dict) else None
            if kind == STEP:
                held, at = _fields(block, {'time', 'speed', 'angle'}, set())
                time, speed, angle = (
                    _number(held[k], *LIMITS[k], k, at) for k in ('time', 'speed', 'angle')
                )
                if len(out) >= MAX_STEPS:
                    raise ProgramError(f'The program has more than {MAX_STEPS} steps.', at)
                if time > 0:
                    out.append(Step(time, speed, angle, inside[0] if inside else '', at))
            elif kind == REPEAT:
                held, at = _fields(block, {'count'}, {'do'})
                count = _number(held['count'], 0, MAX_REPEAT, 'whole number', at)
                if count != int(count):
                    raise ProgramError(f'Enter a whole number from 0 to {MAX_REPEAT}.', at)
                before = len(out)
                for turn in range(int(count)):
                    walk(block['bodies']['do'], inside, depth + 1)
                    if turn == 0 and len(out) == before:
                        break  # nothing inside
            elif kind == RUN:
                held, at = _fields(block, {'name'}, set())
                name = held['name']
                if name not in known:
                    raise ProgramError('Choose a function to run.', at)
                if name in inside:
                    raise ProgramError(f'The function "{name}" runs itself.', at)
                walk(known[name], (*inside, name), depth + 1)
            else:
                raise ProgramError('The program is damaged.')

    walk(program.get('steps', []), (), 0)
    for name in known:  # a function that is never run may still run itself
        _check_loop(known, name)
    return out


def _runs(stack: list[Any]) -> set[str]:
    names = set()
    for block in stack:
        if block.get('block') == RUN:
            names.add(block.get('inputs', {}).get('name'))
        for body in block.get('bodies', {}).values():
            names |= _runs(body)
    return names


def _check_loop(known: dict[str, list[Any]], name: str) -> None:
    seen, left = set(), [name]
    while left:
        for called in _runs(known.get(left.pop(), [])):
            if called == name:
                raise ProgramError(f'The function "{name}" runs itself.')
            if called in known and called not in seen:
                seen.add(called)
                left.append(called)


# -- modblocks files --


def _bare(stack: list[Any]) -> list[Any]:
    """Return the stack without the page's block ids, which the format refuses."""
    out = []
    for block in stack:
        kept = {'block': block['block'], 'inputs': block['inputs']}
        if 'bodies' in block:
            kept['bodies'] = {k: _bare(v) for k, v in block['bodies'].items()}
        out.append(kept)
    return out


def _condition() -> dict[str, Any]:
    return {'block': 'controller.was_pressed', 'inputs': {'button': 'A'}}


def to_file(program: dict[str, Any], top_speed: float) -> dict[str, Any]:
    """Return the modblocks program: button A runs the steps, on the car or in the simulator."""
    queue(program)  # refuses what cannot run
    return {
        'format': FORMAT,
        'version': VERSION,
        'library': LIBRARY,
        'variables': [],
        'program': {
            'start': [
                {'block': 'drive.stop'},
                {'block': 'drive.set_max_speed', 'inputs': {'speed': max_speed(top_speed)}},
            ],
            'update': [
                {
                    'block': 'logic.if',
                    'inputs': {'condition': _condition()},
                    'bodies': {'do': [{'block': 'steps.clear'}, *_bare(program['steps'])]},
                },
                {'block': 'steps.follow'},
            ],
            'functions': [
                {'name': f['name'], 'body': _bare(f['body'])} for f in program.get('functions', [])
            ],
        },
    }


# The Python that modblocks writes for these blocks.
_QUEUE = """import racecar_core

rc = racecar_core.create_racecar()

# Drive steps to run, each [time remaining, speed, angle]
queue = []"""
_ADD_STEP = """def add_step(time, speed, angle):
    queue.append([time, speed, angle])"""
_FOLLOW_STEPS = """def follow_steps():
    speed = 0
    angle = 0
    if len(queue) > 0:
        speed = queue[0][1]
        angle = queue[0][2]
        queue[0][0] -= rc.get_delta_time()
        if queue[0][0] <= 0:
            queue.pop(0)
    rc.drive.set_speed_angle(speed, angle)"""
_MAIN = """if __name__ == "__main__":
    rc.set_start_update(start, update)
    rc.go()"""


def number_text(value: float) -> str:
    """Return a number as JavaScript, and so modblocks, writes it."""
    if float(value).is_integer():
        return str(int(value))
    if abs(value) < 1e-6:
        return re.sub(r'e-0+', 'e-', repr(float(value)))
    return format(Decimal(repr(float(value))), 'f')


def _lines(items: list[dict[str, Any]], indent: int) -> list[str]:
    pad, out = '    ' * indent, []
    for item in items:
        given = item.get('inputs', {})
        if item['block'] == STEP:
            numbers = ', '.join(number_text(given[k]) for k in LIMITS)
            out.append(f'{pad}add_step({numbers})')
        elif item['block'] == REPEAT:
            out.append(f'{pad}for _ in range({number_text(given["count"])}):')
            out += _lines(item.get('bodies', {}).get('do', []), indent + 1)
        else:
            out.append(f'{pad}{given["name"]}()')
    return out or [f'{pad}pass']


def to_python(program: dict[str, Any], top_speed: float) -> str:
    """Return the program as modblocks converts its file."""
    queue(program)  # refuses what cannot run
    functions = program.get('functions', [])
    stacks = ['\n'.join([f'def {f["name"]}():', *_lines(f['body'], 1)]) for f in functions]
    steps = _lines(program['steps'], 2) if program['steps'] else []
    start = f"""def start():
    rc.drive.stop()
    rc.drive.set_max_speed({number_text(max_speed(top_speed))})"""
    update = [
        'def update():',
        '    if rc.controller.was_pressed(rc.controller.Button.A):',
        '        queue.clear()',
        *steps,
        '    follow_steps()',
    ]
    adds = any('add_step(' in text for text in [*stacks, *steps])
    sections = [_QUEUE, *([_ADD_STEP] if adds else []), _FOLLOW_STEPS, *stacks, start]
    return '\n\n\n'.join([*sections, '\n'.join(update), _MAIN]) + '\n'


OTHER_BLOCKS = 'This program has blocks that this page does not have. Open it in modblocks.'


def from_file(data: Any) -> tuple[dict[str, Any], float]:
    """Return the program and the maximum speed in a modblocks file."""
    if not isinstance(data, dict) or data.get('format') != FORMAT:
        raise ProgramError('The file is not a modblocks program.')
    if data.get('version') != VERSION:
        raise ProgramError('The file is from another version of modblocks.')
    held = data.get('program')
    if not isinstance(held, dict):
        raise ProgramError('The program is damaged.')
    if data.get('python') or data.get('variables') or held.get('update_slow'):
        raise ProgramError(OTHER_BLOCKS)
    speed = 0.25  # the library's own default
    for block in held.get('start', []):
        if block.get('block') == 'drive.set_max_speed':
            speed = max_speed(block.get('inputs', {}).get('speed'))
        elif block.get('block') not in ('drive.stop', 'steps.clear'):
            raise ProgramError(OTHER_BLOCKS)
    update = held.get('update', [])
    if (
        len(update) != 2
        or update[0].get('block') != 'logic.if'
        or update[0].get('inputs') != {'condition': _condition()}
        or set(update[0].get('bodies', {})) - {'do', 'else'}
        or update[0].get('bodies', {}).get('else')
        or update[1].get('block') != 'steps.follow'
    ):
        raise ProgramError(OTHER_BLOCKS)

    def known(stack: Any, first: bool = True) -> list[Any]:
        if not isinstance(stack, list):
            raise ProgramError('The program is damaged.')
        # The queue is empty when a program starts, so clearing it first changes nothing.
        if first and stack and stack[0].get('block') == 'steps.clear':
            stack = stack[1:]
        for block in stack:
            if not isinstance(block, dict) or block.get('block') not in (STEP, REPEAT, RUN):
                raise ProgramError(OTHER_BLOCKS)
            if any(isinstance(v, (dict, list)) for v in block.get('inputs', {}).values()):
                raise ProgramError(OTHER_BLOCKS)
            if block['block'] == REPEAT:
                known(block.get('bodies', {}).get('do', []), first=False)
        return stack

    program = {
        'steps': known(update[0]['bodies'].get('do', [])),
        # Inside a function, clearing would drop the steps before it.
        'functions': [
            {'name': f.get('name'), 'body': known(f.get('body', []), first=False)}
            for f in held.get('functions', [])
        ],
    }
    queue(program)
    return program, speed


# -- the ideal path --


def ideal_curvature(table: SteeringTable, angle: float) -> float:
    """
    Return the curvature (1/m, positive to the left) of a car without steering error.

    The measured table with its left and right sides averaged, so angle 0 is
    straight and both sides turn the same.
    """
    return (table.curvature_for(-angle) - table.curvature_for(angle)) / 2.0


def advance(pose: tuple[float, float, float], distance: float, k: float) -> tuple[float, ...]:
    """Return the pose after `distance` (negative: backward) along an arc of curvature k."""
    x, y, yaw = pose
    turn = k * distance
    if abs(turn) < 1e-9:
        return x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw
    r = 1.0 / k
    return (
        x + r * (math.sin(yaw + turn) - math.sin(yaw)),
        y - r * (math.cos(yaw + turn) - math.cos(yaw)),
        yaw + turn,
    )


def ideal_path(
    steps: list[Step], top_speed: float, speeds: SpeedMap, table: SteeringTable
) -> tuple[list[list[float]], list[list[float]]]:
    """
    Return the path of a car that reaches every speed and angle at once.

    First the points [x, y] from the start, x ahead and y to the left; then
    the pose [x, y, yaw] at the end of each step.
    """
    pose: tuple[float, ...] = (0.0, 0.0, 0.0)
    points, ends = [[0.0, 0.0]], []
    for step in steps:
        distance = speeds.speed_of(step.speed * top_speed) * step.time
        k = ideal_curvature(table, step.angle)
        parts = max(1, math.ceil(abs(distance) / PATH_STEP_M)) if k else 1
        if distance:
            for _ in range(parts):
                pose = advance(pose, distance / parts, k)  # type: ignore[arg-type]
                points.append([round(pose[0], 3), round(pose[1], 3)])
        ends.append([round(v, 4) for v in pose])
    return points, ends


def end_gap(ideal: list[float], driven: list[float]) -> tuple[float, float]:
    """Return the distance (m) and the heading difference (degrees, positive left) of two ends."""
    turn = math.degrees(driven[2] - ideal[2])
    return (
        math.hypot(driven[0] - ideal[0], driven[1] - ideal[1]),
        (turn + 180.0) % 360.0 - 180.0,
    )
