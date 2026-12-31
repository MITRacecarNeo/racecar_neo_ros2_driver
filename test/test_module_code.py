"""
The Python of a Modules program, and that it drives as the program does.

The comparison needs the student library with racecar_modules: the installed
one, or the folder in RACECAR_LIBRARY_DIR.
"""

import inspect
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors, module_code, module_program
from racecar_neo_ros2_driver.module_code import to_python
from racecar_neo_ros2_driver.module_program import checked, MODULES
from racecar_neo_ros2_driver.module_runner import ModuleRunner, SENSORS
from racecar_neo_ros2_driver.step_runner import DONE
from test_module_program import program, state, when

LIBRARY = Path(os.getenv('RACECAR_LIBRARY_DIR') or Path.home() / 'jupyter_ws/racecar-neo/library')
needs_library = pytest.mark.skipif(
    not (LIBRARY / 'racecar_modules.py').is_file(),
    reason='the student library has no racecar_modules; set RACECAR_LIBRARY_DIR',
)
BLUE = {'h_low': 95, 'h_high': 125, 's_low': 100, 'v_low': 80}


def steps(*rows):
    names = ('time', 'speed', 'angle')
    made = [{'block': 'steps.add', 'inputs': dict(zip(names, r, strict=True))} for r in rows]
    return {'name': 'P', 'program': {'steps': made, 'functions': []}}


def body(text, name):
    """Return a state's lines."""
    return text.split(f'state == "{name}":\n')[1].split('\n\n')[0]


def code(*states, **more):
    return to_python(checked(program(*states, **more)))


WHOLE = """import racecar_core
import racecar_modules as modules

rc = racecar_core.create_racecar()
state = ""


def start():
    global state
    state = "Blue Line"
    modules.restart()
    rc.drive.set_max_speed(0.25)
    modules.set_safety_stop(0)


def update():
    global state
    modules.begin(rc, state)

    if state == "Blue Line":
        modules.line_follow(speed=0.6, h_low=95, h_high=125, s_low=100, v_low=80)
        if modules.marker_seen(marker_id=7, size=90, marker_type="5x5"):
            state = "Wait"
        elif modules.line_lost(2):
            state = "Wait"

    elif state == "Wait":
        modules.stop()

    else:
        modules.stop()


if __name__ == "__main__":
    rc.set_start_update(start, update)
    rc.go()
"""


class TestText:
    def test_whole_program(self):
        rows = (when('marker', 'b', target_marker='7', size=90), when('lost', 'b', seconds=2))
        text = code(
            state('a', 'line_follow', *rows, name='Blue Line', speed=60, settings=BLUE),
            state('b', 'stop', name='Wait'),
        )
        compile(text, 'program', 'exec')
        assert text == WHOLE

    def test_defaults_are_left_out_except_the_marker_type(self):
        text = code(state('a', 'marker_follow', name='M'), state('b', 'wall_follow', name='W'))
        assert body(text, 'M').strip() == 'modules.marker_follow(marker_type="5x5")'
        assert body(text, 'W').strip() == 'modules.wall_follow()'

    def test_settings_the_library_names_otherwise(self):
        given = {'target_class': 'car', 'safety_area': 0.05}
        text = code(
            state('a', 'car_follow', name='C', settings=given),
            state('b', 'wall_follow', name='W', settings={'mode': 0}),
        )
        assert body(text, 'C').strip() == 'modules.car_follow(target_class="car", stop_size=124)'
        assert body(text, 'W').strip() == 'modules.wall_follow(mode="static")'

    def test_only_changed_controls_are_written(self):
        text = code(state('a', 'manual_drive', name='D', settings={'forward': 'right_trigger'}))
        assert body(text, 'D').strip() == 'modules.manual_drive(forward="right_trigger")'

    @pytest.mark.parametrize(
        ('row', 'call'),
        [
            (when('object', 'a', target_class='car'), 'object_seen(target_class="car")'),
            (when('line', 'a', h_low=10), 'line_seen(h_low=10)'),
            (when('safety_stop', 'a'), 'safety_stopped(0.8)'),
            (when('path_clear', 'a', distance=1, seconds=0.5), 'path_clear(1, 0.5)'),
            (when('time', 'a'), 'time_passed(3)'),
            (when('distance', 'a', meters=4), 'distance_driven(4)'),
            (when('turn', 'a'), 'turned(90)'),
            (when('turn', 'a', direction='left'), 'turned(90, "left")'),
            (when('button', 'a', button='X'), 'button_pressed("X")'),
            (when('stuck', 'a'), 'car_stuck(1)'),
            (when('waypoint', 'a', x=1.5, y=-2), 'at_waypoint(1.5, -2)'),
            (
                when('waypoint', 'a', x=1, y=2, radius=1, heading=90),
                'at_waypoint(1, 2, radius=1, heading=90)',
            ),
            (when('unlocalized', 'a'), 'localization_lost(3)'),
            (when('localized', 'a'), 'localization_found()'),
            (
                when('lost', 'a', what='marker', seconds=1, of={'target_marker': '3'}),
                'marker_lost(1, marker_id=3, marker_type="5x5")',
            ),
        ],
    )
    def test_questions(self, row, call):
        text = code(state('a', 'stop', row, name='A'), map='hall')
        assert f'        if modules.{call}:\n' in text

    def test_waypoints(self):
        def point(x, y, heading=None, radius=0.25):
            return {'x': x, 'y': y, 'heading': heading, 'radius': radius}

        def text(*points):
            rows = when('finished', 'b'), when('unreachable', 'b')
            settings = {'points': list(points)}
            return code(
                state('a', 'waypoint_follow', *rows, name='A', settings=settings),
                state('b', 'end'),
                map='hall',
            )

        short = text(point(1, 2), point(3, 4, 90), point(5, 6, None, 1))
        assert '    modules.set_map("hall")\n' in short
        assert body(short, 'A').splitlines()[0] == (
            '        modules.waypoint_follow([[1, 2], [3, 4, 90], [5, 6, None, 1]])'
        )
        assert 'if modules.waypoints_finished():' in short
        assert 'elif modules.waypoint_unreachable():' in short
        long = text(*[point(1.234, 5.678)] * 9)
        assert long.count('                [1.234, 5.678],\n') == 9
        compile(long, 'program', 'exec')
        assert 'set_map' not in code(state('a', 'stop'))

    def test_a_state_that_goes_back_to_itself_restarts(self):
        text = code(state('a', 'stop', when('time', 'a'), name='A'))
        assert body(text, 'A').endswith('state = "A"\n            modules.restart()')

    def test_same_names_and_quotes(self):
        text = code(
            state('a', 'stop', when('time', 'b'), name='Say "hi"'),
            state('b', 'stop', name='Say "hi"'),
        )
        assert 'state == "Say \\"hi\\"":' in text and 'state == "Say \\"hi\\" 2":' in text
        compile(text, 'program', 'exec')

    def test_long_steps_have_a_line_each(self):
        many = steps(*[(1, 0.5, 0)] * 8)
        text = code(
            state(
                'a', 'instruction_follow', when('finished', 'a'), name='S', speed=50, settings=many
            )
        )
        assert '        modules.instruction_follow(\n            [\n' in text
        assert text.count('                [1, 0.5, 0],\n') == 8
        assert '            speed=0.5,\n        )\n' in text
        compile(text, 'program', 'exec')


@pytest.fixture
def modules(monkeypatch):
    monkeypatch.syspath_prepend(str(LIBRARY))
    names = ('racecar_modules', 'racecar_behaviors')
    for name in names:
        sys.modules.pop(name, None)
    import racecar_modules

    yield racecar_modules
    for name in names:
        sys.modules.pop(name, None)


def test_actions_come_after_the_behavior():
    def do(name, **settings):
        return {'do': name, 'settings': settings}

    first = state('a', 'stop', when('time', 'z', seconds=1), name='Show')
    first['actions'] = [
        do('dot_matrix', text='Say "hi"'),
        do('led_strip', pattern='chase', color='#FF8000', rate=2),
        do('capture_image'),
        do('capture_image', picture='lidar', when='exit'),
    ]
    last = state('z', 'end', name='Done')
    text = code(first, last, record={'preset': 'state'})
    assert body(text, 'Show').splitlines()[:5] == [
        '        modules.stop()',
        '        modules.show_text("Say \\"hi\\"")',
        '        modules.led_pattern("chase", "#ff8000", speed=2)',
        '        modules.capture_image("color")',
        '        modules.capture_image("lidar", when="exit")',
    ]
    assert 'modules.set_safety_stop(0)\n    modules.record("state")\n' in text
    assert body(text, 'Done') == '        modules.stop()\n        modules.stop_recording()'
    assert 'record' not in code(state('a', 'stop'))


def test_a_pattern_without_what_does_not_count():
    call = module_code.action
    solid = {'pattern': 'solid', 'color': '#00a0ff', 'rate': 2.0}
    assert (
        call({'do': 'led_strip', 'settings': solid}, 0)
        == 'modules.led_pattern("solid", "#00a0ff")'
    )
    rainbow = {**solid, 'pattern': 'rainbow', 'rate': 1.0}
    assert call({'do': 'led_strip', 'settings': rainbow}, 0) == 'modules.led_pattern("rainbow")'


@needs_library
class TestLibrary:
    def test_the_behaviors_are_the_same_file(self):
        copy = (LIBRARY / 'racecar_behaviors.py').read_text()
        assert copy == Path(behaviors.__file__).read_text()

    def test_the_defaults_are_the_same(self, modules):
        def compare(name, specs):
            given = inspect.signature(getattr(modules, name)).parameters
            for key, spec in specs.items():
                default = given[module_code.NAMES.get(key, key)].default
                assert default == module_code.value(key, spec.default), (name, key)

        for module, specs in MODULES.items():
            if specs and module != 'waypoint_follow':
                compare(module, specs)
        for kind, name in module_code.FOUND.items():
            compare(name, module_program.TRANSITIONS[kind])
        rest = dict(module_program.TRANSITIONS['waypoint'])
        del rest['x'], rest['y']
        compare('at_waypoint', rest)
        for kind, specs in module_program.FINDERS.items():
            keys = inspect.signature(getattr(modules, module_code.LOST[kind])).parameters
            assert {module_code.NAMES.get(k, k) for k in specs} == set(keys) - {'seconds'}


DT = 1 / 30


class World:
    """A course by time: what the camera and the lidar see, and how the car moves."""

    def __init__(self, seen):
        self.seen = seen  # seconds -> {line, side and marker, ahead, press}
        self.t = 0.0
        self.speed = self.yaw = self.rate = 0.0

    def now(self, name, default=None):
        value = self.seen(self.t).get(name)
        return default if value is None else value

    def picture(self):
        img = np.full((480, 640, 3), 190, np.uint8)
        if line := self.now('line'):
            cv2.rectangle(img, (line - 20, 300), (line + 19, 479), (255, 80, 0), -1)
        if side := self.now('side'):
            make = getattr(cv2.aruco, 'drawMarker', None) or cv2.aruco.generateImageMarker
            words = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
            x, y = self.now('marker', 320) - side // 2, 150 - side // 2
            tile = cv2.copyMakeBorder(
                make(words, 7, side), 15, 15, 15, 15, cv2.BORDER_CONSTANT, value=255
            )
            rows, cols = slice(y - 15, y + side + 15), slice(x - 15, x + side + 15)
            img[rows, cols] = tile[:, :, None]
        return img

    def ahead(self):
        """Return the free meters at the time of the last scan."""
        return self.seen(int(self.t / 0.14) * 0.14).get('ahead', 5)

    def samples(self):
        """Return the library's samples: cm, clockwise from the nose, new every 0.14 s."""
        turn = int(self.t / 0.14)
        out = np.full(1080, 150.0) + 10 * math.sin(turn)
        out[540:] = 90 + turn % 7
        out[:45] = out[-45:] = self.ahead() * 100
        return out

    def move(self, command):
        self.speed += (2 * command[0] - self.speed) * 0.2
        self.rate = -self.speed * command[1] * 1.5
        self.yaw += self.rate * DT
        self.t += DT


def run_program(given, world, seconds):
    """Drive with the runner; return each pass's state name and command."""
    given = checked(given)
    names = module_code.state_names(given['states'])
    runner, out, last, down = ModuleRunner(), [], None, None
    runner.play(given)
    runner.odometry(0.0, 0.0, 100.0)
    for sensor in SENSORS:
        runner._heard[sensor] = 100.0
    runner.tick(100.0, armed=True)  # from waiting to running
    for _ in range(round(seconds / DT)):
        clock = 100 + world.t
        runner.odometry(world.speed, world.yaw, clock)
        runner.picture(world.picture(), clock)
        samples = world.samples() / 100
        if last is None or not np.array_equal(samples, last):
            last = samples
            ranges = np.roll(samples[::-1], 1).tolist()
            scan = behaviors.Scan(ranges, 0.0, math.tau / 1080, 0.05, 12.0, 0.0)
            runner.scan(scan, world.ahead() - LIDAR_TO_BUMPER, None, clock)
        press = world.now('press')
        if press and not down:
            runner.press(press)
        down = press
        command = runner.tick(clock, armed=True)
        out.append((names[runner.active.state['id']], command))
        world.move(command)
        if runner.state == DONE:
            break
    return out


class Buttons:
    A, B, X, Y = 'ABXY'

    def __class_getitem__(cls, name):
        return name


def run_code(given, world, seconds, modules, monkeypatch):
    """Drive with the exported Python on the library's functions."""
    car = SimpleNamespace(top=0.25, sent=(0.0, 0.0), down=None)

    def send(speed, angle):
        car.sent = (speed * car.top, angle)

    rc = SimpleNamespace(
        get_delta_time=lambda: DT,
        camera=SimpleNamespace(get_color_image_no_copy=world.picture),
        lidar=SimpleNamespace(get_samples=world.samples),
        physics=SimpleNamespace(
            get_encoder_speed=lambda: world.speed,
            get_angular_velocity=lambda: (0.0, 0.0, world.rate),
        ),
        controller=SimpleNamespace(
            Button=Buttons, was_pressed=lambda b: world.now('press') == b and car.down != b
        ),
        drive=SimpleNamespace(
            set_max_speed=lambda v: setattr(car, 'top', v),
            get_max_speed=lambda: car.top,
            set_speed_angle=send,
        ),
    )
    core = SimpleNamespace(create_racecar=lambda: rc)
    monkeypatch.setitem(sys.modules, 'racecar_core', core)
    student, out = {'__name__': 'student'}, []
    exec(compile(to_python(checked(given)), 'program', 'exec'), student)
    student['start']()
    for _ in range(round(seconds / DT)):
        student['update']()
        car.down = world.now('press')
        out.append((student['state'], car.sent))
        world.move(car.sent)
    return out


def visits(passes):
    """Return [state, its first pass] for each visit."""
    out = []
    for n, (name, _) in enumerate(passes):
        if not out or out[-1][0] != name:
            out.append([name, n])
    return out


LIDAR_TO_BUMPER = 0.049
DRIVE = steps((0.5, 0.5, 0), (0.5, 0.5, 1), (0.3, -0.5, 0))
STATIC = {'mode': 0, 'kd': 0}
NEAR = when('safety_stop', 'c', distance=0.8)
COURSES = {
    'line, marker, clear path, walls, steps': (
        program(
            state(
                'a',
                'line_follow',
                when('marker', 'b', target_marker='7', size=90),
                name='Line',
                speed=60,
                settings=BLUE,
            ),
            state('b', 'stop', when('path_clear', 'c', distance=1, seconds=1), name='Wait'),
            state('c', 'wall_follow', when('distance', 'd', meters=0.5), name='Walls'),
            state('d', 'instruction_follow', when('finished', 'e'), name='Steps', settings=DRIVE),
            state('e', 'end', name='End'),
        ),
        lambda t: {
            'line': 400 - round(20 * t),
            'side': 60 + round(20 * t),
            'ahead': 0.7 if 1.6 < t < 3 else 5,
        },
        9,
        ['Line', 'Wait', 'Walls', 'Steps', 'End'],
    ),
    'lost line, marker, button, turn': (
        program(
            state('a', 'line_follow', when('lost', 'b', seconds=0.5), name='Line', settings=BLUE),
            state('b', 'marker_follow', NEAR, name='Marker', settings={'target_marker': '7'}),
            state('c', 'stop', when('button', 'd', button='X'), name='Wait'),
            state(
                'd', 'wall_follow', when('turn', 'e', degrees=10), name='Walls', settings=STATIC
            ),
            state('e', 'stop', name='Stand'),
            stop_distance=0.3,
        ),
        lambda t: {
            'line': 420 if t < 1 else None,
            'side': 70 if t > 1 else None,
            'marker': 420,
            'ahead': 0.6 if 3 < t < 4 else 5,
            'press': 'X' if 4.5 < t < 4.7 else None,
        },
        9,
        ['Line', 'Marker', 'Wait', 'Walls', 'Stand'],
    ),
    'safety stop between walls': (
        program(
            state('a', 'wall_follow', when('time', 'b', seconds=3), name='Walls'),
            state('b', 'stop', name='Stand'),
        ),
        lambda t: {'ahead': 0.4 if 1 < t < 2 else 5},
        4,
        ['Walls', 'Stand'],
    ),
}


@needs_library
@pytest.mark.parametrize('course', COURSES)
def test_the_code_drives_as_the_program(course, modules, monkeypatch):
    given, seen, seconds, states = COURSES[course]
    ran = run_program(given, World(seen), seconds)
    coded = run_code(given, World(seen), seconds, modules, monkeypatch)
    assert [v[0] for v in visits(ran)] == states
    assert [v[0] for v in visits(coded)] == states
    for a, b in zip(visits(ran), visits(coded), strict=True):
        assert abs(a[1] - b[1]) <= 4, (a, b)  # passes, 1/30 s each
    same = [(p[1], q[1]) for p, q in zip(ran, coded, strict=False) if p[0] == q[0]]
    assert len(same) > 0.9 * len(ran)
    off = [max(abs(a - b) for a, b in zip(*pair, strict=True)) for pair in same]
    assert np.mean(off) < 0.03
