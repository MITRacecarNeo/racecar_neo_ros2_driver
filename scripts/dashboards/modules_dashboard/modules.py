#!/usr/bin/env python3
"""
RACECAR Neo Modules service: build a state machine on a graph and drive it.

The page (modules.html, scripts/web/state_graph.js) edits a program of states
and transitions. module_program.checked reads it, ModuleNode (modulekit.py)
runs it, and this file adds the path driven, the log, the program files and the
display (moduleview.py). module_code.to_python writes the program in Python.

  graph -> POST /play -> module_program.checked -> ModuleRunner, 30 Hz -> /drive
                                 /odom/integrated -> Trace (driven path)
  shown state -> POST /view -> View -> GET /frame or /lidar, while the page asks

Programs are .modules.json files (docs/modules.md), stored in programs/ under
the data root. A run ends when no page has asked for the state for
PAGE_GONE_SEC.

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper or the safety
override.
"""

import json
import math
from pathlib import Path
import sys
import time
from typing import Any
from urllib.parse import unquote

from nav_msgs.msg import Odometry
from racecar_neo_ros2_driver import apps, car_profile, data_root, detection_model, module_program
from racecar_neo_ros2_driver.behaviors import STALE_SEC
from racecar_neo_ros2_driver.module_code import to_python
from racecar_neo_ros2_driver.module_program import checked, ModuleError
from racecar_neo_ros2_driver.module_runner import (
    CAMERA,
    DETECTIONS,
    InstructionFollow,
    LIDAR,
)
from racecar_neo_ros2_driver.run_trace import SETTLE_SEC, STILL_MPS, STILL_SEC, Trace
from racecar_neo_ros2_driver.step_runner import DONE, RUNNING, STOPPED
import rclpy

PORT = apps.port('modules')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import modulekit  # noqa: E402
import moduleview  # noqa: E402
import programkit  # noqa: E402
import webui  # noqa: E402

PAGE_GONE_SEC = 2.5  # the page asks for the state several times a second
LISTEN_SEC = 10.0  # the sensors stay subscribed this long after a run
MARK_STEP_M = 0.05  # states entered closer together share a mark on the map
VIEW_SEC = 3.0  # and this long after the display last asked for them
MAX_VIEWS = 8  # of the open pages
LOG_EVERY = 3  # ticks per log row
MAX_FILE = 1024 * 1024
MAX_MARKS = 200
SHIPPED = programkit.CONFIG_DIR / 'modules'
STEPS_SUFFIX = '.blocks.json'
STEPS_SHIPPED = BASE.parent / 'instructionfollow_dashboard' / 'programs'

_marks = labkit.Marks()
LOG = labkit.RunLog('modules', 't,state,throttle,steer,setpoint_ms,speed_ms,x,y,heading', _marks)


class ModulesNode(modulekit.ModuleNode):
    """The runner of the page: also keeps the path, the states along it and a log."""

    def __init__(self) -> None:
        super().__init__()
        self.speeds = programkit.car_model()[0]
        self.page_at: float | None = None
        self.trace: Trace | None = None
        self.entered: list[list[Any]] = []  # [x, y, state] where each state began
        self.number = 0  # of the run
        self._pose = (0.0, 0.0, 0.0)
        self._speed = 0.0
        self._state_was: str | None = None
        self._ended_at: float | None = None
        self._moved_at = 0.0
        self._count = 0
        self._run_needs: set[str] = set()
        self._views: dict[str, moduleview.View] = {}

    def listen(self, sensors: set[str]) -> None:
        """Subscribe to what a program uses, and to what the display shows."""
        self._run_needs = set(sensors)
        self._refresh(time.monotonic())

    def _refresh(self, now: float) -> None:
        views = [v for v in self._views.values() if now - v.asked_at < VIEW_SEC]
        needs = self._run_needs.union(*(v.needs for v in views))
        if needs != set(self._subs):
            super().listen(needs)

    def _odom_cb(self, msg: Odometry) -> None:
        super()._odom_cb(msg)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._pose = (p.x, p.y, yaw)
        self._speed = msg.twist.twist.linear.x

    def problem(self, now: float) -> str:
        gone = self.page_at is None or now - self.page_at > PAGE_GONE_SEC
        return super().problem(now) or ('page_closed' if gone else '')

    def step(self, now: float) -> tuple[float, float]:
        with self.lock:
            command = super().step(now)
            self._follow(now)
            self._count += 1
            if self.trace is not None and not self.trace.closed and self._count % LOG_EVERY == 0:
                self._log(*command)
            idle = self._ended_at is not None and now - self._ended_at > LISTEN_SEC
            if self._run_needs and idle and not self.runner.running and not self.starting:
                self.listen(set())
            self._refresh(now)
        return command

    def _follow(self, now: float) -> None:
        """Extend the driven path and mark the states along it."""
        runner = self.runner
        if runner.state == RUNNING and self.trace is None:
            self.trace = Trace(self.number, self._pose)
        trace = self.trace
        if trace is None or trace.closed:
            return
        trace.add(self._pose)
        state = runner.active.state['id'] if runner.active else None
        if state is not None and state != self._state_was:
            self._state_was = state
            _marks.add(runner.active.state['name'] if runner.active else '')
            mark = [round(trace.pose[0], 3), round(trace.pose[1], 3), state]
            last = self.entered[-1] if self.entered else None
            if last and math.dist(last[:2], mark[:2]) < MARK_STEP_M:
                self.entered[-1] = mark
            elif len(self.entered) < MAX_MARKS:
                self.entered.append(mark)
        if runner.running:
            return
        if self._ended_at is None:
            self._ended_at = self._moved_at = now
        if abs(self._speed) > STILL_MPS:
            self._moved_at = now
        trace.closed = now - self._moved_at > STILL_SEC or now - self._ended_at > SETTLE_SEC

    def _log(self, speed: float, steer: float) -> None:
        assert self.trace is not None
        states = [s['id'] for s in self.runner.program['states']]
        number = states.index(self._state_was) + 1 if self._state_was in states else 0
        x, y, yaw = self.trace.pose
        LOG.rows.append(
            f'{labkit.now()},{number},{speed:.3f},{steer:.3f},{self.speeds.speed_of(speed):.3f},'
            f'{self._speed:.3f},{x:.3f},{y:.3f},{math.degrees(yaw):.1f}\n'
        )

    def play(self, program: Any) -> str:
        with self.lock:
            going = self.runner.running
            wrong = super().play(program)
            if not wrong and not going:
                self._clear()
                self.number += 1
        return wrong

    def _clear(self) -> None:
        self.trace, self._ended_at, self._state_was = None, None, None
        self.entered = []

    def pause(self) -> None:
        with self.lock:
            self.runner.pause()

    def stop(self) -> None:
        with self.lock:
            self.runner.stop()

    def reset(self) -> None:
        """Go back to Start and clear the path."""
        with self.lock:
            self.runner.restart()
            self._clear()

    # -- the display --

    def show(self, kind: Any, state: Any, max_speed: Any) -> dict[str, Any]:
        """Take what the display shows; return its key for view_of, or why it is empty."""
        if kind not in moduleview.VIEWS:
            raise ModuleError(module_program.DAMAGED)
        state = moduleview.draft_state(state)
        try:
            top = module_program.Number('Max speed', 0.25, 0, 1).read(max_speed)
        except ValueError as e:
            raise ModuleError(str(e)) from e
        view = moduleview.View(kind, state, top)
        key = moduleview.key_of(kind, state, top)
        with self.lock:
            view = self._views.pop(key, view)
            self._views[key] = view
            while len(self._views) > MAX_VIEWS:
                del self._views[next(iter(self._views))]
        steps = programkit.step_rows(view.steps(), top * state['speed'] / 100, self.speeds)
        return {'ok': True, 'key': key, 'empty': view.empty, 'steps': steps}

    def view_of(self, key: str) -> moduleview.View | None:
        """Return a view, and keep its sensors for the next VIEW_SEC."""
        with self.lock:
            view = self._views.get(key)
            if view is not None:
                view.asked_at = time.monotonic()
        return view

    def newest(self, sensor: str) -> tuple[float, Any] | None:
        """Return a sensor's newest data and its time, None when it is silent."""
        held = self.latest.get(sensor)
        return held if held and time.monotonic() - held[0] <= STALE_SEC else None

    def program(self) -> dict[str, Any] | None:
        with self.lock:
            return self.runner.program or None

    def shown(self) -> dict[str, Any]:
        with self.lock:
            r = self.runner
            out = super().shown()
            ended = r.state in (STOPPED, DONE)
            steps = r.active.behavior if r.active else None
            return {
                **out,
                'number': self.number,
                'message': out['driver'] or modulekit.PROBLEMS.get(r.reason, ''),
                'held': None if r.active is None or ended else round(r.t - r.active.start, 1),
                'setpoint': round(self.speeds.speed_of(out['speed']), 2),
                'encoder': round(self._speed, 2),
                'path': None if self.trace is None else self.trace.shown()['points'],
                'pose': None if self.trace is None else self.trace.pose,
                'entered': self.entered,
                'step': (
                    [steps.steps.index, round(steps.steps.left, 2)]
                    if isinstance(steps, InstructionFollow)
                    else None
                ),
            }


# -- programs on the car --


def programs_dir() -> Path:
    return data_root.data_dir('programs')


SHELF = programkit.Shelf(module_program.SUFFIX, SHIPPED, lambda: programs_dir())
STEPS = programkit.Shelf(STEPS_SUFFIX, STEPS_SHIPPED, lambda: programs_dir())


def draft(program: Any) -> dict[str, Any]:
    """Return a program that may be unfinished; ModuleError when it is damaged."""
    try:
        return checked(program, draft=True)
    except ModuleError:
        raise
    except (AttributeError, KeyError, TypeError, ValueError, RecursionError) as e:
        raise ModuleError(module_program.DAMAGED) from e


def opened(text: str) -> dict[str, Any]:
    """Return a file's program for the page."""
    try:
        program = json.loads(text)
    except (TypeError, ValueError, RecursionError) as e:
        raise ModuleError('The file is not a Modules program.') from e
    return {'ok': True, 'program': draft(program)}


def file_text(body: dict[str, Any]) -> str:
    return json.dumps(draft(body.get('program')), indent=2) + '\n'


def steps(name: str) -> dict[str, Any]:
    """Return a drive program of the car, as Instruction Follow's settings hold it."""
    f = STEPS.files().get(name)
    if f is None:
        raise ModuleError('The program is no longer on the car.')
    try:
        program = module_program.step_program.from_file(json.loads(f.read_text()))[0]
    except (AttributeError, KeyError, TypeError, ValueError, RecursionError) as e:
        raise ModuleError(module_program.DAMAGED) from e
    return {'ok': True, 'settings': {'name': name, 'program': program}}


def classes() -> list[str]:
    """Return the class names of the model that detections run with."""
    params = car_profile.node_params('edgetpu', 'edgetpu_node', programkit.CONFIG_DIR)
    chosen = Path(str(params.get('model_path') or '')).name
    model = next((m for m in detection_model.model_files() if m.path.name == chosen), None)
    try:
        return sorted(set(detection_model.class_names(model.path).values())) if model else []
    except (OSError, ValueError, RuntimeError):
        return []


def catalog() -> dict[str, Any]:
    """Return what the editor offers; `saved` are the dashboards' settings."""
    out = module_program.catalog()
    for name, module in out['modules'].items():
        module['saved'] = modulekit.saved_settings(name)
    return {**out, 'classes': classes(), 'steps': [p['name'] for p in STEPS.listed()]}


class Handler(webui.AppHandler):
    max_body = MAX_FILE
    node: ModulesNode

    def do_GET(self) -> None:
        if self.serve_asset():
            return
        if self.path == '/':
            self.page(BASE / 'modules.html')
        elif self.path == '/state':
            self.node.page_at = time.monotonic()
            self.send_json(self.node.shown())
        elif self.path == '/catalog':
            self.send_json(catalog())
        elif self.path.startswith('/frame?'):
            self._frame()
        elif self.path.startswith('/lidar?'):
            self._lidar()
        elif self.path == '/running':
            self.send_json({'program': self.node.program()})
        elif self.path == '/programs':
            self.send_json(SHELF.listed())
        elif self.path.startswith('/programs/'):
            f = SHELF.files().get(unquote(self.path.removeprefix('/programs/')))
            if f is None:
                self._answer('The program is no longer on the car.', 404)
            else:
                self._try(lambda: opened(f.read_text()))
        elif self.path.startswith('/steps/'):
            self._try(lambda: steps(unquote(self.path.removeprefix('/steps/'))))
        elif not LOG.get(self):
            self.send_error(404)

    def _frame(self) -> None:
        view = self.node.view_of(self.path.split('?')[1])
        if view is None or view.kind not in ('camera', 'mask') or view.empty:
            self.send_error(404)
            return
        picture, objects = self.node.newest(CAMERA), self.node.newest(DETECTIONS)
        if picture is None:
            self._answer(modulekit.PROBLEMS['no_camera'], 503)
            return
        data = view.jpeg(*picture, objects[1] if objects else None)
        self.send(200, data, 'image/jpeg', cache='no-store')

    def _lidar(self) -> None:
        view = self.node.view_of(self.path.split('?')[1])
        if view is None:
            self.send_error(404)
            return
        scan = self.node.newest(LIDAR)
        if scan is None:
            self._answer(modulekit.PROBLEMS['no_lidar'], 503)
        else:
            self.send_json(view.lidar(scan[1], self.node.yaw))

    def _answer(self, wrong: str, code: int = 409) -> None:
        self.send_json({'ok': not wrong, 'message': wrong}, 200 if not wrong else code)

    def _try(self, work: Any, code: int = 400) -> None:
        """Send what `work` returns, or the problem it finds in the program."""
        try:
            self.send_json(work())
        except ModuleError as e:
            self.send_json({'ok': False, 'message': str(e), 'state': e.state, 'row': e.row}, code)

    def _check(self, body: dict[str, Any]) -> dict[str, Any]:
        draft(body.get('program'))
        return {'ok': True, 'code': to_python(checked(body['program']))}

    def _play(self, body: dict[str, Any]) -> dict[str, Any]:
        draft(body.get('program'))
        self.node.page_at = time.monotonic()
        wrong = self.node.start(body['program'])
        return {'ok': not wrong, 'message': wrong}

    def _save(self, body: dict[str, Any]) -> dict[str, Any]:
        code, wrong = SHELF.store(body.get('name'), file_text(body), body.get('replace') is True)
        return {'ok': code == 200, 'message': wrong}

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        if LOG.post(self):
            return
        simple = {'/pause': self.node.pause, '/stop': self.node.stop, '/reset': self.node.reset}
        work = {
            '/check': self._check,
            '/play': self._play,
            '/view': lambda b: self.node.show(b.get('kind'), b.get('state'), b.get('max_speed')),
            '/programs/save': self._save,
            '/export': lambda b: {'ok': True, 'text': file_text(b)},
            '/import': lambda b: opened(b.get('text')),
        }
        if self.path in simple:
            simple[self.path]()
            self._answer('')
        elif self.path in work:
            body = self.read_json()
            # An unfinished program is an answer of /check, not an error.
            code = 200 if self.path == '/check' else 400
            self._try(lambda: work[self.path](body), code)
        elif self.path == '/programs/delete':
            self._answer(SHELF.delete(str(self.read_json().get('name'))))
        else:
            self.send_error(404)


def main() -> None:
    rclpy.init()
    Handler.node = ModulesNode()
    print(f'Modules on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(Handler.node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
