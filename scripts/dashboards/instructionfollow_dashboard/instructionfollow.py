#!/usr/bin/env python3
"""
RACECAR Neo instruction-follow service: drive from a list of steps, as a web dashboard.

The page builds a program from blocks (scripts/web/step_blocks.js). Each step
is a time, a speed and an angle; the car follows the steps on a clock and
corrects nothing. The page draws the ideal path of the program and, over it,
the path the car drove by its odometry.

  program -> step_program.queue -> StepRunner, 50 Hz -> /drive
                    |                                      |
              ideal_path         /odom/integrated -> Trace (driven path)

Programs are modblocks files (step_program.py), stored in programs/ under the
data root.

The program stops when something comes closer than stop_distance in the car's
path, when the lidar or the odometry goes silent, when another app drives,
and when no page has asked for the state for PAGE_GONE_SEC. Releasing RB
pauses it; only Play goes on.

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper or the safety
override. Angles use the student convention (positive = right), negated on
publish as on the other dashboards.
"""

from collections import deque
import json
import math
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any
from urllib.parse import unquote

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from racecar_neo_ros2_driver import apps, car_profile, data_root, frames, steering, step_program
from racecar_neo_ros2_driver.lidar_path import distance_ahead, distance_behind
from racecar_neo_ros2_driver.nav import SpeedMap
from racecar_neo_ros2_driver.nav_bridge_node import DEFAULTS as BAND
from racecar_neo_ros2_driver.nav_bridge_node import speed_map
from racecar_neo_ros2_driver.qos import LATCHED
from racecar_neo_ros2_driver.step_program import ProgramError, Step
from racecar_neo_ros2_driver.step_runner import DONE, PAUSED, RUNNING, StepRunner
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import yaml

PORT = apps.port('instructionfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

CONFIG_DIR = BASE.parents[2] / 'config'
RATE_HZ = 50.0
STALE_SEC = 0.5  # sensor data older than this counts as missing
MUX_STALE_SEC = 1.5  # mux_node reports twice a second
PAGE_GONE_SEC = 2.5  # the page asks for the state several times a second
TRACE_STEP_M = 0.015
STILL_MPS = 0.02
STILL_SEC = 0.3  # standing this long ends a run's trace
SETTLE_SEC = 3.0  # and this long after the last step in any case
KEPT_RUNS = 3  # earlier runs on the map
LOG_EVERY = 5  # ticks per log row
MAX_FILE = 1024 * 1024
SUFFIX = '.blocks.json'
PROGRAM_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,39}')
SHIPPED = BASE / 'programs'

_lock = threading.RLock()
_marks = labkit.Marks()


def _clean(p: dict[str, Any]) -> None:
    """Clamp every tunable into its range. Caller holds _lock."""
    p['max_speed'] = labkit.clamp_speed(p['max_speed'])
    p['stop_distance'] = max(0.0, min(5.0, float(p['stop_distance'])))


TUNE_KEYS = ('stop_distance',)
TUNING = labkit.Tuning(
    'instructionfollow',
    BASE / 'instructionfollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=_clean,
    fixed=('max_speed',),
)
_params = TUNING.params
LOG = labkit.RunLog(
    'instructionfollow', 't,step,speed,angle,setpoint_ms,speed_ms,x,y,heading_deg', _marks
)


def car_model() -> tuple[SpeedMap, steering.SteeringTable]:
    """Return the car's speed band and steering table, the stock table until it is calibrated."""
    band = {**BAND, **car_profile.node_params('nav_bridge', 'nav_bridge_node', CONFIG_DIR)}
    throttle = car_profile.node_params('throttle', 'throttle_node', CONFIG_DIR)
    table = steering.load()
    if table is None:
        stock = yaml.safe_load((CONFIG_DIR / 'calibration_stock.yaml').read_text())
        table = steering.from_params(stock['steering']['steering_table'])
    assert table is not None
    return speed_map(band, throttle), table


# -- the driven path --


class Trace:
    """The path of one run from the odometry, in the frame of the car's pose at the start."""

    def __init__(self, number: int, origin: tuple[float, float, float]) -> None:
        self.number = number
        self.origin = origin
        self.points: list[list[float]] = [[0.0, 0.0]]
        self.ends: list[list[float]] = []  # the pose at the end of each step
        self.pose = [0.0, 0.0, 0.0]
        self.gap: tuple[float, float] | None = None
        self.closed = False

    def add(self, pose: tuple[float, float, float]) -> None:
        dx, dy = pose[0] - self.origin[0], pose[1] - self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        turn = math.remainder(pose[2] - self.origin[2], math.tau)
        self.pose = [
            round(dx * c + dy * s, 4),
            round(dy * c - dx * s, 4),
            # Unwrapped, so a spiral keeps its turns.
            round(self.pose[2] + math.remainder(turn - self.pose[2], math.tau), 4),
        ]
        last = self.points[-1]
        if math.hypot(self.pose[0] - last[0], self.pose[1] - last[1]) >= TRACE_STEP_M:
            self.points.append([round(v, 3) for v in self.pose[:2]])

    def shown(self) -> dict[str, Any]:
        return {
            'number': self.number,
            'points': [*self.points, [round(v, 3) for v in self.pose[:2]]],
            'ends': self.ends,
            'gap': None if self.gap is None else [round(self.gap[0], 3), round(self.gap[1], 1)],
        }


class InstructionFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('instructionfollow')
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('instructionfollow')
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        # /odom has the speed only; its pose is always 0.
        self.create_subscription(
            Odometry, '/odom/integrated', self._odom_cb, qos_profile_sensor_data
        )
        self.create_subscription(String, '/mux/state', self._mux_cb, LATCHED)
        self.create_timer(1.0 / RATE_HZ, self._actuate)

        self.speeds, self.table = car_model()
        self.runner = StepRunner()
        self.top_speed = 0.0  # of the program being run
        self.ideal: list[list[float]] = []  # its pose at the end of each step
        self.trace: Trace | None = None
        self.runs: deque[Trace] = deque(maxlen=KEPT_RUNS)
        self._runs_made = 0
        self._mount = frames.laser_mount()
        self._ahead: float | None = None
        self._behind: float | None = None
        self._scan_at: float | None = None
        self._pose = (0.0, 0.0, 0.0)
        self._speed = 0.0
        self._odom_at: float | None = None
        self._armed = False
        self._mux_at: float | None = None
        self.page_at: float | None = None
        self._ended_at: float | None = None
        self._moved_at = 0.0
        self._refused = ''
        self._ticks = 0

    # -- topics --

    def _scan_cb(self, msg: LaserScan) -> None:
        self._scan_at = time.monotonic()
        self._ahead = distance_ahead(msg, self._mount)
        self._behind = distance_behind(msg, self._mount)

    def _odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._pose = (p.x, p.y, yaw)
        self._speed = msg.twist.twist.linear.x
        self._odom_at = time.monotonic()

    def _mux_cb(self, msg: String) -> None:
        self._armed = json.loads(msg.data).get('source') == 'autonomy'
        self._mux_at = time.monotonic()

    # -- control --

    def problem(self, now: float) -> str:
        """Return what forbids driving the current step, '' for nothing."""

        def silent(at: float | None) -> bool:
            return at is None or now - at > STALE_SEC

        if self.page_at is None or now - self.page_at > PAGE_GONE_SEC:
            return 'page_closed'
        if self._refused:
            return 'other_driver'
        if silent(self._odom_at):
            return 'no_odometry'
        with _lock:
            limit = _params['stop_distance']
        step = self.runner.step
        if limit <= 0 or step is None or step.speed == 0:
            return ''
        if silent(self._scan_at):
            return 'no_lidar'
        near = self._ahead if step.speed > 0 else self._behind
        return 'too_close' if near is not None and near < limit else ''

    def play(self, steps: list[Step], top_speed: float) -> str:
        """Start the program, or go on with a paused one; return what went wrong."""
        now = time.monotonic()
        with _lock:
            if self.runner.state == PAUSED:
                self.runner.resume()
                return ''
            if self.runner.active:
                return ''
            if self._refused:
                return self._refused
            if not steps:
                return 'Add a drive step to the program.'
            if self._odom_at is None or now - self._odom_at > STALE_SEC:
                return 'No odometry data.'
            self._keep_trace()
            if steps != self.runner.steps or top_speed != self.top_speed:
                self.runs.clear()  # paths of another program do not compare
            self.top_speed = top_speed
            self.ideal = step_program.ideal_path(steps, top_speed, self.speeds, self.table)[1]
            self.runner.play(steps)
            self._ended_at = None
            _marks.add('Play')
        return ''

    def pause(self) -> None:
        with _lock:
            self.runner.pause()

    def stop(self) -> None:
        with _lock:
            self.runner.stop()

    def reset(self) -> None:
        """Clear the driven paths and fill the queue again."""
        with _lock:
            self.runner.stop()
            self.runner.reset()
            self.trace, self._ended_at = None, None
            self.runs.clear()

    def _keep_trace(self) -> None:
        if self.trace is not None:
            self.trace.closed = True
            self.runs.append(self.trace)
            self.trace = None

    def _follow(self, now: float, before: int) -> None:
        """Extend the driven path; `before` is the step the last tick was in."""
        runner = self.runner
        if runner.state == RUNNING and self.trace is None:
            self._runs_made += 1
            self.trace = Trace(self._runs_made, self._pose)
        trace = self.trace
        if trace is None or trace.closed:
            return
        trace.add(self._pose)
        # The last step ends where the car comes to rest.
        for _ in range(before, min(runner.index, len(runner.steps) - 1)):
            trace.ends.append(list(trace.pose))
        if runner.active:
            return
        if self._ended_at is None:
            self._ended_at = self._moved_at = now
        if abs(self._speed) > STILL_MPS:
            self._moved_at = now
        if now - self._moved_at > STILL_SEC or now - self._ended_at > SETTLE_SEC:
            trace.closed = True
            if runner.state == DONE:
                trace.ends.append(list(trace.pose))
                trace.gap = step_program.end_gap(self.ideal[-1], trace.pose)

    def step(self, now: float) -> tuple[float, float]:
        """Advance the program; return the /drive speed and the angle."""
        with _lock:
            armed = self._armed and self._mux_at is not None and now - self._mux_at < MUX_STALE_SEC
            before = self.runner.index
            speed, angle = self.runner.tick(now, armed, self.problem(now))
            self._follow(now, before)
            speed *= self.top_speed
            self._ticks += 1
            if self.trace is not None and not self.trace.closed and self._ticks % LOG_EVERY == 0:
                self._log(speed, angle)
        return speed, angle

    def _log(self, speed: float, angle: float) -> None:
        assert self.trace is not None
        x, y, yaw = self.trace.pose
        number = self.runner.index + 1 if self.runner.active else 0
        t, setpoint = labkit.now(), self.speeds.speed_of(speed)
        LOG.rows.append(
            f'{t},{number},{speed:.3f},{angle:.3f},{setpoint:.3f},{self._speed:.3f},'
            f'{x:.3f},{y:.3f},{math.degrees(yaw):.1f}\n'
        )

    def _actuate(self) -> None:
        speed, angle = self.step(time.monotonic())
        allowed = self.drive_gate.allow(speed != 0.0)
        self._refused = '' if allowed else self.drive_gate.refused or 'Another app is driving.'
        if allowed:
            self._pub.publish(labkit.drive_msg(speed, angle, reverse=True))

    # -- the page --

    def shown(self) -> dict[str, Any]:
        with _lock:
            r, step = self.runner, self.runner.step
            running = r.active and step is not None
            speed = step.speed * self.top_speed if r.state == RUNNING and step else 0.0
            return {
                'state': r.state,
                'reason': r.reason,
                'driver': self._refused,
                'index': r.index,
                'count': len(r.steps),
                'left': round(r.left, 2) if running else None,
                'block': step.block if running and step else None,
                'setpoint': round(self.speeds.speed_of(speed), 2),
                'speed': round(self._speed, 2),
                'ahead': None if self._ahead is None else round(self._ahead, 2),
                'run': None if self.trace is None else self.trace.shown(),
                'pose': None if self.trace is None else self.trace.pose,
                'goal': self.ideal[-1] if self.ideal else None,
                'kept': [t.number for t in self.runs],
                'params': dict(_params),
            }

    def kept(self) -> list[dict[str, Any]]:
        with _lock:
            return [t.shown() for t in self.runs]


# -- programs on the car --


def programs_dir() -> Path:
    return data_root.data_dir('programs')


def program_files() -> dict[str, Path]:
    """Return the stored programs by name; one of the car's own hides a shipped one."""
    found = {}
    for folder in (SHIPPED, programs_dir()):
        for f in sorted(folder.glob(f'*{SUFFIX}')):
            found[f.name.removesuffix(SUFFIX)] = f
    return found


def listed() -> list[dict[str, Any]]:
    return [
        {'name': name, 'shipped': f.parent == SHIPPED, 'time': f.stat().st_mtime}
        for name, f in sorted(program_files().items(), key=lambda item: item[0].lower())
    ]


def opened(text: str) -> dict[str, Any]:
    """Return a file's program and maximum speed for the page."""
    try:
        program, top_speed = step_program.from_file(json.loads(text))
    except ProgramError:
        raise
    except (ValueError, AttributeError, KeyError, TypeError, RecursionError) as e:
        raise ProgramError('The file is not a modblocks program.') from e
    return {'ok': True, 'program': program, 'max_speed': top_speed}


def file_text(body: dict[str, Any]) -> str:
    return json.dumps(step_program.to_file(body['program'], body['max_speed']), indent=2) + '\n'


def store(name: Any, text: str, replace: bool) -> tuple[int, str]:
    """Store a program; return the HTTP status and the reason for a refusal."""
    if not isinstance(name, str) or not PROGRAM_NAME.fullmatch(name.strip()):
        return 400, 'Use letters, digits, spaces, _ and - in the name, a letter or digit first.'
    name = name.strip()
    if (SHIPPED / f'{name}{SUFFIX}').exists():
        return 400, 'A program that comes with the car has this name.'
    target = programs_dir() / f'{name}{SUFFIX}'
    if target.exists() and not replace:
        return 409, 'exists'
    part = target.with_name(f'.{name}.part')
    try:
        part.write_text(text)
        part.replace(target)
    except OSError as e:
        part.unlink(missing_ok=True)
        return 500, f'The car could not save the program: {e.strerror}.'
    return 200, ''


def delete(name: str) -> str:
    f = program_files().get(name)
    if f is None or f.parent == SHIPPED:
        return 'The program is no longer on the car.'
    f.unlink()
    return ''


class Handler(webui.AppHandler):
    max_body = MAX_FILE
    node: InstructionFollowNode

    def do_GET(self) -> None:
        if self.serve_asset():
            return
        if self.path == '/':
            self.page(BASE / 'instructionfollow.html')
        elif self.path == '/state':
            self.node.page_at = time.monotonic()
            self.send_json(self.node.shown())
        elif self.path == '/runs':
            self.send_json(self.node.kept())
        elif self.path == '/programs':
            self.send_json(listed())
        elif self.path.startswith('/programs/'):
            f = program_files().get(unquote(self.path.removeprefix('/programs/')))
            if f is None:
                self._answer('The program is no longer on the car.', 404)
            else:
                self._try(lambda: opened(f.read_text()))
        elif not LOG.get(self):
            self.send_error(404)

    def _answer(self, wrong: str, code: int = 409) -> None:
        self.send_json({'ok': not wrong, 'message': wrong}, 200 if not wrong else code)

    def _try(self, work: Any) -> None:
        """Send what `work` returns, or the problem it finds in the program."""
        try:
            self.send_json(work())
        except ProgramError as e:
            self.send_json({'ok': False, 'message': str(e), 'block': e.block}, 400)
        except (AttributeError, KeyError, TypeError, RecursionError):
            self._answer('The program is damaged.', 400)

    def _preview(self, body: dict[str, Any]) -> dict[str, Any]:
        steps = step_program.queue(body['program'])
        top = step_program.max_speed(body['max_speed'])
        speeds, table = self.node.speeds, self.node.table
        path, ends = step_program.ideal_path(steps, top, speeds, table)
        return {
            'ok': True,
            'steps': [
                {
                    'time': s.time,
                    'speed': s.speed,
                    'angle': s.angle,
                    'mps': round(speeds.speed_of(s.speed * top), 2),
                    'function': s.function,
                    'block': s.block,
                }
                for s in steps
            ],
            'code': step_program.to_python(body['program'], top),
            'path': path,
            'ends': ends,
            'total': round(sum(s.time for s in steps), 2),
            # The m/s the car targets from the lowest speed to the highest.
            'range': (
                [speeds.min_mps, round(speeds.speed_of(top), 2)]
                if speeds.speed_of(top)
                else [0, 0]
            ),
        }

    def _play(self, body: dict[str, Any]) -> dict[str, Any]:
        steps = step_program.queue(body['program'])
        wrong = self.node.play(steps, step_program.max_speed(body['max_speed']))
        return {'ok': not wrong, 'message': wrong}

    def _save(self, body: dict[str, Any]) -> dict[str, Any]:
        code, wrong = store(body.get('name'), file_text(body), body.get('replace') is True)
        return {'ok': code == 200, 'message': wrong}

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        if LOG.post(self):
            return
        simple = {'/pause': self.node.pause, '/stop': self.node.stop, '/reset': self.node.reset}
        work = {
            '/preview': self._preview,
            '/play': self._play,
            '/programs/save': self._save,
            '/export': lambda b: {'ok': True, 'text': file_text(b)},
            '/import': lambda b: opened(b['text']),
        }
        if self.path in simple:
            simple[self.path]()
            self._answer('')
        elif self.path in work:
            body = self.read_json()
            self._try(lambda: work[self.path](body))
        elif self.path == '/programs/delete':
            self._answer(delete(str(self.read_json().get('name'))))
        elif self.path == '/params':
            TUNING.update(self.read_json())
            self._answer('')
        elif self.path == '/save':
            TUNING.save()
            self._answer('')
        else:
            self.send_error(404)


def main() -> None:
    TUNING.load()
    rclpy.init()
    Handler.node = InstructionFollowNode()
    print(f'Instructions dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(Handler.node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
