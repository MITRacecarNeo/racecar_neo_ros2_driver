"""
Runs a Modules program: one behavior at a time, and the transitions out of it.

    idle -> waiting (until /drive is let through) -> running -> done (an End state)
    running -> paused by Pause or a released RB; Play goes on in the same state
    any -> stopped by Stop or a problem; Play starts from the first state

The owner passes every sensor message on as it arrives, and calls tick() at a
steady rate for the command. Behaviors react to their messages as in their
dashboards. At each tick the running state's transitions are checked from the
top; the first true one starts its state, which then runs for at least one
tick. Until a new state's behavior has its first data the last command stays.

Times in a state count while the program runs: not while it is paused, but
also while the safety stop holds the car.

Waypoint Follow does not give a command: the owner takes the waypoints from
goal() at each tick and has the navigator drive them, and tells the runner how
it goes with navigation(). No ROS dependency.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Iterable
import copy
from dataclasses import dataclass, field
import math
from typing import Any

import numpy as np
from racecar_neo_ros2_driver import behaviors, module_program, nav_drive, step_program
from racecar_neo_ros2_driver.behaviors import STALE_SEC
from racecar_neo_ros2_driver.module_program import END, side, STOP
from racecar_neo_ros2_driver.nav_drive import Goal, Status
from racecar_neo_ros2_driver.step_runner import (
    DONE,
    IDLE,
    PAUSED,
    RUNNING,
    StepRunner,
    STOPPED,
    WAITING,
)

CAMERA, LIDAR, DETECTIONS, ODOMETRY = 'camera', 'lidar', 'detections', 'odometry'
LOCATION = 'location'  # the pose on the loaded map
SENSORS = (CAMERA, LIDAR, DETECTIONS, ODOMETRY, LOCATION)
SILENT_SEC = {LOCATION: 3.0}  # it is sent once a second at least; the others: STALE_SEC
MARKER_RATE_HZ = 15.0  # pictures searched for markers per second, as in Marker Follow
STILL_MPS = 0.05
KEPT_SWITCHES = 50
BOUNCE_COUNT = 5  # this many switches within BOUNCE_SEC are states bouncing
BOUNCE_SEC = 1.0
NAV_REST_SEC = 1.0  # the navigator is held this long at each safety stop
NAV_HELD_SEC = 15.0  # held this long without getting on, a waypoint is out of reach
NAV_FREE_SEC = 2.0  # driving this long is getting on
# Not settings of a module: the dashboards' own values.
FIXED = {'process_width': 320, 'max_mps': 4.0, 'stop_distance': 0.0}


class Pace:
    """Let a message through at most `rate` times a second, as the dashboards do."""

    def __init__(self, rate: float) -> None:
        self._gap = 1.0 / rate
        self._last = -math.inf

    def due(self, now: float) -> bool:
        if now - self._last < self._gap:
            return False
        self._last = now
        return True


class Picture:
    """A camera picture; each search in it runs once, whoever asks."""

    def __init__(self, frame: np.ndarray) -> None:
        self.frame = frame
        self.size = (frame.shape[1], frame.shape[0])
        self._markers: dict[str, list[dict[str, Any]]] = {}

    def markers(self, marker_type: str) -> list[dict[str, Any]]:
        if marker_type not in self._markers:
            self._markers[marker_type] = behaviors.find_markers(self.frame, marker_type)
        return self._markers[marker_type]


@dataclass
class Trip:
    """What the car did since the state started."""

    seconds: float = 0.0
    meters: float = 0.0
    turned: float = 0.0  # degrees, positive to the right
    still: float = 0.0  # seconds without movement while the behavior wants to drive


@dataclass
class Around:
    """The free distances (m) from the car's bumpers, by the last scan; None is clear."""

    ahead: float | None = None
    behind: float | None = None
    scanned: bool = False
    reverse: bool = False  # the car drives, or wants to drive, backward
    localized: bool = False
    pose: tuple[float, float, float] | None = None  # on the map: meters, rad

    @property
    def near(self) -> float | None:
        """Return the distance on the side the car drives toward."""
        return self.behind if self.reverse else self.ahead

    def closer(self, distance: float) -> bool:
        return self.near is not None and self.near < distance


# -- behaviors --


class Behavior:
    """A state's behavior. `now` is the program's own clock, which stops in a pause."""

    needs: tuple[str, ...] = ()
    ready = True  # False until the first data after the state started

    def __init__(self, p: dict[str, Any]) -> None:
        self.p = p

    def picture(self, picture: Picture, now: float) -> None: ...

    def scan(self, scan: behaviors.Scan, measured: float | None) -> None: ...

    def objects(self, found: list[dict[str, Any]], size: tuple[int, int], now: float) -> None: ...

    def hands(self, hands: behaviors.Hands) -> None: ...

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        """Return (speed, steer); blocked: the safety stop held the car at the last tick."""
        return 0.0, 0.0


class Stop(Behavior):
    """Stand still with the wheels straight."""


class LineFollow(Behavior):
    needs = (CAMERA,)

    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        behaviors.clean_line(p)
        self.follower = behaviors.LineFollower()
        self._pace = Pace(behaviors.LINE_RATE_HZ)
        self.ready = False

    def picture(self, picture: Picture, now: float) -> None:
        if self._pace.due(now):
            self.follower.look(picture.frame, self.p)
            # Without a line so far there is no command yet: the last state's stays.
            self.ready = self.ready or self.follower.found

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        return self.follower.speed, self.follower.steer


class WallFollow(Behavior):
    needs = (LIDAR,)

    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        behaviors.clean_wall(p)
        self.follower = behaviors.WallFollower()
        self.ready = False

    def scan(self, scan: behaviors.Scan, measured: float | None) -> None:
        self.follower.look(scan, self.p, measured)
        self.ready = True

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        # The speed correction of speed_kp stays within the program's max speed.
        return min(self.follower.speed, self.p['top']), self.follower.steer


class TargetFollow(Behavior):
    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        behaviors.clean_target(p, 0.001)
        self.follower = behaviors.TargetFollower()
        self.ready = False

    def _see(self, target: dict[str, Any] | None, size: tuple[int, int], now: float) -> None:
        self.follower.see(target, size, self.p, now)
        self.ready = True

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        f = self.follower
        if blocked:
            f.speed = 0.0  # rises again from a stand
        f.drive(f.situation(self.p, now), self.p, dt)
        return f.speed, f.steer


class MarkerFollow(TargetFollow):
    needs = (CAMERA,)

    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        self._pace = Pace(MARKER_RATE_HZ)

    def picture(self, picture: Picture, now: float) -> None:
        if self._pace.due(now):
            found = picture.markers(self.p['marker_type'])
            self._see(behaviors.pick_marker(found, self.p), picture.size, now)


class CarFollow(TargetFollow):
    needs = (DETECTIONS,)

    def objects(self, found: list[dict[str, Any]], size: tuple[int, int], now: float) -> None:
        self._see(behaviors.pick_object(found, self.p)[1], size, now)


class WaypointFollow(Behavior):
    needs = (LOCATION,)

    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        self.status = Status()
        self.moving: float | None = None  # what the navigator sends now, m/s
        self.rests = False  # held by the safety stop
        self._rests_until = 0.0
        self._held_since: float | None = None
        self._free_since: float | None = None

    @property
    def finished(self) -> bool:
        return self.status.state == nav_drive.ARRIVED

    def unreachable(self, now: float) -> bool:
        held = self._held_since is not None and now - self._held_since >= NAV_HELD_SEC
        return self.status.state == nav_drive.FAILED or held

    def hold(self, blocked: bool, now: float) -> bool:
        """Take whether something is too close; return whether the car has to stand."""
        if blocked:
            self._rests_until = now + NAV_REST_SEC
            self._held_since = now if self._held_since is None else self._held_since
        self.rests = now < self._rests_until
        if self.rests or not self.moving:
            self._free_since = None
        elif self._free_since is None:
            self._free_since = now
        elif now - self._free_since >= NAV_FREE_SEC:
            self._held_since = None
        return self.rests


class InstructionFollow(Behavior):
    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        self.steps = StepRunner()
        self.steps.play(step_program.queue(p['program']))
        self._t = 0.0

    @property
    def finished(self) -> bool:
        return self.steps.state == DONE

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        if not blocked:  # the safety stop holds the queue too, so no step is cut short
            self._t += dt
        speed, angle = self.steps.tick(self._t, armed=True)
        return speed * self.p['speed'], angle


class ManualDrive(Behavior):
    """Drive by the controller, with the controls the program names."""

    def __init__(self, p: dict[str, Any]) -> None:
        super().__init__(p)
        self._hands = behaviors.Hands()

    def hands(self, hands: behaviors.Hands) -> None:
        self._hands = hands

    def drive(self, now: float, dt: float, blocked: bool) -> tuple[float, float]:
        return behaviors.hand_drive(self._hands, self.p)


BEHAVIORS: dict[str, type[Behavior]] = {
    'line_follow': LineFollow,
    'wall_follow': WallFollow,
    'marker_follow': MarkerFollow,
    'car_follow': CarFollow,
    'waypoint_follow': WaypointFollow,
    'instruction_follow': InstructionFollow,
    'manual_drive': ManualDrive,
    STOP: Stop,
    END: Stop,
}


# -- transitions --


class Watch:
    """A transition's condition, new each time its state starts."""

    needs: tuple[str, ...] = ()

    def __init__(self, s: dict[str, Any]) -> None:
        self.s = s

    def picture(self, picture: Picture, now: float) -> None: ...

    def objects(self, found: list[dict[str, Any]], now: float) -> None: ...

    def press(self, button: str) -> None: ...

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        raise NotImplementedError


class Finished(Watch):
    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return isinstance(behavior, InstructionFollow | WaypointFollow) and behavior.finished


class Unreachable(Watch):
    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return isinstance(behavior, WaypointFollow) and behavior.unreachable(now)


class AtWaypoint(Watch):
    needs = (LOCATION,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        s, pose = self.s, around.pose
        if not around.localized or pose is None:
            return False
        if math.dist(pose[:2], (s['x'], s['y'])) > s['radius']:
            return False
        if s['heading'] is None:
            return True
        off = math.remainder(math.degrees(pose[2]) - s['heading'], 360)
        return abs(off) <= s['tolerance']


class Unlocalized(Watch):
    needs = (LOCATION,)

    def __init__(self, s: dict[str, Any]) -> None:
        super().__init__(s)
        self._since: float | None = None

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        if around.localized:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.s['seconds']


class Localized(Watch):
    needs = (LOCATION,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return around.localized


class Seen(Watch):
    """
    Look for a line, a marker or an object of at least a size in pixels.

    Also what `lost` watches, by the time of the last sight.
    """

    def __init__(self, what: str, s: dict[str, Any]) -> None:
        super().__init__(s)
        self.what = what
        self.needs = (DETECTIONS,) if what == 'object' else (CAMERA,)
        self.now_there = False
        self.looked = False
        self.at = 0.0
        gains = {'speed': 0, 'angle_kp': 0, 'angle_kd': 0, 'speed_kp': 0}
        self._p: dict[str, Any] = {'max_detections': 100} | gains | FIXED | s
        self._pace = Pace(behaviors.LINE_RATE_HZ if what == 'line' else MARKER_RATE_HZ)
        if what == 'line':
            behaviors.clean_line(self._p)

    def _found(self, there: bool, now: float) -> None:
        self.now_there, self.looked = there, True
        if there:
            self.at = now

    def picture(self, picture: Picture, now: float) -> None:
        if self.what == 'object' or not self._pace.due(now):
            return
        if self.what == 'line':
            self._found(behaviors.see_line(picture.frame, self._p).error is not None, now)
        else:
            found = picture.markers(self._p['marker_type'])
            self._target(behaviors.pick_marker(found, self._p), now)

    def objects(self, found: list[dict[str, Any]], now: float) -> None:
        if self.what == 'object':
            self._target(behaviors.pick_object(found, self._p)[1], now)

    def _target(self, target: dict[str, Any] | None, now: float) -> None:
        self._found(target is not None and side(target) >= self.s.get('size', 0), now)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return self.now_there


class Lost(Seen):
    """Not seen for a time, counted from the start of the state at the earliest."""

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        gone = self.looked and not self.now_there
        return gone and trip.seconds - self.at >= self.s['seconds']


class SafetyStop(Watch):
    needs = (LIDAR,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return around.closer(self.s['distance'])


class PathClear(Watch):
    needs = (LIDAR,)

    def __init__(self, s: dict[str, Any]) -> None:
        super().__init__(s)
        self._since: float | None = None

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        if around.closer(self.s['distance']) or not around.scanned:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.s['seconds']


class Time(Watch):
    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return trip.seconds >= self.s['seconds']


class Distance(Watch):
    needs = (ODOMETRY,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return trip.meters >= self.s['meters']


class Turn(Watch):
    needs = (ODOMETRY,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        turned = {'left': -trip.turned, 'right': trip.turned, 'either': abs(trip.turned)}
        return turned[self.s['direction']] >= self.s['degrees']


class Button(Watch):
    def __init__(self, s: dict[str, Any]) -> None:
        super().__init__(s)
        self._pressed = False

    def press(self, button: str) -> None:
        self._pressed = self._pressed or button == self.s['button']

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return self._pressed


class Stuck(Watch):
    needs = (ODOMETRY,)

    def true(self, trip: Trip, around: Around, behavior: Behavior, now: float) -> bool:
        return trip.still >= self.s['seconds'] and trip.still > 0


def make_watch(row: dict[str, Any], state: dict[str, Any]) -> Watch:
    when, s = row['when'], row['settings']
    if when in ('line', 'marker', 'object'):
        return Seen(when, s)
    if when == 'lost':
        look_for = s.get('of') or {
            k: state['settings'][k] for k in module_program.FINDERS[s['what']]
        }
        return Lost(s['what'], {**look_for, 'seconds': s['seconds']})
    made: dict[str, Callable[[dict[str, Any]], Watch]] = {
        'finished': Finished,
        'safety_stop': SafetyStop,
        'path_clear': PathClear,
        'time': Time,
        'distance': Distance,
        'turn': Turn,
        'button': Button,
        'stuck': Stuck,
        'unreachable': Unreachable,
        'waypoint': AtWaypoint,
        'unlocalized': Unlocalized,
        'localized': Localized,
    }
    return made[when](s)


# -- the program --


@dataclass(frozen=True)
class Switch:
    """A change of state: when (program time), from, the transition's row, to."""

    at: float
    came: str
    row: int
    went: str


@dataclass
class Active:
    """The running state."""

    state: dict[str, Any]
    behavior: Behavior
    watches: list[Watch]
    start: float
    trip: Trip = field(default_factory=Trip)
    around: Around = field(default_factory=Around)
    needs: frozenset[str] = frozenset()
    number: int = 0  # of the states entered in all runs


class ModuleRunner:
    def __init__(self) -> None:
        self.program: dict[str, Any] = {}
        self.state = IDLE
        self.reason = ''  # why it paused or stopped, when nobody asked for it
        self.active: Active | None = None
        self.blocked = False  # held by the program's safety stop
        self.switches: deque[Switch] = deque(maxlen=KEPT_SWITCHES)
        self.t = 0.0  # seconds the program has run
        self.begun = False  # the car took the program's first command
        self.command = (0.0, 0.0)
        self._wanted = (0.0, 0.0)  # the command before the safety stop
        self._states: dict[str, dict[str, Any]] = {}
        self._ticked: float | None = None  # the owner's clock
        self._heard: dict[str, float] = {}  # each sensor's last message, the owner's clock
        self._odom: tuple[float, float, float] | None = None  # time, speed, yaw
        self._view = (640, 480)
        self._location: tuple[bool, tuple[float, float, float] | None] = (False, None)
        self._entered = 0
        self._changes: list[tuple[str, dict[str, Any]]] = []
        self._hands = (-math.inf, behaviors.Hands())  # when, on the owner's clock

    @property
    def running(self) -> bool:
        return self.state in (WAITING, RUNNING, PAUSED)

    @property
    def bouncing(self) -> bool:
        """Whether states follow each other too fast to be of use."""
        n = len(self.switches)
        return n >= BOUNCE_COUNT and self.t - self.switches[n - BOUNCE_COUNT].at <= BOUNCE_SEC

    def needed(self, program: dict[str, Any]) -> set[str]:
        """Return the sensors a checked program uses in any state."""
        return {s for state in program['states'] for s in self._make(state, program).needs}

    # -- buttons of the page --

    def play(self, program: dict[str, Any]) -> None:
        """Start a checked program from its first state. Later changes to it do not count."""
        self.program = copy.deepcopy(program)
        self._states = {s['id']: s for s in self.program['states']}
        self.t, self.command, self.reason, self.begun = 0.0, (0.0, 0.0), '', False
        self._wanted = (0.0, 0.0)
        self.switches.clear()
        self._changes.clear()
        self._enter(self.program['start'])
        self.state, self._ticked = WAITING, None

    def resume(self) -> None:
        if self.state == PAUSED:
            self.state, self.reason, self._ticked = WAITING, '', None

    def pause(self, reason: str = '') -> None:
        if self.state in (WAITING, RUNNING):
            self.state, self.reason = PAUSED, reason

    def stop(self, reason: str = '') -> None:
        if self.running:
            self.state, self.reason = STOPPED, reason

    def restart(self) -> None:
        """Go back to the first state and wait for Play."""
        self.stop()
        self.state, self.reason, self.active, self.t = IDLE, '', None, 0.0
        self.switches.clear()

    # -- states --

    def _make(self, state: dict[str, Any], program: dict[str, Any]) -> Active:
        speed = program['max_speed'] * state['speed'] / 100
        behavior = BEHAVIORS[state['module']](
            FIXED | state['settings'] | {'speed': speed, 'top': program['max_speed']}
        )
        watches = [make_watch(row, state) for row in state['transitions']]
        parts: list[Any] = [behavior, *watches]
        needs = {s for part in parts for s in part.needs}
        if program['stop_distance'] > 0 and state['module'] not in (STOP, END):
            needs |= {LIDAR, ODOMETRY}  # the stop is earlier the faster the car drives
        return Active(state, behavior, watches, self.t, needs=frozenset(needs))

    def _enter(self, number: str) -> None:
        self.active = self._make(self._states[number], self.program)
        self._entered += 1
        self.active.number = self._entered
        self.active.around.localized, self.active.around.pose = self._location
        self.blocked = False

    # -- sensors --

    def _now(self, clock: float) -> float:
        """Return the program's time at a moment of the owner's clock."""
        return self.t + (clock - self._ticked if self._ticked is not None else 0.0)

    def picture(self, frame: np.ndarray, clock: float) -> None:
        self._heard[CAMERA] = clock
        self._view = (frame.shape[1], frame.shape[0])
        if self.state != RUNNING or self.active is None or CAMERA not in self.active.needs:
            return
        a, now, picture = self.active, self._now(clock), Picture(frame)
        a.behavior.picture(picture, now)
        for w in a.watches:
            w.picture(picture, now - a.start)

    def scan(
        self, scan: behaviors.Scan, ahead: float | None, behind: float | None, clock: float
    ) -> None:
        self._heard[LIDAR] = clock
        if self.active is not None:
            around = self.active.around
            around.ahead, around.behind, around.scanned = ahead, behind, True
        if self.state == RUNNING and self.active is not None:
            fresh = self._odom is not None and clock - self._odom[0] <= STALE_SEC
            self.active.behavior.scan(scan, self._odom[1] if fresh and self._odom else None)

    def objects(self, found: list[dict[str, Any]], clock: float) -> None:
        self._heard[DETECTIONS] = clock
        if self.state != RUNNING or self.active is None:
            return
        a, now = self.active, self._now(clock)
        a.behavior.objects(found, self._view, now)
        for w in a.watches:
            w.objects(found, now - a.start)

    def odometry(self, speed: float, yaw: float, clock: float) -> None:
        """Take the speed (m/s) and the heading (rad, counterclockwise)."""
        self._heard[ODOMETRY] = clock
        last, self._odom = self._odom, (clock, speed, yaw)
        if self.state != RUNNING or self.active is None or last is None:
            return
        gap = clock - last[0]
        if gap <= STALE_SEC:
            self.active.trip.meters += abs(speed) * gap
            self.active.trip.turned -= math.degrees(math.remainder(yaw - last[2], math.tau))

    def location(
        self, localized: bool, pose: tuple[float, float, float] | None, clock: float
    ) -> None:
        """Take the pose on the loaded map; call it only while the car localizes in one."""
        self._heard[LOCATION] = clock
        self._location = localized, pose
        if self.active is not None:
            self.active.around.localized, self.active.around.pose = localized, pose

    # -- the navigator --

    def goal(self, speed_of: Callable[[float], float]) -> Goal | None:
        """Return the running state's waypoints; speed_of turns a throttle into m/s."""
        a = self.active
        if a is None or not isinstance(a.behavior, WaypointFollow) or not self.running:
            return None
        p = a.behavior.p
        go = self.state == RUNNING and not a.behavior.rests and p['speed'] > 0
        return Goal(a.number, tuple(p['points']), speed_of(p['speed']), go)

    def navigation(self, status: Status, moving: float | None) -> None:
        """Take how the goal stands and the speed (m/s) sent for it, None for none."""
        a = self.active
        if a is not None and isinstance(a.behavior, WaypointFollow) and status.number == a.number:
            a.behavior.status, a.behavior.moving = status, moving

    def hands(self, hands: behaviors.Hands, clock: float) -> None:
        """Take what the controller's sticks, triggers and buttons do now."""
        self._hands = clock, hands

    def press(self, button: str) -> None:
        if self.state == RUNNING and self.active is not None:
            for w in self.active.watches:
                w.press(button)

    def silent(self, sensors: Iterable[str], clock: float) -> str:
        """Return the first of the sensors without a recent message, '' for none."""
        for sensor in SENSORS:
            if sensor in sensors and clock - self._heard.get(sensor, -math.inf) > SILENT_SEC.get(
                sensor, STALE_SEC
            ):
                return sensor
        return ''

    # -- actions --

    def changes(self) -> list[tuple[str, dict[str, Any]]]:
        """Return the states entered and left since the last call: ('enter' or 'exit', state)."""
        out, self._changes = self._changes, []
        return out

    def showing(self, do: str) -> dict[str, Any] | None:
        """Return the settings of the running state's display action, None for none."""
        if self.active is None or not self.running or not self.begun:
            return None
        found = (a['settings'] for a in self.active.state.get('actions', []) if a['do'] == do)
        return next(found, None)

    # -- the loop --

    def tick(self, clock: float, armed: bool, problem: str = '') -> tuple[float, float]:
        """
        Advance to `clock` and return (speed, steer) for the car.

        armed: the car takes /drive commands (RB held, or the safety override on).
        problem: what forbids driving, '' for nothing.
        """
        if self.running:
            missing = self.silent(self.active.needs if self.active else (), clock)
            if problem or missing:
                self.stop(problem or f'no_{missing}')
        if self.state == WAITING and armed:
            self.state, self._ticked = RUNNING, clock
            if self.active is not None and not self.begun:
                self.begun = True
                self._changes.append(('enter', self.active.state))
        elif self.state == RUNNING and not armed:
            self.pause('released')
        if self.state != RUNNING or self.active is None or self._ticked is None:
            # The wheels keep their angle in a pause, so the car goes on where it left off.
            return 0.0, (self.command[1] if self.state in (WAITING, PAUSED) else 0.0)
        dt, self._ticked = clock - self._ticked, clock
        self.t += dt
        self.active.trip.seconds += dt
        self._switch()
        # A controller that went silent holds nothing.
        fresh = clock - self._hands[0] <= STALE_SEC
        self.active.behavior.hands(self._hands[1] if fresh else behaviors.Hands())
        self.command = self._drive(dt)
        return self.command

    def _switch(self) -> None:
        a = self.active
        assert a is not None
        since = self.t - a.start
        for row, watch in enumerate(a.watches):
            if watch.true(a.trip, a.around, a.behavior, since):
                goes = a.state['transitions'][row]['to']
                self.switches.append(Switch(self.t, a.state['id'], row, goes))
                self._changes += [('exit', a.state), ('enter', self._states[goes])]
                around = a.around
                self._enter(goes)
                assert self.active is not None
                self.active.around = around
                if self.active.state['module'] == END:
                    self.state = DONE
                return

    def _drive(self, dt: float) -> tuple[float, float]:
        a = self.active
        assert a is not None
        if self.state == DONE:
            return 0.0, 0.0
        if isinstance(a.behavior, WaypointFollow):
            self._wanted = (0.0, 0.0)
            return self._navigate(a, a.behavior, dt)
        speed, steer = a.behavior.drive(self.t, dt, self.blocked)
        if not a.behavior.ready:
            speed, steer = self._wanted
        self._wanted = speed, steer
        moving = self._odom is not None and abs(self._odom[1]) >= STILL_MPS
        a.trip.still = 0.0 if speed == 0 or moving else a.trip.still + dt
        a.around.reverse = speed < 0
        self.blocked = speed != 0 and self._too_close(a, behaviors.stopping_room(speed, self._mps))
        return (0.0 if self.blocked else speed), steer

    @property
    def _mps(self) -> float:
        return self._odom[1] if self._odom is not None else 0.0

    def _too_close(self, a: Active, room: float) -> bool:
        gap = self.program['stop_distance']
        # Without a scan since Play the path counts as blocked.
        return gap > 0 and (not a.around.scanned or a.around.closer(gap + room))

    def _navigate(self, a: Active, behavior: WaypointFollow, dt: float) -> tuple[float, float]:
        """
        Apply the safety stop to the navigator, and return the command to stand.

        Only the measured speed counts here: from a stand the navigator may
        turn or back away from what is in front.
        """
        moving = behavior.moving or 0.0
        a.trip.still = a.trip.still + dt if moving and abs(self._mps) < STILL_MPS else 0.0
        a.around.reverse = moving < 0
        room = behaviors.room_at(self._mps, moving < 0)
        close = moving != 0 and self._too_close(a, room)
        self.blocked = behavior.hold(close, self.t - a.start)
        return 0.0, 0.0
