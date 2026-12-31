"""
Waypoints for a program that holds the car itself (Modules), through the navigator.

    drive = NavDrive(link, lease, 'modules', 'Modules')
    drive.want(Goal(1, points, 0.6))    # at every tick; None: no waypoints
    drive.driving                       # the navigator drives: stay off /drive
    drive.status                        # Status: how far it is

want() says what should happen and returns at once. step(), called from a
thread of its own (start()), sends the navigator (nav_runner.py) the commands
that lead there, as each one waits for an answer. A goal with go=False is
paused: the car stands and keeps its place in the list.

The navigator drives under this program's lease, whose record says so (`nav`).
The mark goes the moment the goal does, and with it the car stops.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
import os
import threading
import time
from typing import Any

from . import missions
from .drive_lease import DriveLease
from .nav_runner import NO_MAP, PROGRAM_GONE

STEP_SEC = 0.05
ALIVE_SEC = 0.2  # the navigator stops 0.5 s after the last one
RETRY_SEC = 0.5  # after a refused start
GOING = ('running', 'dwelling')
UNDERWAY = (*GOING, 'relocalizing', 'paused')
DRIVING, LOST, PAUSED, STARTING = 'driving', 'lost', 'paused', 'starting'
ARRIVED, FAILED, IDLE = 'arrived', 'failed', 'idle'
STARTS = 'Navigation is starting.'


@dataclass(frozen=True)
class Goal:
    """Waypoints to drive through; another `number` is another drive."""

    number: int
    points: tuple[dict[str, Any], ...]
    mps: float
    go: bool = True

    def mission(self, first: int) -> dict[str, Any]:
        """Return the mission from a waypoint on."""
        speed = min(max(self.mps, missions.SPEED_MPS[0]), missions.SPEED_MPS[1])
        return missions.parse(
            {
                'waypoints': [
                    {
                        'x': p['x'],
                        'y': p['y'],
                        'heading_deg': p['heading'],
                        'radius_m': p['radius'],
                        'speed_mps': speed,
                    }
                    for p in self.points[first:]
                ]
            }
        )


@dataclass(frozen=True)
class Status:
    number: int = 0  # of the goal it is about
    state: str = IDLE
    index: int = 0  # the waypoint driven to
    message: str = ''  # why the navigator does not start


class NavDrive:
    def __init__(
        self,
        link: Any,
        lease: DriveLease,
        owner: str,
        name: str,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._link = link
        self._lease = lease
        self._owner = owner
        self._name = name
        self._clock = clock
        self._lock = threading.Lock()
        self._goal: Goal | None = None
        self._status = Status()
        self._sent = 0  # number of the goal the navigator has
        self._first = 0  # the waypoint its mission starts at
        self._retry_at = self._beat_at = -1e9
        self._closed = threading.Event()

    # -- the owner's loop --

    def want(self, goal: Goal | None) -> None:
        with self._lock:
            if goal is None:
                self._status = Status()
            elif goal.number != self._status.number:
                self._status = Status(goal.number, STARTING)
            self._goal = goal
        self._lease.nav = self.driving

    @property
    def status(self) -> Status:
        return self._status

    @property
    def driving(self) -> bool:
        goal = self._goal
        return goal is not None and goal.go and self._status.state == DRIVING

    # -- the thread --

    def start(self) -> None:
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while not self._closed.wait(STEP_SEC):
            self.step()

    def close(self) -> None:
        self.want(None)
        self._closed.set()
        if self._sent and self._mine(self._link.view()):
            self._link.notify('stop')

    def _mine(self, view: dict[str, Any]) -> bool:
        return view['owner'] == self._owner and view['state'] in UNDERWAY

    def _set(self, goal: Goal, state: str, index: int, message: str = '') -> None:
        """Note how a goal stands, unless another one is wanted by now."""
        with self._lock:
            if self._goal is not None and self._goal.number == goal.number:
                self._status = replace(self._status, state=state, index=index, message=message)

    def step(self) -> None:
        """Send at most one command, and read how the goal stands."""
        goal, view = self._goal, self._link.view()
        mine = self._mine(view)
        if self._sent and (goal is None or goal.number != self._sent):
            if mine and not self._link.command('stop')[0]:
                return
            self._sent = 0
            return
        if goal is None:
            return
        if not self._sent:
            if goal.go and self._status.state == STARTING:
                self._begin(goal, self._status.index)
            return
        now = self._clock()
        if mine and now - self._beat_at >= ALIVE_SEC:
            self._beat_at = now
            self._link.notify('alive', owner=self._owner)
        if mine and view['state'] == 'paused' and view['reason'] in ('failed', 'stalled'):
            return  # the navigator ends it at its next tick
        self._read(goal, view, mine)
        if mine and goal.go == (view['state'] == 'paused'):
            self._link.command('resume' if goal.go else 'pause')

    def _begin(self, goal: Goal, first: int) -> None:
        now = self._clock()
        if now < self._retry_at:
            return
        ok, message = self._link.command(
            'start', owner=self._owner, name=self._name, pid=os.getpid(), heartbeat=True,
            mission=goal.mission(first),
        )  # fmt: skip
        if ok:
            self._sent, self._first, self._beat_at = goal.number, first, now
            self._read(goal, self._link.view(), True)
        else:
            self._retry_at = now + RETRY_SEC
            # A map is loaded, or the program would not run: Nav2 is not up yet.
            self._set(goal, STARTING, first, STARTS if message == NO_MAP else message)

    def _read(self, goal: Goal, view: dict[str, Any], mine: bool) -> None:
        index = self._first + int(view['index'])
        if mine:
            state = {'relocalizing': LOST, 'paused': PAUSED}.get(view['state'], DRIVING)
            self._set(goal, state, index)
        elif view['owner'] == self._owner and view['state'] == 'arrived':
            self._set(goal, ARRIVED, index)
        elif self._status.state in (ARRIVED, FAILED):
            return
        elif not self._link.alive or view['message'] in (PROGRAM_GONE, NO_MAP):
            # The navigator restarted, missed this program for a moment or lost the map: go on
            # from here once it can.
            self._sent = 0
            self._set(goal, STARTING, self._status.index)
        else:
            self._set(goal, FAILED, index)
