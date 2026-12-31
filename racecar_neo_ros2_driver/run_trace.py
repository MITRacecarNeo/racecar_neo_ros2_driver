"""The path a car drove in one run, from its odometry, for the map of a page."""

from __future__ import annotations

import math
from typing import Any

TRACE_STEP_M = 0.015
MAX_POINTS = 1500  # a longer path keeps every other point
STILL_MPS = 0.02
STILL_SEC = 0.3  # standing this long ends a run's trace
SETTLE_SEC = 3.0  # and this long after the last command in any case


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
        self._step = TRACE_STEP_M

    def begin(self, pose: tuple[float, float, float]) -> None:
        """Start the path at a pose other than the frame's origin."""
        self.pose = [round(v, 4) for v in pose]
        self.points = [[round(v, 3) for v in pose[:2]]]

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
        if math.hypot(self.pose[0] - last[0], self.pose[1] - last[1]) >= self._step:
            self.points.append([round(v, 3) for v in self.pose[:2]])
            if len(self.points) > MAX_POINTS:
                self.points, self._step = self.points[::2], self._step * 2

    def shown(self) -> dict[str, Any]:
        return {
            'number': self.number,
            'points': [*self.points, [round(v, 3) for v in self.pose[:2]]],
            'ends': self.ends,
            'gap': None if self.gap is None else [round(self.gap[0], 3), round(self.gap[1], 1)],
        }
