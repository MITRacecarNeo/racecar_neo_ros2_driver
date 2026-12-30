"""
Runs a queue of drive steps on a clock, apart from ROS.

    idle -> waiting (until /drive is let through) -> running -> done
    running -> paused by Pause or a released RB; Play goes on with the same step
    any -> stopped by Stop or a problem; Play starts from the first step

Each step gets its exact time: what a tick runs over is taken from the next
step, so a gap between the ideal and the driven path comes from the car.
"""

from __future__ import annotations

from racecar_neo_ros2_driver.step_program import Step

IDLE, WAITING, RUNNING, PAUSED, STOPPED, DONE = (
    'idle',
    'waiting',
    'running',
    'paused',
    'stopped',
    'done',
)


class StepRunner:
    def __init__(self) -> None:
        self.steps: list[Step] = []
        self.state = IDLE
        self.reason = ''  # why it paused or stopped, when nobody asked for it
        self.index = 0
        self.left = 0.0
        self._at: float | None = None

    @property
    def active(self) -> bool:
        return self.state in (WAITING, RUNNING, PAUSED)

    @property
    def step(self) -> Step | None:
        """Return the step being run, also while waiting or paused."""
        return self.steps[self.index] if self.index < len(self.steps) else None

    def play(self, steps: list[Step]) -> None:
        """Start from the first step."""
        self.steps, self.index = list(steps), 0
        self.left = steps[0].time
        self.state, self.reason, self._at = WAITING, '', None

    def resume(self) -> None:
        if self.state == PAUSED:
            self.state, self.reason, self._at = WAITING, '', None

    def pause(self, reason: str = '') -> None:
        if self.state in (WAITING, RUNNING):
            self.state, self.reason = PAUSED, reason

    def stop(self, reason: str = '') -> None:
        if self.active:
            self.state, self.reason = STOPPED, reason

    def reset(self) -> None:
        """Fill the queue again."""
        self.state, self.reason, self.index = IDLE, '', 0
        self.left = self.steps[0].time if self.steps else 0.0

    def tick(self, now: float, armed: bool, problem: str = '') -> tuple[float, float]:
        """
        Advance to `now` and return (speed, angle) for the car.

        armed: the car takes /drive commands (RB held, or the safety override on).
        problem: what forbids driving, '' for nothing.
        """
        if self.active and problem:
            self.stop(problem)
        elif self.state == WAITING and armed:
            self.state, self._at = RUNNING, now
        elif self.state == RUNNING and not armed:
            self.pause('released')
        elif self.state == RUNNING and self._at is not None:
            self.left -= now - self._at
            self._at = now
            while self.left <= 1e-9:
                self.index += 1
                if self.step is None:
                    self.state, self.left = DONE, 0.0
                    break
                self.left += self.step.time
        step = self.step
        if step is None or self.state in (IDLE, STOPPED, DONE):
            return 0.0, 0.0
        # The wheels keep their angle while the car waits, so it goes on where it left off.
        return (step.speed if self.state == RUNNING else 0.0), step.angle
