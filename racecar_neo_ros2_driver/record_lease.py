"""
Who may record: one bag recorder at a time.

The drive lease (drive_lease.py) with its own record file. `racecar log`
(from the CLI, Data Capture, the Planner, a Modules program, a mapping run or a simulator) and
the calibration runs take it before `ros2 bag record` starts and keep it while
it runs. A second recorder is refused with the holder's name.

The lease owner is `<kind>:<bag name>`, unique per recording, so two
recordings of the same kind do not count as one holder.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import threading
import time

from .drive_lease import _read, DriveLease, folder, Holder, REFRESH_SEC

RECORD = 'record_lease.json'

# Kinds of recorder and the name a refusal and the banner show.
KINDS = {
    'cli': 'Command line',
    'capture': 'Data Capture',
    'planner': 'Planner',
    'mapper': 'Mapper',
    'modules': 'Modules',
    'simlink': 'Sim Link',
    'calibration': 'Calibration',
}


def owner_of(kind: str, bag: str) -> str:
    return f'{kind}:{bag}'


def kind_of(owner: str) -> str:
    return owner.split(':', 1)[0]


def lease(
    kind: str,
    bag: str,
    where: Path | None = None,
    clock: Callable[[], float] = time.monotonic,
) -> DriveLease:
    """Return the record lease for one recording of `kind`."""
    return DriveLease(owner_of(kind, bag), KINDS.get(kind, kind), where, clock, RECORD)


def holder(where: Path | None = None, now: float | None = None) -> Holder | None:
    """Return who records now, or None."""
    found = _read(where or folder(), RECORD)
    now = time.monotonic() if now is None else now
    return found if found is not None and found.fresh(now) else None


def refused(found: Holder | None) -> str:
    """Return the message for a recorder the lease turned away."""
    return f'Recording by {found.name}.' if found is not None else 'Something else is recording.'


class Heartbeat:
    """
    Keeps a lease from a background thread while a recording runs.

    `lost` turns True when another holder took it, which needs this
    process stopped for over a second.
    """

    def __init__(self, held: DriveLease, period: float = REFRESH_SEC) -> None:
        self.lease = held
        self.lost = False
        self._period = period
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> Heartbeat:
        self._thread.start()
        return self

    def _run(self) -> None:
        while not self._stop.wait(self._period):
            if not self.lease.hold():
                self.lost = True

    def stop(self) -> None:
        """Stop the thread and give the lease back."""
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self.lease.release()
