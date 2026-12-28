#!/usr/bin/env python3
"""
Runs one `racecar log` recording: `ros2 bag record`, the record lease, the stops.

Started by `racecar log start` in its own session with the recording's spec
as JSON. It takes the record lease, starts the recorder in its session, and
writes the state once the recorder runs. Every second it writes the status
record (racecar_log.status_record) and checks the stops: free space under
the floor, the size or time limit, a recorder that exited, the end of the
mapping run it records. A stop sends the
recorder SIGINT, so rosbag2 finalizes the bag. `racecar log stop` signals
the whole session; both processes get SIGINT.

At the end it writes why the recording ended into the bag's recording.json
and the profile's log.last, clears the state and gives the lease back.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any

import racecar_log

TICK_SEC = 0.2
STATUS_SEC = 1.0
FINALIZE_SEC = 15.0
KILL_SEC = 5.0
# A mapping run that stops and starts again within this keeps its recording.
MAPPING_GRACE_SEC = 15.0


class MappingWatch:
    """Tells when a mapping session has ended: another one began, or the unit stays stopped."""

    def __init__(self, session: str) -> None:
        import map_control

        self._mc = map_control
        self._session = session
        self._stopped_at: float | None = None

    def ended(self, now: float) -> bool:
        if self._mc.read_mode_file().get('AUTONOMY_SESSION') != self._session:
            return True
        if self._mc.unit_running():
            self._stopped_at = None
            return False
        if self._stopped_at is None:
            self._stopped_at = now
        return now - self._stopped_at >= MAPPING_GRACE_SEC


class Supervisor:
    def __init__(self, spec: dict[str, Any]) -> None:
        from racecar_neo_ros2_driver import record_lease

        self.spec = spec
        self.bag = Path(spec['bag'])
        self.lease = record_lease.lease(spec.get('owner', 'cli'), spec['name'])
        self.reason: str | None = None
        self.signaled = False
        self.proc: subprocess.Popen[bytes] | None = None
        self.started = time.time()
        self._wrote_meta = False
        self.rates = racecar_log.TopicRates()
        session = spec.get('mapping_session')
        self.mapping = MappingWatch(session) if session else None

    def on_signal(self, _signum: int, _frame: Any) -> None:
        self.signaled = True
        self.reason = self.reason or 'stopped'

    def run(self) -> int:
        if not self.lease.take():
            print('record lease refused', flush=True)
            return 3
        signal.signal(signal.SIGINT, self.on_signal)
        signal.signal(signal.SIGTERM, self.on_signal)
        self.proc = subprocess.Popen(self.spec['argv'])
        self.started = time.time()
        racecar_log.write_state(
            {
                'pid': os.getpid(),
                'recorder_pid': self.proc.pid,
                'bag': str(self.bag),
                'name': self.spec['name'],
                'owner': self.spec.get('owner', 'cli'),
                'groups': self.spec.get('groups', []),
                'topics': self.spec.get('topics', []),
                'exclude': self.spec.get('exclude', []),
                'storage': self.spec.get('storage', racecar_log.DEFAULT_STORAGE),
                'compression': self.spec.get('compression', 'none'),
                'limits': self.spec.get('limits', {}),
                'notes': self.spec.get('notes', ''),
                'surface': self.spec.get('surface', ''),
                'map': self.spec.get('map', ''),
                'mapping_session': self.spec.get('mapping_session', ''),
                'started': self.started,
                'stdout': self.spec['stdout'],
            }
        )
        try:
            self._loop()
        finally:
            self._finish()
        return 0

    def _loop(self) -> None:
        assert self.proc is not None
        next_status = 0.0
        while self.reason is None:
            self.lease.hold()
            if self.proc.poll() is not None:
                self.reason = 'recorder'
                break
            now = time.monotonic()
            if now >= next_status:
                next_status = now + STATUS_SEC
                self._tick()
            time.sleep(TICK_SEC)

    def _tick(self) -> None:
        state = racecar_log.read_state()
        if state is None:
            return
        if not self._wrote_meta:
            self._wrote_meta = racecar_log.update_recording(self.bag, **self._meta(state))
        record = racecar_log.status_record(state, float(self.spec.get('min_free', 0.0)))
        record['topic_counts'] = self.rates.rows(self.bag, self.spec.get('topics') or [])
        try:
            racecar_log.write_json(racecar_log.status_file(), record)
        except OSError:
            pass
        # A signal may have set the reason since the loop looked.
        self.reason = self.reason or stop_reason(record, self.spec)
        if self.reason is None and self.mapping and self.mapping.ended(time.monotonic()):
            self.reason = 'map'

    def _meta(self, state: dict[str, Any]) -> dict[str, Any]:
        keys = ('owner', 'groups', 'topics', 'exclude', 'storage', 'compression', 'limits')
        meta = {k: state.get(k) for k in keys}
        meta.update(name=self.spec['name'], started=self.started)
        meta.update({k: state.get(k, '') for k in ('notes', 'surface')})
        meta.update({k: state[k] for k in ('map', 'mapping_session') if state.get(k)})
        return meta

    def _finish(self) -> None:
        proc = self.proc
        if proc is not None and proc.poll() is None:
            if not self.signaled:  # a signal to the session already reached the recorder
                proc.send_signal(signal.SIGINT)
            for sig, wait in ((None, FINALIZE_SEC), (signal.SIGTERM, KILL_SEC)):
                if sig is not None:
                    proc.send_signal(sig)
                try:
                    proc.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
            if proc.poll() is None:
                proc.kill()
        state = racecar_log.read_state() or {}
        ended = time.time()
        meta = self._meta(state) if state else {}
        racecar_log.update_recording(self.bag, **meta, ended=ended, ended_reason=self.reason)
        try:
            racecar_log.write_json(
                racecar_log.last_file(),
                {'name': self.spec['name'], 'bag': str(self.bag), 'ended': ended,
                 'reason': self.reason},
            )  # fmt: skip
        except OSError:
            pass
        racecar_log.clear_state()
        racecar_log.status_file().unlink(missing_ok=True)
        self.lease.release()


def stop_reason(record: dict[str, Any], spec: dict[str, Any]) -> str | None:
    """Return why the recording must stop now, or None."""
    limits = spec.get('limits') or {}
    if record['free_bytes'] < float(spec.get('min_free', 0.0)):
        return 'storage'
    if limits.get('stop_bytes') and record['size_bytes'] >= limits['stop_bytes']:
        return 'size'
    if limits.get('stop_sec') and record['elapsed_sec'] >= limits['stop_sec']:
        return 'time'
    return None


def main(argv: list[str]) -> int:
    spec = json.loads(argv[1])
    return Supervisor(spec).run()


if __name__ == '__main__':
    sys.exit(main(sys.argv))
