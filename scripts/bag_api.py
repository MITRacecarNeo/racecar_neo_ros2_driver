"""
`racecar log` calls for Data Capture and Data Review, and Data Review's recordings list.

Every change to a recording runs `racecar log` (racecar_log.py), so the pages
do nothing the CLI cannot.
"""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import racecar_log  # noqa: E402  sibling script, after the path insert

LOG = [sys.executable, str(HERE / 'racecar_log.py')]
BAGS_CACHE_SEC = 5.0
TEXT_MAX = 500


def run_log(*args: str, timeout: float) -> tuple[int, str]:
    """Run `racecar log ARGS`; return its exit code and output."""
    try:
        done = subprocess.run(
            [*LOG, *args], capture_output=True, text=True, timeout=timeout,
            stdin=subprocess.DEVNULL,
        )  # fmt: skip
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 1, str(exc)
    return done.returncode, (done.stdout or '') + (done.stderr or '')


def clean(text: Any, limit: int = TEXT_MAX) -> str:
    return ' '.join(str(text or '').split())[:limit]


def bag_root() -> Path:
    return racecar_log.resolve_log_root(racecar_log.load_config().get('DIR'))


def find_bag(name: Any) -> Path | None:
    """Return the bag folder `name` under the bag root, None for anything else."""
    return racecar_log.bag_named(str(name or ''), bag_root())


class Bags:
    """The recordings list and free space, cached a few seconds (sizes walk every folder)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._at = -1e9
        self._view: dict[str, Any] = {}
        self._rows: dict[str, tuple[float, dict[str, Any]]] = {}

    def view(self, fresh: bool = False) -> dict[str, Any]:
        with self._lock:
            if fresh or time.monotonic() - self._at > BAGS_CACHE_SEC:
                root = bag_root()
                current = racecar_log.current_bag()
                rows = [self._row(b, current) for b in racecar_log.list_bags(root)]
                self._view = {'bags': rows, 'space': self._space(root, rows)}
                self._at = time.monotonic()
            return self._view

    def _row(self, bag: Path, current: str | None) -> dict[str, Any]:
        """Return a bag's row, read again only when its folder changed (a file added or saved)."""
        stamp = bag.stat().st_mtime
        hit = self._rows.get(str(bag))
        if hit is None or hit[0] != stamp or str(bag) == current:
            hit = (stamp, racecar_log.bag_row(bag, current))
            self._rows[str(bag)] = hit
        return {**hit[1], 'recording': str(bag) == current}

    @staticmethod
    def _space(root: Path, rows: list[dict[str, Any]]) -> dict[str, Any]:
        try:
            usage = shutil.disk_usage(root)
        except OSError:
            return {'free_bytes': None, 'low': False, 'largest': []}
        used = (usage.total - usage.free) / usage.total if usage.total else 0.0
        big = sorted(rows, key=lambda r: r['size_bytes'], reverse=True)[: racecar_log.LARGEST]
        return {
            'free_bytes': usage.free,
            'total_bytes': usage.total,
            'used': used,
            'low': used >= racecar_log.WARN_USED or usage.free < racecar_log.WARN_FREE_BYTES,
            'largest': [{'name': r['name'], 'size_bytes': r['size_bytes']} for r in big],
        }
