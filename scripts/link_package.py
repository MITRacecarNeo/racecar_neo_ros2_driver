#!/usr/bin/env python3
"""
Data packages kept ready for a simulator to download (/api/v1/recordings/<name>/package).

Packages builds one at a time into cache/link/ under the data root, in a
low-priority child process (this file run as a program), so the Mapper stays
responsive. Beside each .zip, <name>.json holds its hash, its size and a key
made from the files it was built from; a package whose key no longer matches
is built again. The newest KEEP packages stay.

The child prints the share done (0 to 1) while it copies.
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bag_review  # noqa: E402, I100  sibling scripts, after the path insert
import racecar_log  # noqa: E402
import webui  # noqa: E402

KEEP = 3
NO_SPACE = 'Not enough free space on the car'
FAILED = 'Could not build the package'
EXIT_NO_SPACE = 3
EXIT_REFUSED = 4


def cache_dir() -> Path:
    from racecar_neo_ros2_driver.data_root import data_dir

    return data_dir('cache/link')


def package_key(bag: Path) -> str:
    """Return a key of the files a package holds: names, sizes and write times."""
    summary = racecar_log.read_json(bag / bag_review.SUMMARY_FILE) or {}
    name = racecar_log.read_recording(bag).get('map') or summary.get('map')
    digest = hashlib.sha256()
    for path, entry in bag_review.package_entries(bag, name):
        stat = path.stat()
        digest.update(f'{entry}\0{stat.st_size}\0{stat.st_mtime_ns}\n'.encode())
    return digest.hexdigest()


def build(bag: Path, folder: Path) -> int:
    """Write the bag's package and its record into `folder`; return the exit code."""
    target = folder / f'{bag.name}.zip'
    part = folder / f'{bag.name}.part'
    try:
        size = bag_review.package_size(bag)
        if size + racecar_log.min_free_bytes() > shutil.disk_usage(folder).free:
            print(NO_SPACE, flush=True)
            return EXIT_NO_SPACE
        # Read after the summary was made, which adds files to the bag.
        key = package_key(bag)
        done = shown = 0

        def progress(count: int) -> None:
            nonlocal done, shown
            done += count
            percent = min(99, 100 * done // max(size, 1))
            if percent > shown:
                shown = percent
                print(percent / 100, flush=True)

        with open(part, 'wb') as out:
            bag_review.write_package(bag, out, progress=progress)
        record = {
            'key': key,
            'sha256': webui.file_sha256(part),
            'size_bytes': part.stat().st_size,
        }
        os.replace(part, target)
        racecar_log.write_json(folder / f'{bag.name}.json', record)
    except bag_review.PackageError as exc:
        part.unlink(missing_ok=True)
        print(exc, flush=True)
        return EXIT_REFUSED
    except BaseException:
        part.unlink(missing_ok=True)
        raise
    prune(folder)
    return 0


def prune(folder: Path, keep: int = KEEP) -> None:
    """Remove all but the newest packages; one being downloaded stays readable until it ends."""
    zips = sorted(folder.glob('*.zip'), key=lambda p: p.stat().st_mtime, reverse=True)
    for path in zips[keep:]:
        path.unlink(missing_ok=True)
        (folder / f'{path.name.removesuffix(".zip")}.json').unlink(missing_ok=True)


class Packages:
    """The packages on disk, and a queue that builds the ones asked for."""

    def __init__(self, folder: Path | None = None) -> None:
        self._folder = folder
        self._lock = threading.Lock()
        self._queue: list[Path] = []
        self._progress = 0.0
        self._failed: dict[str, tuple[int, str]] = {}

    @property
    def folder(self) -> Path:
        return self._folder or cache_dir()

    def ready(self, bag: Path) -> tuple[Path, dict[str, Any]] | None:
        """Return (file, record) of a package that still matches its recording, or None."""
        with self._lock:
            if bag in self._queue:
                return None
        path = self.folder / f'{bag.name}.zip'
        record = racecar_log.read_json(self.folder / f'{bag.name}.json')
        if record is None or not path.is_file():
            return None
        try:
            return (path, record) if record.get('key') == package_key(bag) else None
        except OSError:
            return None

    def view(self, bag: Path) -> dict[str, Any]:
        out: dict[str, Any] = {'state': 'none', 'progress': None, 'size_bytes': None,
                               'sha256': None}  # fmt: skip
        with self._lock:
            if bag in self._queue:
                first = self._queue[0] == bag
                return {**out, 'state': 'building', 'progress': self._progress if first else 0.0}
        found = self.ready(bag)
        if found is None:
            return out
        return {'state': 'ready', 'progress': 1.0, 'size_bytes': found[1]['size_bytes'],
                'sha256': found[1]['sha256']}  # fmt: skip

    def request(self, bag: Path) -> tuple[int, str] | None:
        """
        Queue a build unless one is queued.

        Returns the last build's (exit code, message) once when it failed, so
        the request after that one tries again.
        """
        with self._lock:
            failed = self._failed.pop(bag.name, None)
            if failed is not None:
                return failed
            if bag not in self._queue:
                self._queue.append(bag)
                if len(self._queue) == 1:
                    self._progress = 0.0
                    threading.Thread(target=self._work, daemon=True).start()
        return None

    def _work(self) -> None:
        while True:
            with self._lock:
                bag = self._queue[0]
                self._progress = 0.0
            code, message = self._build(bag)
            with self._lock:
                self._queue.pop(0)
                if code != 0:
                    self._failed[bag.name] = (code, message)
                if not self._queue:
                    return

    def _build(self, bag: Path) -> tuple[int, str]:
        last = ''
        try:
            proc = subprocess.Popen(
                ['nice', '-n', '10', sys.executable, str(Path(__file__).resolve()), str(bag),
                 str(self.folder)],
                stdout=subprocess.PIPE, stdin=subprocess.DEVNULL, text=True,
            )  # fmt: skip
        except OSError as exc:
            return 1, str(exc)
        assert proc.stdout is not None
        for line in proc.stdout:
            last = line.strip()
            try:
                share = float(last)
            except ValueError:
                continue
            with self._lock:
                self._progress = share
        code = proc.wait()
        return code, last if code in (EXIT_NO_SPACE, EXIT_REFUSED) else FAILED


def main(argv: list[str]) -> int:
    bag, folder = (Path(a) for a in argv[1:3])
    return build(bag, folder)


if __name__ == '__main__':
    sys.exit(main(sys.argv))
