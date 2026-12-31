"""
Camera Label's datasets on disk, for every program that adds pictures to them.

The folder is datasets/camlabel in the data root. It is itself the Unsorted
dataset, named ''; each other dataset is a folder in it. A new picture is
unlabeled/u<number>.jpg, and a number is used once over all datasets.

Hold a SetLock for every read and change: Camera Label and a Modules program
work in the same folder at the same time.
"""

from __future__ import annotations

from collections.abc import Callable
import fcntl
import os
from pathlib import Path
import re
import threading
import time
from typing import Any

from racecar_neo_ros2_driver import data_root

UNLABELED, IMAGES, LABELS = 'unlabeled', 'images', 'labels'
PARTS = (UNLABELED, IMAGES, LABELS)
UNSORTED = ''
RESERVED = (*PARTS, 'unsorted')
MAX_NAME = 40
VALID_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,39}')
PICTURE_ID = re.compile(r'(u|img)(\d+)')


def root() -> Path:
    return data_root.current()[0] / 'datasets' / 'camlabel'


class SetLock:
    """A lock on the datasets between threads and between programs."""

    def __init__(self, where: Callable[[], Path]) -> None:
        self._where = where
        self._thread = threading.Lock()
        self._folder = -1

    def __enter__(self) -> SetLock:
        self._thread.acquire()
        try:
            where = self._where()
            where.mkdir(parents=True, exist_ok=True)
            self._folder = os.open(where, os.O_RDONLY)
            fcntl.flock(self._folder, fcntl.LOCK_EX)
        except BaseException:
            self._close()
            raise
        return self

    def __exit__(self, *_: Any) -> None:
        self._close()

    def _close(self) -> None:
        if self._folder >= 0:
            os.close(self._folder)  # gives the lock back
            self._folder = -1
        self._thread.release()


# -- callers hold a SetLock --


def names(where: Path) -> list[str]:
    """Return the datasets' names, Unsorted ('') first."""
    found = [
        d.name
        for d in where.iterdir()
        if d.is_dir() and VALID_NAME.fullmatch(d.name) and d.name.lower() not in RESERVED
    ]
    return [UNSORTED, *sorted(found, key=str.lower)]


def make(path: Path) -> None:
    for part in PARTS:
        (path / part).mkdir(parents=True, exist_ok=True)


def numbers(where: Path, stem: str) -> list[int]:
    found = (PICTURE_ID.fullmatch(f.stem) for f in where.glob(f'{stem}*.jpg'))
    return sorted(int(m[2]) for m in found if m)


def next_unlabeled(where: Path) -> int:
    """
    Return the next unlabeled number, counted over all datasets and never reused.

    An unlabeled picture keeps its name when it moves to another dataset.
    """
    f = where / 'ucounter'
    n = int(f.read_text()) if f.exists() else 0
    used = [i for name in names(where) for i in numbers(where / name / UNLABELED, 'u')[-1:]]
    n = max([n, *used]) + 1
    f.write_text(str(n))
    return n


def add(where: Path, path: Path, data: bytes) -> str:
    """Save a JPEG as an unlabeled picture of the dataset in `path`; return its id."""
    make(path)
    pid = f'u{next_unlabeled(where)}'
    f = path / UNLABELED / f'{pid}.jpg'
    f.write_bytes(data)
    # The file system's own clock moves in steps of milliseconds: two pictures could tie.
    now = time.time_ns()
    os.utime(f, ns=(now, now))
    return pid


# -- a program's dataset --


def program_set(program: str, unnamed: str = 'Modules') -> str:
    """Return the name of the dataset that a program's pictures go to."""
    name = re.sub(r'[^A-Za-z0-9 _-]+', ' ', program)
    name = ' '.join(name.split()).lstrip(' _-')[:MAX_NAME].strip()
    if not name:
        return unnamed
    return f'{name} pictures' if name.lower() in RESERVED else name


def folder_of(where: Path, name: str) -> Path:
    """Return a dataset's folder, also when only its capitals differ. It may not exist yet."""
    same = (n for n in names(where) if n.lower() == name.lower())
    return where / next(same, name)
