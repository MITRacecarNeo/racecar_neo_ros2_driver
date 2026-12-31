"""
Pictures and recordings for a Python program on the student library.

library/racecar_modules.py calls it for capture_image() and record(), so both
do the same as in the Modules app. A recording runs while RB is held (or the
safety override is on) and the program calls alive(); it is paused otherwise
and ends with the program.
"""

from __future__ import annotations

import atexit
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any

import numpy as np

from racecar_neo_ros2_driver import captures, frames, picture_sets
from racecar_neo_ros2_driver.paths import config_dir

SILENT_SEC = 0.5  # without a call for this long the program does not run
CHECK_SEC = 0.05


def _recording(node: Any) -> Any:
    """Return the app's recording; its file is with the scripts, not in the package."""
    places = (config_dir().parent, Path(__file__).resolve().parents[1])
    found = (p / 'scripts' for p in places if (p / 'scripts' / 'module_recording.py').is_file())
    folder = str(next(found, ''))
    if folder and folder not in sys.path:
        sys.path.append(folder)
    from module_recording import ProgramRecording

    return ProgramRecording(node)


class ProgramActions:
    def __init__(self, program: str) -> None:
        self.program = program
        self.captures = captures.Captures()
        self.captures.start(program)
        self._mount = frames.laser_mount()
        self._recording: Any = None
        self._armed = False
        self._alive_at = -SILENT_SEC
        self._lock = threading.Lock()
        atexit.register(self.close)

    @property
    def problem(self) -> str:
        return (self._recording.problem if self._recording else '') or self.captures.problem

    def alive(self) -> None:
        self._alive_at = time.monotonic()

    def capture(self, picture: str, data: Any, dataset: str | None = None) -> None:
        """
        Save a picture on another thread.

        data is a BGR picture, a depth picture in cm, or lidar samples in cm,
        clockwise from the nose; None when the sensor has sent nothing.
        """
        if data is None or not len(data):
            self.captures.fail(f'No {picture} data.')
            return
        self.captures.dataset = picture_sets.program_set(dataset or self.program)
        data = np.array(data)
        encode = {
            'color': lambda: captures.color_jpeg(data),
            'depth': lambda: captures.depth_picture_jpeg(data / 100),
            'lidar': lambda: captures.lidar_jpeg(self._scan(data), (*self._mount[:2], 0.0)),
        }
        self.captures.add(encode[picture])

    @staticmethod
    def _scan(samples: np.ndarray) -> Any:
        return SimpleNamespace(
            ranges=samples / 100,
            angle_min=0.0,
            angle_increment=-2 * np.pi / len(samples),
            range_min=0.0,
            range_max=np.inf,
        )

    # -- the recording --

    def record(self, preset: str) -> str:
        """Start the recording, paused; return why it cannot. A running one ends first."""
        with self._lock:
            if self._recording is None:
                self._connect()
            self._recording.end()
            return str(self._recording.start(preset, self.program, lambda: False))

    def _connect(self) -> None:
        import rclpy
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from std_msgs.msg import String

        from racecar_neo_ros2_driver.qos import LATCHED

        node = rclpy.create_node('program_recording')
        node.create_subscription(String, '/mux/state', self._mux, LATCHED)
        node.create_timer(CHECK_SEC, self._follow)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def spin() -> None:
            try:
                executor.spin()
            except ExternalShutdownException:  # the end of the program
                return

        self._recording = _recording(node)  # before the timer's first call
        threading.Thread(target=spin, daemon=True).start()

    def _mux(self, msg: Any) -> None:
        self._armed = json.loads(msg.data).get('source') == 'autonomy'

    def _follow(self) -> None:
        self._recording.check()
        self._recording.follow(self._armed and time.monotonic() - self._alive_at < SILENT_SEC)

    def stop_recording(self) -> None:
        """Finish the bag on another thread; nothing without one."""
        if self._recording is not None:
            self._recording.end()

    def close(self) -> None:
        self.stop_recording()
        if self._recording is not None:
            self._recording.wait()
        self.captures.finish()


def name_of(path: str) -> str:
    """Return a program's name from the file it runs from, '' in a notebook."""
    stem = Path(path).stem
    return '' if stem in ('ipykernel_launcher', '__main__', '-c', '-') else stem
