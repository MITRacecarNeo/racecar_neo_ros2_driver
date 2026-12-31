"""
The recording of a Modules program: a preset's topics, from Play to the end.

It is a `racecar log` recording (mission_recorder.Recorder) that is paused
while the program does not run. The recorder starts unpaused, so that topics
sent once (the map, fixed transforms) are in the bag, and is paused until the
program runs. The pauses are saved in the bag as pauses.json.
"""

from __future__ import annotations

from collections.abc import Callable
import threading
import time
from typing import Any

from mission_recorder import Recorder
import racecar_log
from racecar_neo_ros2_driver import mission_data
from rosbag2_interfaces.srv import Pause, Resume

NODE = 'modules_recorder'
SETTLE_SEC = 0.5  # for topics that are sent once
ANSWER_SEC = 2.0


def presets() -> list[dict[str, str]]:
    """Return the presets of Data Capture: id and name."""
    return [
        {'id': k, 'name': str(g.get('name') or k)}
        for k, g in mission_data.load_config()['groups'].items()
        if g.get('kind') == 'preset'
    ]


class ProgramRecording:
    def __init__(self, node: Any, recorder: Recorder | None = None) -> None:
        self._recorder = recorder or Recorder(owner='modules', node=NODE)
        self._node = node
        self._clients: dict[Any, Any] = {}  # made with the first recording
        self._ending: threading.Thread | None = None
        self._pauses: list[list[float]] = []
        self._paused = False
        self.on = False
        self.problem = ''

    def start(self, preset: str, program: str, give_up: Callable[[], bool]) -> str:
        """Start a recording that waits for the program; return why it cannot."""
        self.wait()
        self.problem = ''
        config = mission_data.load_config()
        if config['groups'].get(preset, {}).get('kind') != 'preset':
            return 'Record Data: the preset is no longer on the car.'
        topics = mission_data.topics(config, [preset])
        name = racecar_log.build_bag_name(program or 'Modules', time.time())
        if not self._recorder.start(name, topics, mission_data.min_free_bytes(config)):
            return f'Record Data: {self._recorder.problem or "the recorder did not start."}'
        self._pauses = []
        self._recorder.wait_ready(topics, give_up)
        end = time.monotonic() + SETTLE_SEC
        while time.monotonic() < end and not give_up():
            time.sleep(0.05)
        self._ask(Pause, wait=True)
        self._mark(True)
        self.on = True
        return ''

    def _ask(self, kind: Any, wait: bool = False) -> None:
        client = self._clients.get(kind)
        if client is None:
            name = f'/{NODE}/{kind.__name__.lower()}'
            client = self._clients[kind] = self._node.create_client(kind, name)
        if wait:
            client.wait_for_service(ANSWER_SEC)
        client.call_async(kind.Request())

    def _mark(self, paused: bool) -> None:
        now = time.time()
        if paused:
            self._pauses.append([now, now])
        elif self._pauses:
            self._pauses[-1][1] = now
        self._paused = paused

    def follow(self, runs: bool) -> None:
        """Record while the program runs, pause otherwise."""
        if self.on and runs == self._paused:
            self._ask(Resume if runs else Pause)
            self._mark(not runs)

    def check(self) -> None:
        """Look whether the recorder still runs; it can stop when the storage is full."""
        if self.on and not self._recorder.running():
            self.on, self.problem = False, 'The recording stopped.'

    def end(self) -> None:
        """Finish the bag, on a thread of its own."""
        if not self.on:
            return
        self.on = False
        if self._paused:
            self._pauses[-1][1] = time.time()
        self._ending = threading.Thread(target=self._finish)
        self._ending.start()

    def _finish(self) -> None:
        folder = self._recorder.folder
        if folder is not None:
            try:
                racecar_log.write_json(folder / racecar_log.PAUSES_FILE, {'pauses': self._pauses})
            except OSError:
                self.problem = 'The pauses of the recording were not saved.'
        self._recorder.stop()

    def wait(self) -> None:
        """Wait until the last bag is finished."""
        if self._ending is not None:
            self._ending.join()
            self._ending = None
