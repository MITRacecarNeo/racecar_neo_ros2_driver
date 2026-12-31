#!/usr/bin/env python3
"""
Sim Link on port 8093 (/simlink/): connect a simulator to the car.

One switch, off when the app starts. On runs rosbridge and rosapi as child
processes with config/simlink.yaml, which lets a client read the listed topics
and change nothing, and publishes /racecar/info. While it is on the Mapper
also answers a simulator's requests for maps and recordings (link_api.py),
and link_log.py records how the connection does.
Off stops both and closes port 9090. The children belong to
racecar-simlink.service, so closing the app, Clear apps or a reboot turns the
link off.

The file takes no per-car override: the lists in it are what keeps a client
on the network from driving the car.

Run by scripts/racecar-simlink.service. The page is scripts/simlink.html.
"""

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import Any
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import link_log  # noqa: E402, I100  after the path insert
from racecar_neo_ros2_driver import apps, simlink  # noqa: E402
from racecar_neo_ros2_driver.paths import config_dir  # noqa: E402
from racecar_neo_ros2_driver.pit_info import parse_info  # noqa: E402
import webui  # noqa: E402

PAGE = HERE / 'simlink.html'
PROGRAMS = (('rosbridge_server', 'rosbridge_websocket'), ('rosapi', 'rosapi_node'))
START_TIMEOUT_SEC = 30.0
STOP_TIMEOUT_SEC = 4.0
CHECK_SEC = 1.0
INFO_SEC = 2.0
# A child that exits is started again, up to this many times in a row.
MAX_RESTARTS = 5
STEADY_SEC = 60.0

MESSAGES = {
    'missing': 'Rosbridge is not installed',
    'port': 'Port 9090 is in use',
    'start': 'Could not start Sim Link',
    'stopped': 'Sim Link stopped',
}


def commands(params: Path) -> list[list[str]]:
    """Return the bridge's command lines; LookupError when a package is missing."""
    from ament_index_python.packages import get_package_prefix

    out = []
    for package, program in PROGRAMS:
        exe = Path(get_package_prefix(package)) / 'lib' / package / program
        out.append([str(exe), '--ros-args', '--params-file', str(params)])
    return out


class Bridge:
    """The bridge's child processes, started and stopped together."""

    def __init__(
        self,
        argvs: Callable[[], list[list[str]]],
        listening: Callable[[], bool] = simlink.link_on,
        popen: Callable[..., Any] = subprocess.Popen,
    ) -> None:
        self._argvs = argvs
        self._listening = listening
        self._popen = popen
        self._lock = threading.Lock()  # one start or stop at a time
        self._procs: list[tuple[list[str], Any]] = []
        self._restarts = 0
        self._restarted_at = 0.0
        self.wanted = False
        self.message = ''

    @property
    def on(self) -> bool:
        return self.wanted and self._listening()

    @property
    def pid(self) -> int | None:
        """Rosbridge's process id while the link is on."""
        procs = self._procs
        return procs[0][1].pid if self.wanted and procs else None

    def start(self) -> None:
        """Start the children and return once the port is open; message says why not."""
        with self._lock:
            if self.wanted:
                return
            self.message = ''
            if self._listening():
                self.message = MESSAGES['port']
                return
            try:
                self._procs = [(argv, self._popen(argv)) for argv in self._argvs()]
            except LookupError:
                self.message = MESSAGES['missing']
                return
            except OSError:
                self._end()
                self.message = MESSAGES['start']
                return
            self.wanted, self._restarts = True, 0
            deadline = time.monotonic() + START_TIMEOUT_SEC
            while not self._listening():
                if time.monotonic() > deadline or self._procs[0][1].poll() is not None:
                    self._end()
                    self.message = MESSAGES['start']
                    return
                time.sleep(0.1)

    def stop(self) -> None:
        with self._lock:
            self.message = ''
            self._end()

    def _end(self) -> None:
        self.wanted = False
        for _, proc in self._procs:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        deadline = time.monotonic() + STOP_TIMEOUT_SEC
        for _, proc in self._procs:
            try:
                proc.wait(max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        self._procs = []

    def check(self, now: float) -> None:
        """Start a child that exited again; turn the link off when it keeps exiting."""
        if not self._lock.acquire(blocking=False):
            return
        try:
            if not self.wanted:
                return
            for i, (argv, proc) in enumerate(self._procs):
                if proc.poll() is None:
                    continue
                if now - self._restarted_at > STEADY_SEC:
                    self._restarts = 0
                self._restarts += 1
                self._restarted_at = now
                print(f'simlink: {argv[0]} exited with {proc.returncode}', flush=True)
                if self._restarts > MAX_RESTARTS:
                    self._end()
                    self.message = MESSAGES['stopped']
                    return
                self._procs[i] = (argv, self._popen(argv))
        finally:
            self._lock.release()


class Link:
    """The ROS side: /racecar/info while the link is on, and what the page shows."""

    def __init__(self, bridge: Bridge) -> None:
        import rclpy

        self._rclpy = rclpy
        self.bridge = bridge
        self.node = rclpy.create_node('simlink_app')
        self._lock = threading.Lock()
        self._handles: list[Any] = []
        self._scan_sub: Any = None
        self._pub: Any = None
        self._sent = ''
        self._info_at = 0.0
        self.firmware: dict[str, str] = {}
        self.scan: Any = None
        self.clients = 0
        self.log = link_log.LinkLog()
        threading.Thread(target=self._watch, daemon=True).start()

    def switch(self, on: bool) -> None:
        if on:
            self.bridge.start()
        else:
            self.bridge.stop()
        self.sync(time.monotonic())

    def _watch(self) -> None:
        while True:
            time.sleep(CHECK_SEC)
            now = time.monotonic()
            self.bridge.check(now)
            try:
                self.sync(now)
            except Exception as exc:  # noqa: BLE001  a bad profile file must not end the watch
                print(f'simlink: /racecar/info not updated: {exc}', flush=True)
            try:
                self.log.tick(self.bridge.wanted, self.bridge.pid)
            except Exception as exc:  # noqa: BLE001  the log must not end the watch
                print(f'simlink: no link log row: {exc}', flush=True)

    def sync(self, now: float) -> None:
        """Open or close the ROS side to match the link, and refresh /racecar/info."""
        with self._lock:
            if not self.bridge.wanted:
                self._close()
                return
            if self._pub is None:
                self._open()
            if self._scan_sub is not None and self.scan is not None:
                self.node.destroy_subscription(self._scan_sub)
                self._scan_sub = None
            if self._sent and now - self._info_at < INFO_SEC:
                return
            self._info_at = now
            text = json.dumps(self.info())
            if text != self._sent:
                from std_msgs.msg import String

                self._pub.publish(String(data=text))
                self._sent = text

    def info(self) -> dict[str, Any]:
        services = {
            'autonomy': self.autonomy(),
            'mapview': simlink.listening(apps.port('mapview')),
            'simlink': True,
        }
        return simlink.car_info(webui.driver_version(), services, self.firmware, self.scan)

    def _open(self) -> None:
        from racecar_neo_ros2_driver.qos import LATCHED
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Int32, String

        n = self.node
        self._pub = n.create_publisher(String, '/racecar/info', LATCHED)
        self._handles = [
            n.create_subscription(String, '/pit/firmware', self._on_firmware, LATCHED),
            n.create_subscription(Int32, '/client_count', self._on_clients, LATCHED),
        ]
        # One scan describes the lidar; sync() closes this once it is in.
        self._scan_sub = n.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data
        )

    def _close(self) -> None:
        if self._pub is None:
            return
        for handle in (*self._handles, self._scan_sub):
            if handle is not None:
                self.node.destroy_subscription(handle)
        self.node.destroy_publisher(self._pub)
        self._pub = self._scan_sub = self.scan = None
        self._handles, self._sent, self.clients = [], '', 0

    def _on_firmware(self, msg: Any) -> None:
        self.firmware = parse_info(msg.data.encode())

    def _on_clients(self, msg: Any) -> None:
        self.clients = msg.data

    def _on_scan(self, msg: Any) -> None:
        self.scan = msg

    def autonomy(self) -> bool:
        return self.node.count_publishers('/autonomy/status') > 0

    def state(self) -> dict[str, Any]:
        on = self.bridge.on
        return {
            'on': on,
            'starting': self.bridge.wanted and not on,
            'clients': self.clients if on else 0,
            'teleop': self.node.count_publishers('/mux_out') > 0,
            'autonomy': self.autonomy(),
            'message': self.bridge.message,
        }


class Handler(webui.AppHandler):
    link: Link
    cache = 'no-store'

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        path = urlparse(self.path).path
        if path in ('/', '/index.html'):
            self.page(PAGE)
        elif path == '/api/state':
            self.send_json(self.link.state())
        else:
            self.send(404, b'not found', 'text/plain')

    def do_POST(self) -> None:  # noqa: N802
        if self.refuse_cross_site():
            return
        if urlparse(self.path).path != '/api/link':
            self.send(404, b'not found', 'text/plain')
            return
        try:
            on = self.read_json()['on']
        except (ValueError, KeyError):
            on = None
        if not isinstance(on, bool):
            self.send_json({'message': 'Reload the page'}, 400)
            return
        self.link.switch(on)
        self.send_json(self.link.state())


def main() -> int:
    import rclpy

    rclpy.init()
    bridge = Bridge(lambda: commands(config_dir() / 'simlink.yaml'))
    Handler.link = Link(bridge)
    port = apps.port('simlink')
    print(f'simlink: http://0.0.0.0:{port}', flush=True)

    def cleanup() -> None:
        bridge.stop()
        webui.ros_shutdown()

    webui.serve(port, Handler, spin=webui.ros_spinner(Handler.link.node), cleanup=cleanup)
    return 0


if __name__ == '__main__':
    sys.exit(main())
