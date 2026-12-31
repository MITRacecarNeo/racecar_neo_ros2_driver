"""
Live readings and controls of single car parts, for the Car page of Car Profile.

VIEWS names the view of each part and the feeds it reads. A feed's
subscription opens on the first request for it and closes FEED_IDLE_SEC after
the last, so a page costs only the part it shows. Camera pictures come from
overview.Overview, which keeps the newest frame and encodes at the page's rate.

Controls: the LED strip and the dot matrix hold what the page sent for as long
as the page shows that part. The steering servo is turned over /drive, with
the drive lease held only while the page steers. SteerControl has no speed
input: every message it sends has speed 0.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

import displays  # noqa: E402, I100  sibling scripts, after the path insert
import labkit  # noqa: E402
from racecar_neo_ros2_driver import apps, frames  # noqa: E402
from racecar_neo_ros2_driver.drive_lease import DriveGate, DriveLease  # noqa: E402
import sysinfo  # noqa: E402
import webui  # noqa: E402

FEED_IDLE_SEC = 3.0
TICK_SEC = 0.05
SAMPLE_SEC = 0.1
HISTORY_SEC = 30.0
STALE_SEC = 1.0
SCAN_STEP = 2
CPU_SEC = 0.9
STEER_HOLD_SEC = 0.5  # a steering command older than this has ended
STEER_PUB_IDLE_SEC = 5.0
GRAVITY = 9.81
TILT_TAU_SEC = 1.0  # the gyro carries the tilt over times shorter than this

# feed: (topic, message type, latched)
FEEDS = {
    'scan': ('/scan', 'sensor_msgs/msg/LaserScan', False),
    'imu': ('/imu/fused', 'sensor_msgs/msg/Imu', False),
    'mag': ('/mag', 'sensor_msgs/msg/MagneticField', False),
    'voltage': ('/battery/voltage', 'std_msgs/msg/Float32', False),
    'current': ('/battery/current', 'std_msgs/msg/Float32', False),
    'encoder': ('/encoder/speed', 'std_msgs/msg/Float32', False),
    'motor': ('/motor', 'ackermann_msgs/msg/AckermannDriveStamped', False),
    'matrix': ('/dotmatrix/frame', 'std_msgs/msg/UInt8MultiArray', False),
    'leds': ('/led/pixels', 'std_msgs/msg/UInt8MultiArray', False),
    'mux': ('/mux/state', 'std_msgs/msg/String', True),
}
# part: (view, feeds). A part without a view shows its details only.
VIEWS: dict[str, tuple[str, tuple[str, ...]]] = {
    'lidar': ('lidar', ('scan',)),
    'realsense_camera': ('camera', ()),
    'imu': ('imu', ('imu', 'mag')),
    'raspberry_pi': ('computer', ()),
    'battery': ('power', ('voltage', 'current')),
    'power_sensor': ('power', ('voltage', 'current')),
    'motor': ('speed', ('encoder',)),
    'encoder': ('speed', ('encoder',)),
    'wheels': ('speed', ('encoder',)),
    'esc': ('throttle', ('motor',)),
    'steering_servo': ('servo', ('mux',)),
    'dot_matrix': ('matrix', ('matrix',)),
    'led_strip': ('leds', ('leds',)),
}
# Feeds kept as a history of one number, sampled every SAMPLE_SEC.
CHARTED = ('voltage', 'current', 'encoder', 'motor')


def heading_deg(field: tuple[float, float, float]) -> float:
    """Return degrees from magnetic north, counterclockwise, for a field in body axes."""
    return math.degrees(math.atan2(-field[1], field[0]))


class Attitude:
    """
    The car's tilt and turn since the feed opened, from the fused IMU.

    Gravity gives roll and pitch, the gyro their quick changes. The heading is
    the gyro's alone and counts from the start.
    """

    def __init__(self) -> None:
        self.roll = self.pitch = self.yaw = 0.0  # radians
        self._t: float | None = None

    def update(
        self, t: float, accel: tuple[float, float, float], gyro: tuple[float, float, float]
    ) -> list[float]:
        """Return [roll, pitch, yaw, ax, ay, az, turn]: degrees, and m/s^2 without gravity."""
        ax, ay, az = accel
        level = (math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az)))
        if self._t is None:
            self.roll, self.pitch = level
        else:
            dt = min(max(t - self._t, 0.0), TILT_TAU_SEC)
            keep = TILT_TAU_SEC / (TILT_TAU_SEC + dt)
            self.roll = blend(self.roll + gyro[0] * dt, level[0], keep)
            self.pitch = blend(self.pitch + gyro[1] * dt, level[1], keep)
            self.yaw += gyro[2] * dt
        self._t = t
        r, p = self.roll, self.pitch
        pull = (-math.sin(p), math.sin(r) * math.cos(p), math.cos(r) * math.cos(p))
        push = [a - GRAVITY * g for a, g in zip(accel, pull, strict=True)]
        return [
            math.degrees(r),
            math.degrees(p),
            math.degrees(self.yaw),
            *push,
            math.degrees(gyro[2]),
        ]


def blend(a: float, b: float, keep: float) -> float:
    """Return `a` moved toward `b` the short way around: `keep` 1 stays at `a`."""
    gap = math.remainder(b - a, 2 * math.pi)
    return math.remainder(a + (1.0 - keep) * gap, 2 * math.pi)


class SteerControl:
    """The steering servo from the page: a command while held, then straight again."""

    def __init__(
        self,
        publish: Callable[[float], None],
        lease: DriveLease | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._publish = publish
        self._gate = DriveGate(
            lease or DriveLease('profile', apps.app('profile')['name']), keep=False
        )
        self._clock = clock
        self._lock = threading.Lock()
        self._steer = 0.0
        self._stamp: float | None = None
        self.allowed = True

    def turn(self, value: Any) -> None:
        """Steer to `value`, -1 (left) to 1 (right); None lets go."""
        steer = None if value is None else float(value)
        if steer is not None and not math.isfinite(steer):
            raise ValueError('steer is not a number')
        with self._lock:
            if steer is None:
                self._stamp = None if self._stamp is None else -math.inf
            else:
                self._steer, self._stamp = max(-1.0, min(1.0, steer)), self._clock()

    @property
    def refused(self) -> str:
        return self._gate.refused

    def tick(self) -> None:
        with self._lock:
            if self._stamp is None:
                return
            held = self._clock() - self._stamp <= STEER_HOLD_SEC
            steer = self._steer if held else 0.0
            if not held:
                self._stamp = None
        self.allowed = self._gate.allow(True)
        if self.allowed:
            self._publish(steer)
        if not held:
            self._gate.idle()
            self.allowed = True

    def close(self) -> None:
        self._gate.release()


class Display:
    """What the page put on the dot matrix or the LED strip, sent again while it is shown."""

    def __init__(self, send: Callable[[str, Any], None], period: float) -> None:
        self._send = send
        self._period = period
        self._what: tuple[str, Any] | None = None
        self._sent = 0.0

    @property
    def held(self) -> bool:
        return self._what is not None

    def show(self, kind: str, value: Any) -> None:
        self._what, self._sent = (kind, value), 0.0

    def release(self) -> None:
        self._what = None

    def tick(self, now: float) -> None:
        what = self._what
        if what is not None and now - self._sent >= self._period:
            self._sent = now
            self._send(*what)


class PartLive:
    """The feeds and controls behind the Car page's part views."""

    def __init__(self, node: Any, start: bool = True) -> None:
        self.node = node
        self._lock = threading.Lock()
        self._subs: dict[str, Any] = {}
        self._pubs: dict[str, Any] = {}
        self._latest: dict[str, tuple[Any, float]] = {}
        self._history: dict[str, deque[list[float]]] = {}
        self._attitude = Attitude()
        self._sampled = 0.0
        self._steered = 0.0
        self._cpu: tuple[float, tuple[int, int], float | None] | None = None
        self._cameras: Any = None
        self._laser_yaw = frames.laser_mount()[2]
        self.gates = {
            name: webui.IdleGate(
                FEED_IDLE_SEC, lambda n=name: self._open(n), lambda n=name: self._drop(n)
            )
            for name in FEEDS
        }
        self.matrix = Display(self._send_matrix, displays.MATRIX_RESEND_S)
        self.leds = Display(self._send_leds, displays.LED_RESEND_S)
        self.steer = SteerControl(self._send_steer)
        if start:
            threading.Thread(target=self._loop, daemon=True).start()

    # -- feeds --

    def _open(self, name: str) -> None:
        from racecar_neo_ros2_driver.qos import LATCHED
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        topic, kind, latched = FEEDS[name]
        if name == 'imu':
            self._attitude = Attitude()
        self._subs[name] = self.node.create_subscription(
            get_message(kind),
            topic,
            lambda data, n=name: self._store(n, data),
            LATCHED if latched else qos_profile_sensor_data,
            raw=name != 'imu',  # every IMU message moves the attitude; the rest only the newest
        )

    def _drop(self, name: str) -> None:
        sub = self._subs.pop(name, None)
        if sub is not None:
            self.node.destroy_subscription(sub)
        self._latest.pop(name, None)
        self._history.pop(name, None)

    def _store(self, name: str, data: Any) -> None:
        now = time.monotonic()
        if name == 'imu':
            a, g = data.linear_acceleration, data.angular_velocity
            accel, gyro = (a.x, a.y, a.z), (g.x, g.y, g.z)
            data = [*self._attitude.update(now, accel, gyro), *accel, *gyro]
        self._latest[name] = (data, now)

    def _message(self, name: str, max_age: float = STALE_SEC) -> Any:
        """Return the newest message of a feed, None when there is none or it is old."""
        item = self._latest.get(name)
        if item is None or time.monotonic() - item[1] > max_age:
            return None
        if name == 'imu':
            return item[0]
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        return deserialize_message(item[0], get_message(FEEDS[name][1]))

    def _loop(self) -> None:
        while True:
            time.sleep(TICK_SEC)
            try:
                self.tick(time.monotonic())
            except Exception as exc:  # noqa: B902  a failed pass must not end the thread
                self.node.get_logger().error(f'Part views: {exc}', throttle_duration_sec=10.0)

    def tick(self, now: float) -> None:
        """Close idle feeds, sample the charts, and send what the page holds."""
        with self._lock:
            for gate in self.gates.values():
                gate.check()
            if now - self._sampled >= SAMPLE_SEC:
                self._sampled = now
                for name in CHARTED:
                    if self.gates[name].open:
                        self._sample(name, now)
            for name, display in (('matrix', self.matrix), ('leds', self.leds)):
                if display.held and not self.gates[name].open:
                    display.release()
                display.tick(now)
        self.steer.tick()
        if 'drive' in self._pubs and now - self._steered > STEER_PUB_IDLE_SEC:
            with self._lock:
                self.node.destroy_publisher(self._pubs.pop('drive'))

    def _sample(self, name: str, now: float) -> None:
        msg = self._message(name)
        if msg is None:
            return
        value = float(msg.drive.speed if name == 'motor' else msg.data)
        rows = self._history.setdefault(name, deque(maxlen=int(HISTORY_SEC / SAMPLE_SEC)))
        rows.append([round(now, 2), round(value, 3)])

    # -- controls --

    def _publisher(self, name: str, kind: str, topic: str) -> Any:
        if name not in self._pubs:
            from rosidl_runtime_py.utilities import get_message

            self._pubs[name] = self.node.create_publisher(get_message(kind), topic, 1)
        return self._pubs[name]

    def _send_matrix(self, kind: str, value: Any) -> None:
        from std_msgs.msg import String, UInt8MultiArray

        if kind == 'text':
            pub = self._publisher('text', 'std_msgs/msg/String', '/dotmatrix/text')
            pub.publish(String(data=value))
        else:
            pub = self._publisher('pixels', 'std_msgs/msg/UInt8MultiArray', '/dotmatrix/pixels')
            pub.publish(UInt8MultiArray(data=value))

    def _send_leds(self, _kind: str, value: Any) -> None:
        from std_msgs.msg import UInt8MultiArray

        pub = self._publisher('leds', 'std_msgs/msg/UInt8MultiArray', '/led/pixels')
        pub.publish(UInt8MultiArray(data=value))

    def _send_steer(self, steer: float) -> None:
        self._steered = time.monotonic()
        with self._lock:
            pub = self._publisher('drive', 'ackermann_msgs/msg/AckermannDriveStamped', '/drive')
            pub.publish(labkit.drive_msg(0.0, steer))

    def control(self, what: str, value: Any) -> None:
        """Take a control from the page: pixels, text, leds, steer; None gives it back."""
        if what == 'steer':
            self.steer.turn(value)
            return
        with self._lock:
            if what in ('pixels', 'text'):
                self.gates['matrix'].touch()
                if value is None:
                    self.matrix.release()
                elif what == 'text':
                    self.matrix.show('text', str(value)[:255])
                else:
                    self.matrix.show('pixels', displays.matrix_pixels(value))
            elif what == 'leds':
                self.gates['leds'].touch()
                if value is None:
                    self.leds.release()
                else:
                    self.leds.show('leds', displays.led_bytes(value))
            else:
                raise ValueError(f'no control {what!r}')

    # -- page data --

    def state(self, part: str, since: float = 0.0) -> dict[str, Any]:
        """Return the readings of a part's view; chart rows newer than `since` only."""
        view, feeds = VIEWS[part]
        with self._lock:
            for name in feeds:
                self.gates[name].touch()
            out: dict[str, Any] = {'now': round(time.monotonic(), 2)}
            for name in feeds:
                if name in CHARTED:
                    out[name] = [r for r in self._history.get(name, ()) if r[0] > since]
            out.update(getattr(self, f'_{view}', dict)())
            return out

    def _lidar(self) -> dict[str, Any]:
        msg = self._message('scan')
        return {'scan': None if msg is None else frames.student_scan(
            msg, self._laser_yaw, SCAN_STEP)}  # fmt: skip

    def _imu(self) -> dict[str, Any]:
        row, mag = self._message('imu'), self._message('mag')
        out: dict[str, Any] = {'body': None, 'mag': None}
        if row is not None:
            row = [round(v, 3) for v in row]
            out.update(body=row[:7], accel=row[7:10], gyro=row[10:13])
        if mag is not None:
            f = mag.magnetic_field
            out['mag'] = [round(v * 1e6, 2) for v in (f.x, f.y, f.z)]
            out['heading'] = round(heading_deg((f.x, f.y, f.z)), 1)
        return out

    def _computer(self) -> dict[str, Any]:
        now, times = time.monotonic(), sysinfo.read_cpu_times()
        if times is not None and (self._cpu is None or now - self._cpu[0] >= CPU_SEC):
            busy = None
            if self._cpu is not None and times[1] > self._cpu[1][1] and now - self._cpu[0] < 10:
                before = self._cpu[1]
                busy = round(100.0 * (times[0] - before[0]) / (times[1] - before[1]), 1)
            self._cpu = (now, times, busy)
        memory = sysinfo.read_memory()
        return {
            'cpu': self._cpu[2] if self._cpu else None,
            'memory': round(100.0 * memory['used'] / memory['total'], 1) if memory else None,
            'temp': sysinfo.read_soc_temp(),
        }

    def _matrix(self) -> dict[str, Any]:
        msg = self._message('matrix')
        pixels = None if msg is None else displays.matrix_pixels(msg.data)
        return {'held': self.matrix.held, 'pixels': pixels}

    def _leds(self) -> dict[str, Any]:
        msg = self._message('leds')
        colors = None if msg is None else displays.led_colors(bytes(msg.data))
        return {'held': self.leds.held, 'colors': colors}

    def _servo(self) -> dict[str, Any]:
        msg = self._message('mux', max_age=2.0)
        try:
            source = json.loads(msg.data).get('source') if msg is not None else None
        except ValueError:
            source = None
        return {'source': source, 'refused': self.steer.refused}

    def picture(self, name: str) -> bytes | None:
        """Return the newest color or depth frame as a JPEG, None without one."""
        with self._lock:
            if self._cameras is None:
                import overview

                self._cameras = overview.Overview(self.node)
        self._cameras.touch_camera(name)
        return self._cameras.jpeg(name, 0.1, 480)

    def shutdown(self) -> None:
        self.steer.close()
