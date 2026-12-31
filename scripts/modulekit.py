"""
The ROS side of Modules: the car's topics in, /drive out, one program at a time.

ModuleNode passes the sensors on to a ModuleRunner
(racecar_neo_ros2_driver/module_runner.py), which decides what the car does. It
subscribes only to the sensors the program uses.

Waypoint Follow is driven by the navigator (racecar_neo_ros2_driver/nav_drive.py)
under this app's drive lease; ModuleNode stays off /drive meanwhile. Without a
program running it sends nothing and shares the car with a Drive panel.

RATE_HZ is the rate of the loop: how often the transitions are checked and the
command is sent. Pictures, scans and detections are used as they arrive.
"""

from __future__ import annotations

from collections import deque
import json
import math
import threading
import time
from typing import Any

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
import labkit
from module_recording import ProgramRecording
from nav_msgs.msg import Odometry
import programkit
from racecar_neo_ros2_driver import (
    behaviors,
    captures,
    car_profile,
    drive_lease,
    frames,
    imaging,
)
from racecar_neo_ros2_driver.drive_lease import DriveGate, DriveLease, MODULES_OWNER
from racecar_neo_ros2_driver.geometry import yaw_of
from racecar_neo_ros2_driver.lidar_path import distance_behind, gap_ahead
from racecar_neo_ros2_driver.module_program import (
    checked,
    has_waypoints,
    ModuleError,
    MODULES,
    shown_name,
)
from racecar_neo_ros2_driver.module_runner import CAMERA, DETECTIONS, LIDAR, ModuleRunner, SENSORS
from racecar_neo_ros2_driver.nav_drive import NavDrive
from racecar_neo_ros2_driver.nav_link import NavLink
from racecar_neo_ros2_driver.qos import LATCHED
from racecar_neo_ros2_driver.step_runner import RUNNING
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy, LaserScan
from std_msgs.msg import String, UInt8MultiArray
from vision_msgs.msg import Detection2DArray
import yaml

APP_ID, APP_NAME = MODULES_OWNER, 'Modules'
RATE_HZ = 30.0
MUX_STALE_SEC = 1.5  # mux_node reports twice a second
RATE_SPAN_SEC = 2.0  # the loop rate is an average over this long
BUTTONS = {0: 'A', 1: 'B', 2: 'X', 3: 'Y'}  # in /joy, as in the student library
# The student library's reading of /joy (controller_real.py), so a program drives the same there.
HELD = BUTTONS | {9: 'left_stick_button', 10: 'right_stick_button'}
STICKS, TRIGGERS = ((0, 1), (3, 4)), (2, 5)  # axes, the left one first; a trigger rests at +1
STICK_DEAD_ZONE, TRIGGER_DEAD_ZONE = 0.2, 0.05
SENSOR_WAIT_SEC = 5.0
LAST_SEC = 0.5  # the command to stand goes out this long after a program
MAP_STALE_SEC = 3.0  # /autonomy/status comes once a second
NAV_STALE_SEC = 0.5
DEPTH = 'depth'  # only for pictures: the program runs without it
PICTURE_FROM = {'color': CAMERA, 'depth': DEPTH, 'lidar': LIDAR}
PICTURE_OLD_SEC = 1.0
PICTURE_WAIT_SEC = 2.0
TEXT_EVERY_SEC = 1.0  # dotmatrix_node drops a text after 6 s
RECORD_CHECK_SEC = 1.0

PROBLEMS = {
    'no_camera': 'No camera data.',
    'no_lidar': 'No lidar data.',
    'no_detections': 'No detection data.',
    'no_odometry': 'No odometry data.',
    'no_location': 'No map is loaded.',
    'other_map': 'Another map was loaded.',
    'no_control': 'No answer from the drive control.',
    'other_driver': 'Another app is driving.',
    'page_closed': 'No page was open.',
}


def read_hands(msg: Joy) -> behaviors.Hands:
    """Return what the controller's sticks, triggers and buttons do."""

    def axis(i: int, rest: float) -> float:
        return msg.axes[i] if i < len(msg.axes) else rest

    def stick(x: int, y: int) -> tuple[float, float]:
        moved = -axis(x, 0.0), axis(y, 0.0)
        return tuple(v if abs(v) >= STICK_DEAD_ZONE else 0.0 for v in moved)  # type: ignore

    def trigger(i: int) -> float:
        pulled = (1 - axis(i, 1.0)) / 2
        return pulled if pulled >= TRIGGER_DEAD_ZONE else 0.0

    down = frozenset(n for i, n in HELD.items() if i < len(msg.buttons) and msg.buttons[i])
    left, right = (stick(*axes) for axes in STICKS)
    pulled, pushed = (trigger(i) for i in TRIGGERS)
    return behaviors.Hands(left, right, pulled, pushed, down)


class ModuleNode(Node):
    def __init__(self) -> None:
        super().__init__(APP_ID)
        self.lock = threading.RLock()
        self.runner = ModuleRunner()
        self.refused = ''  # who drives, when this app may not
        self.starting = False
        self._called_off = False  # Stop was pressed while a start waits
        self.speeds = programkit.car_model()[0]
        self.map_mode, self.map_name, self.localized = 'off', '', False
        self.map_pose: tuple[float, float, float] | None = None
        self._map_at: float | None = None
        self._sent_by_nav: tuple[float, float] = (-math.inf, 0.0)  # when, m/s
        self._ran_at = -math.inf
        self._gate = DriveGate(DriveLease(APP_ID, APP_NAME))
        self.nav = NavDrive(NavLink(self), self._gate.lease, APP_ID, APP_NAME)
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self._mount = frames.laser_mount()
        self._subs: dict[str, Any] = {}
        self.latest: dict[str, tuple[float, Any]] = {}  # each sensor's newest data and its time
        self._armed = False
        self._mux_at: float | None = None
        self._down: frozenset[str] = frozenset()
        self.captures = captures.Captures()
        self.recording = ProgramRecording(self)
        self._checked_at = -math.inf  # the recorder
        self._text_pub = self.create_publisher(String, '/dotmatrix/text', 10)
        self._led_pub = self.create_publisher(UInt8MultiArray, '/led/pixels', 10)
        self._text: tuple[str, float] = ('', -math.inf)  # what the dot matrix shows, sent when
        self._led_began: tuple[int, float] = (0, 0.0)  # the state's number, when
        self._ticks: deque[float] = deque()
        self.create_subscription(String, '/mux/state', self._mux_cb, LATCHED)
        self.create_subscription(Joy, '/joy', self._joy_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom/integrated', self._odom_cb, qos_profile_sensor_data
        )
        self.create_subscription(DiagnosticStatus, '/autonomy/status', self._map_cb, LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, '/autonomy/pose', self._pose_cb, 10)
        self.create_subscription(Twist, '/nav/cmd_vel', self._nav_cb, 10)
        self.create_timer(1.0 / RATE_HZ, self._actuate)

    @property
    def yaw(self) -> float:
        """Return the lidar's heading on the car, rad."""
        return self._mount[2]

    # -- topics --

    def listen(self, sensors: set[str]) -> None:
        """Subscribe to the sensors a program uses, and to no others."""
        topics: dict[str, tuple[Any, str, Any, Any]] = {
            CAMERA: (Image, '/camera/color', self._image_cb, qos_profile_sensor_data),
            LIDAR: (LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data),
            DETECTIONS: (Detection2DArray, '/edgetpu/inference', self._objects_cb, 10),
            DEPTH: (Image, '/camera/depth', self._depth_cb, qos_profile_sensor_data),
        }
        for sensor, topic in topics.items():
            if sensor in sensors and sensor not in self._subs:
                self._subs[sensor] = self.create_subscription(*topic)
            elif sensor not in sensors and sensor in self._subs:
                self.destroy_subscription(self._subs.pop(sensor))

    def _image_cb(self, msg: Image) -> None:
        frame = imaging.bgr(msg)
        if frame is not None:
            now = time.monotonic()
            self.latest[CAMERA] = (now, frame)
            with self.lock:
                self.runner.picture(frame, now)

    def _depth_cb(self, msg: Image) -> None:
        self.latest[DEPTH] = (time.monotonic(), msg)

    def _scan_cb(self, msg: LaserScan) -> None:
        ahead, behind = gap_ahead(msg, self._mount), distance_behind(msg, self._mount)
        with self.lock:
            scan = behaviors.Scan.of(msg, self._mount[2])
            now = time.monotonic()
            self.latest[LIDAR] = (now, msg)
            self.runner.scan(scan, ahead, behind, now)

    def _objects_cb(self, msg: Detection2DArray) -> None:
        found, now = behaviors.read_detections(msg), time.monotonic()
        self.latest[DETECTIONS] = (now, found)
        with self.lock:
            self.runner.objects(found, now)

    def _odom_cb(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.runner.odometry(msg.twist.twist.linear.x, yaw, time.monotonic())

    def _map_cb(self, msg: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in msg.values}
        with self.lock:
            name = values.get('map', '')
            if name != self.map_name:
                self.map_pose = None
            self.map_mode, self.map_name = values.get('mode', 'off'), name
            self.localized = values.get('localized') == 'true'
            self._map_at = time.monotonic()
            self._locate()

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        with self.lock:
            self.map_pose = (p.position.x, p.position.y, yaw_of(p.orientation))
            self._locate()

    def _locate(self) -> None:
        now = time.monotonic()
        if self.on_map(now):
            self.runner.location(self.localized, self.map_pose, now)

    def on_map(self, now: float) -> str:
        """Return the map the car localizes in, '' for none."""
        fresh = self._map_at is not None and now - self._map_at <= MAP_STALE_SEC
        return self.map_name if fresh and self.map_mode == 'localization' else ''

    def _nav_cb(self, msg: Twist) -> None:
        self._sent_by_nav = (time.monotonic(), msg.linear.x)

    def nav_speed(self, now: float) -> float | None:
        """Return the speed (m/s) the navigator sends for Waypoint Follow, None for none."""
        at, mps = self._sent_by_nav
        return mps if self.nav.driving and now - at <= NAV_STALE_SEC else None

    def _joy_cb(self, msg: Joy) -> None:
        hands = read_hands(msg)
        down = hands.down & set(BUTTONS.values())
        with self.lock:
            self.runner.hands(hands, time.monotonic())
            for name in sorted(down - self._down):
                self.runner.press(name)
        self._down = down

    def _mux_cb(self, msg: String) -> None:
        self._armed = json.loads(msg.data).get('source') == 'autonomy'
        self._mux_at = time.monotonic()

    # -- control --

    def ready(self, program: dict[str, Any]) -> str:
        """Return the first sensor of the program that is silent, '' for none."""
        with self.lock:
            return self.runner.silent(self.runner.needed(program), time.monotonic())

    def play(self, program: Any) -> str:
        """Start a program, or go on with a paused one; return what went wrong."""
        with self.lock:
            if self.runner.running:
                self.runner.resume()
                return ''
            wrong = self.unready(program)
            if not wrong:
                self.runner.play(checked(program))
            return wrong

    def unready(self, program: Any) -> str:
        """Return why a program cannot start now, '' for nothing."""
        with self.lock:
            if self.refused:
                return self.refused
            try:
                program = checked(program)
            except ModuleError as e:
                return str(e)
            missing = self.ready(program)
            if missing:
                return PROBLEMS[f'no_{missing}']
            if has_waypoints(program) and program['map'] != self.map_name:
                return f'Load the map {program["map"]}.'
            if not self._controlled(time.monotonic()):
                return PROBLEMS['no_control']
        return ''

    def _controlled(self, now: float) -> bool:
        return self._mux_at is not None and now - self._mux_at < MUX_STALE_SEC

    def problem(self, now: float) -> str:
        """Return what forbids driving, a key of PROBLEMS, '' for nothing."""
        if self.refused:
            return 'other_driver'
        if self.runner.running and has_waypoints(self.runner.program):
            name = self.on_map(now)
            if name != self.runner.program['map']:
                return 'other_map' if name else 'no_location'
        return '' if self._controlled(now) else 'no_control'

    def start(self, program: Any, name: str = '') -> str:
        """
        Play, with up to SENSOR_WAIT_SEC for sensors not read until now.

        name is the program's: its pictures and its recording are called so.
        """
        with self.lock:
            if self.runner.running:
                return self.play(program)
            try:
                whole = checked(program)
                needed = self.runner.needed(whole)
            except ModuleError as e:
                return str(e)
            self.starting, self._called_off = True, False
            pictured = pictures_of(whole)
            self.listen(needed | pictured)
        waits = {PROBLEMS[f'no_{s}'] for s in SENSORS} | {PROBLEMS['no_control']}
        end = time.monotonic() + SENSOR_WAIT_SEC
        try:
            while (wrong := self.unready(program)) in waits and time.monotonic() < end:
                time.sleep(0.05)
                if self._called_off:
                    return ''
            if wrong:
                return wrong
            self._wait_for_pictures(pictured)
            self.captures.start(name)
            self.recording.problem = ''
            if whole['record'] is not None:
                wrong = self.recording.start(
                    whole['record']['preset'], name, lambda: self._called_off
                )
                if wrong:
                    return wrong
            with self.lock:
                wrong = '' if self._called_off else self.play(program)
                if not self.runner.running:
                    self.recording.end()
            return wrong
        finally:
            self.starting = False

    def _fresh(self, sensor: str) -> bool:
        return time.monotonic() - self.latest.get(sensor, (-math.inf,))[0] <= PICTURE_OLD_SEC

    def _wait_for_pictures(self, sensors: set[str]) -> None:
        """Give the cameras time to send; the program starts without them too."""
        end = time.monotonic() + PICTURE_WAIT_SEC
        while time.monotonic() < end and not self._called_off:
            if all(self._fresh(s) for s in sensors):
                return
            time.sleep(0.05)

    def call_off(self) -> None:
        """End a run, or a start that still waits for its sensors."""
        with self.lock:
            self._called_off = True
            self.runner.stop()

    def step(self, now: float) -> tuple[float, float]:
        """Run the loop once; return the /drive speed and the steering."""
        with self.lock:
            problem = self.problem(now)
            self._ticks.append(now)
            while now - self._ticks[0] > RATE_SPAN_SEC:
                self._ticks.popleft()
            self.runner.navigation(self.nav.status, self.nav_speed(now))
            command = self.runner.tick(now, self._armed, problem)
            self.nav.want(self.runner.goal(self.speeds.speed_of))
            self._act(now)
            return command

    # -- actions --

    def _act(self, now: float) -> None:
        """Carry out what the states do beside driving."""
        for change, state in self.runner.changes():
            for action in state.get('actions', []):
                s = action['settings']
                if action['do'] == 'capture_image' and s['when'] == change:
                    self._capture(s['picture'])
        self._show_text(now)
        self._show_led(now)
        if self.recording.on:
            if now - self._checked_at >= RECORD_CHECK_SEC:
                self._checked_at = now
                self.recording.check()
            self.recording.follow(self.runner.state == RUNNING)
            if not self.runner.running and not self.starting:
                self.recording.end()

    def _capture(self, picture: str) -> None:
        sensor = PICTURE_FROM[picture]
        if not self._fresh(sensor):
            self.captures.fail(f'No {picture} data.')
            return
        data = self.latest[sensor][1]
        encode = {
            'color': lambda: captures.color_jpeg(data),
            'depth': lambda: captures.depth_jpeg(data),
            'lidar': lambda: captures.lidar_jpeg(data, self._mount),
        }
        self.captures.add(encode[picture])

    def _show_text(self, now: float) -> None:
        shown = self.runner.showing('dot_matrix')
        text, (was, at) = shown['text'] if shown else '', self._text
        if text != was or (text and now - at >= TEXT_EVERY_SEC):
            self._text = (text, now)
            self._text_pub.publish(String(data=text))  # '' gives the display back

    def _show_led(self, now: float) -> None:
        shown, active = self.runner.showing('led_strip'), self.runner.active
        if shown is None or active is None:
            return
        if self._led_began[0] != active.number:
            self._led_began = (active.number, now)
        frame = behaviors.led_frame(
            shown['pattern'], shown['color'], shown['rate'], now - self._led_began[1]
        )
        self._led_pub.publish(UInt8MultiArray(data=frame))

    def rate(self) -> float:
        """Return the measured loop rate, Hz."""
        with self.lock:
            span = self._ticks[-1] - self._ticks[0] if len(self._ticks) > 1 else 0.0
            return round((len(self._ticks) - 1) / span, 1) if span else 0.0

    def _actuate(self) -> None:
        now = time.monotonic()
        speed, steer = self.step(now)
        if self.runner.running:
            self._ran_at = now
        idle = now - self._ran_at > LAST_SEC
        # Two processes can run Modules: the page, and a program from the terminal.
        rival = self._gate.lease.rival()
        if rival is not None and (idle or not rival.share):
            self.refused = '' if rival.share else drive_lease.refused(rival)
            return
        self._gate.lease.share = idle
        allowed = self._gate.allow(speed != 0.0)
        self.refused = '' if allowed else self._gate.lease.refused() or PROBLEMS['other_driver']
        if allowed and not idle and not self.nav.driving:
            self._pub.publish(labkit.drive_msg(speed, steer, reverse=True))

    def close(self) -> None:
        """Stop the car and give it back."""
        with self.lock:
            self.runner.stop()
            self.recording.end()
            self.nav.close()
            if self._gate.allow(False):
                self._pub.publish(labkit.drive_msg(0.0, 0.0))
            if self._text[0]:
                self._text = ('', 0.0)
                self._text_pub.publish(String(data=''))
            self._gate.lease.release()
        self.recording.wait()
        self.captures.finish()

    def shown(self) -> dict[str, Any]:
        """Return what the program is doing."""
        with self.lock:
            r = self.runner
            speed, steer = r.command if r.state == RUNNING else (0.0, 0.0)
            return {
                'state': r.state,
                'reason': r.reason,
                'driver': self.refused,
                'running': r.active.state['id'] if r.active else None,
                'time': round(r.t, 2),
                'speed': round(speed, 3),
                'steer': round(steer, 3),
                'blocked': r.blocked,
                'bouncing': r.bouncing,
                'rate': self.rate(),
                'warning': self.recording.problem or self.captures.problem,
                'recording': self.recording.on,
                'images': self.captures.count,
                'waypoint': self._waypoint(),
                'switches': [
                    {'at': round(s.at, 2), 'from': s.came, 'row': s.row, 'to': s.went}
                    for s in r.switches
                ],
            }

    def _waypoint(self) -> dict[str, Any] | None:
        """Return how Waypoint Follow stands, None in another state."""
        a, s = self.runner.active, self.nav.status
        if a is None or a.state['module'] != 'waypoint_follow':
            return None
        mine = s.number == a.number
        return {
            'state': s.state if mine else 'starting',
            'index': s.index if mine else 0,
            'message': s.message if mine else '',
        }


def saved_settings(module: str) -> dict[str, Any]:
    """Return a behavior's settings as saved on its dashboard; missing ones have defaults."""
    path = car_profile.dashboard_settings(module.replace('_', ''))
    try:
        held = yaml.safe_load(path.read_text()) if path.exists() else {}
    except (OSError, yaml.YAMLError):
        held = {}
    out = {}
    for key, spec in MODULES[module].items():
        try:
            out[key] = spec.read((held or {}).get(key, spec.default))
        except ValueError:  # a file edited by hand
            out[key] = spec.default
    return out


def pictures_of(program: dict[str, Any]) -> set[str]:
    """Return the sensors that a checked program saves pictures of."""
    return {
        PICTURE_FROM[action['settings']['picture']]
        for state in program['states']
        for action in state['actions']
        if action['do'] == 'capture_image'
    }


def state_name(program: dict[str, Any], number: str) -> str:
    return next((s['name'] for s in program['states'] if s['id'] == number), number)


def transition_name(program: dict[str, Any], number: str, row: int) -> str:
    state = next(s for s in program['states'] if s['id'] == number)
    t = state['transitions'][row]
    return shown_name(t['when'], t['settings'])
