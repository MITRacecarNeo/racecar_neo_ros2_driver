#!/usr/bin/env python3
"""
RACECAR Neo wall-follow service: /scan -> PD steering -> /drive + web dashboard.

Same pattern as the driver's dashboard.py (stdlib HTTP + rclpy) on port 8083.
CAUTION: the RACECAR Neo mux gates /drive on the RB bumper and
zeroes output when /joy or the active source goes stale. The shipped yaml has
speed 0.0 so the car cannot drive until the slider is raised.

The controller is WallFollower in racecar_neo_ros2_driver/behaviors.py, in one
of two modes, chosen on the page:
  static:  mirrored side windows at look_angle. Error = right - left meters.
           Setpoint 0 keeps the car centered between the walls.
  dynamic: steer toward the most open heading in a front arc, with obstacles
           inflated by the car's half-width. side_weight biases one side.

Angles use the lab convention (0 = nose, positive = right), turned from raw
scan angles by the car's calibrated lidar yaw; see LASER_YAW. /drive steering
is negated on publish: positive on the wire turns this car left (physically
verified; the car steered mirrored without the negation). Speed feedback comes
from /odom.
"""

import json
from pathlib import Path
import sys
import threading
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from racecar_neo_ros2_driver import apps, behaviors, frames
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PORT = apps.port('wallfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

ODOM_STALE_SEC = 0.5

# The lidar's yaw in base_link from the car's frames (config/frames.yaml, with
# the car profile's calibrated value on top): about 180 degrees on the RACECAR
# Neo, whose RPLIDAR faces aft. Lab angles are 0 at the nose and positive to
# the car's right (frames.student_deg); nothing here assumes a sweep width.
LASER_YAW = frames.laser_mount()[2]

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict = {'scan': [], 'hist': [], 'overlay': {}, 'enc_speed': 0.0, 'marks': []}


TUNE_KEYS = (
    'speed',
    'kp',
    'kd',
    'speed_kp',
    'speed_kd',
    'window',
    'lookahead',
    'look_angle',
    'width',
    'side_weight',
    'mode',
)


# Shipped defaults in wallfollow.yaml; saved tuning in the car profile
# (dashboards/wallfollow.yaml), loaded on top.
TUNING = labkit.Tuning(
    'wallfollow',
    BASE / 'wallfollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=behaviors.clean_wall,
    int_keys=('mode',),
)
_params = TUNING.params
LOG = labkit.RunLog('wallfollow', 't,error,steer,speed_cmd,speed_ms', _marks, maxlen=600)


class WallFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('wallfollow')
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('wallfollow')
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_profile_sensor_data)
        self.follower = behaviors.WallFollower()
        self._enc = 0.0
        self._enc_stamp = 0.0

    def _odom_cb(self, msg: Odometry) -> None:
        self._enc = msg.twist.twist.linear.x
        self._enc_stamp = time.monotonic()

    def _scan_cb(self, msg: LaserScan) -> None:
        with _lock:
            p = dict(_params)
        fresh = time.monotonic() - self._enc_stamp <= ODOM_STALE_SEC
        wall = self.follower
        wall.look(behaviors.Scan.of(msg, LASER_YAW), p, self._enc if fresh else None)
        if self.drive_gate.allow(wall.speed != 0.0):
            self._pub.publish(labkit.drive_msg(wall.speed, wall.steer))

        t = labkit.now()
        LOG.rows.append(
            f'{t},{wall.error:.4f},{wall.steer:.4f},{wall.speed:.3f},{self._enc:.3f}\n'
        )
        LOG.hist.append([t, round(wall.error, 4)])
        scan = frames.student_scan(msg, LASER_YAW)
        with _lock:
            _state.update(
                {
                    'scan': scan,
                    'overlay': wall.overlay,
                    'hist': list(LOG.hist),
                    'marks': list(_marks),
                    'enc_speed': round(self._enc, 3),
                }
            )


class Handler(webui.AppHandler):
    def do_GET(self) -> None:
        if self.serve_asset():
            return
        if self.path == '/':
            self.page(BASE / 'wallfollow.html')
        elif self.path == '/state':
            with _lock:
                body = json.dumps({**_state, 'params': _params})
            self.send(200, body.encode(), 'application/json')
        elif not LOG.get(self):
            self.send_error(404)

    def do_POST(self) -> None:
        if self.refuse_cross_site():
            return
        if self.path == '/params':
            TUNING.update(self.read_json())
        elif LOG.post(self):
            return
        elif self.path == '/save':
            TUNING.save()
        elif self.path == '/load':
            TUNING.load()
        elif self.path == '/reset':
            TUNING.reset()
        else:
            self.send_error(404)
            return
        self.send(200, b'ok', 'text/plain')


def main() -> None:
    TUNING.load()
    rclpy.init()
    node = WallFollowNode()
    print(f'Wall-follow dashboard on http://0.0.0.0:{PORT} (mode={_params["mode"]})')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
