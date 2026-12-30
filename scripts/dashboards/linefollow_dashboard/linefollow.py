#!/usr/bin/env python3
"""
RACECAR Neo line-follow service: HSV threshold and PD tuning, as a web dashboard.

The line follower is a visual-servo controller.

Same pattern as the wallfollow, pursuit, and smartfollow dashboards (stdlib
HTTP + rclpy) on port 8082. The controller (LineFollower in
racecar_neo_ros2_driver/behaviors.py) is the one from the oneshot lab's
hsv-p_tuner.py, with the same pipeline the student library uses:

  frame -> resize to process_width -> HSV -> inRange(low, high) -> crop area
        -> largest contour above min_area -> its center column

The center's offset from the image center is the error, normalized to -1..1
across the frame. Steering is angle_kp * error + angle_kd * (change in error),
throttle is speed reduced by speed_kp per unit of |error|. With no line in
the band the last command is held, as the lab script does.

The browser gets two views: the color frame with the crop area, the contour,
and its center drawn in, and the black-and-white mask of the whole frame so
the threshold can be judged on everything the camera sees. Every trackbar
applies live while it is dragged.

CAUTION: the RACECAR Neo mux gates /drive on the RB bumper and zeroes
output when /joy or the active source goes stale. The shipped yaml has
speed at 0.0 so the car cannot drive until the slider is raised.

Angles use the student convention (positive = right). /drive steering is
negated on publish: positive on the wire turns this car left (physically
verified on the sibling dashboards). Speed feedback comes from /odom.
"""

import json
from pathlib import Path
import sys
import threading
import time

from ackermann_msgs.msg import AckermannDriveStamped
import cv2
from nav_msgs.msg import Odometry
import numpy as np
from racecar_neo_ros2_driver import apps, behaviors, imaging
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PORT = apps.port('linefollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

PUBLISH_RATE_HZ = 15.0  # /drive rate, independent of the camera
# Overlay colors, BGR, matching the dashboard's tokens.
GOLD = (0, 215, 255)
RED = (51, 0, 255)
GRAY = (200, 200, 200)

# Tunable from the dashboard, in the order the trackbars show them.
HSV_KEYS = tuple(behaviors.HSV_MAX)
FLOAT_KEYS = ('speed', 'angle_kp', 'crop_top', 'crop_bottom', 'speed_kp', 'angle_kd')
INT_KEYS = HSV_KEYS + ('min_area',)
TUNE_KEYS = HSV_KEYS + FLOAT_KEYS + ('min_area',)

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict = {
    'found': False,
    'error': 0.0,
    'steer': 0.0,
    'speed_cmd': 0.0,
    'cx': None,
    'cy': None,
    'area': 0,
    'lost_for': None,
    'res': [0, 0],
    'proc_res': [0, 0],
    'cam_fps': 0.0,
    'proc_fps': 0.0,
    'enc_speed': 0.0,
    'hist': [],
    'marks': [],
}
_preview_color = b''
_preview_mask = b''


# Shipped defaults in linefollow.yaml; saved tuning in the car profile
# (dashboards/linefollow.yaml), loaded on top.
TUNING = labkit.Tuning(
    'linefollow',
    BASE / 'linefollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=behaviors.clean_line,
    int_keys=INT_KEYS,
)
_params = TUNING.params
LOG = labkit.RunLog('linefollow', 't,error,steer,speed_cmd,speed_ms,lost,cx,area', _marks)


class LineFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('linefollow')
        with _lock:
            cam_topic = _params['camera_topic']
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('linefollow')
        self.create_subscription(Image, cam_topic, self._image_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_profile_sensor_data)
        # /drive is published at a fixed rate whether or not frames arrive,
        # so the mux never sees a gap.
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._actuate)

        self._enc = 0.0
        self.follower = behaviors.LineFollower()
        self._last_seen: float | None = None
        self._res = (0, 0)
        self._last_proc = 0.0
        self._frame_stamps: list[float] = []
        self._proc_stamps: list[float] = []

    def _odom_cb(self, msg: Odometry) -> None:
        self._enc = msg.twist.twist.linear.x

    def _image_cb(self, msg: Image) -> None:
        now = time.monotonic()
        self._frame_stamps.append(now)
        self._frame_stamps = [t for t in self._frame_stamps if now - t < 2.0]
        if now - self._last_proc < 1.0 / behaviors.LINE_RATE_HZ:
            return
        self._last_proc = now

        arr = imaging.bgr(msg)
        if arr is None:
            return
        self._res = (arr.shape[1], arr.shape[0])
        self.process(arr)

    def process(self, frame: np.ndarray) -> None:
        """Threshold one BGR frame, update the command, and render the previews."""
        global _preview_color, _preview_mask
        with _lock:
            p = dict(_params)

        line = self.follower
        sight = line.look(frame, p)
        img, mask, contour = sight.image, sight.mask, sight.contour
        cx, cy = sight.center or (None, None)
        H, W = img.shape[:2]
        now = time.monotonic()
        if line.found:
            self._last_seen = now

        self._proc_stamps.append(now)
        self._proc_stamps = [t for t in self._proc_stamps if now - t < 2.0]
        t = labkit.now()
        lost = 0 if line.found else 1
        LOG.rows.append(
            f'{t},{line.error:.4f},{line.steer:.4f},{line.speed:.3f},'
            f'{self._enc:.3f},{lost},{"" if cx is None else cx},{sight.area:.0f}\n'
        )
        LOG.hist.append([t, round(line.error, 4), lost])

        # Previews: the color frame carries the band, the contour, and its
        # center; the mask is the whole frame so the threshold can be judged
        # on everything in view, with the band outlined.
        color = (
            img
            if int(p['preview_width']) == W
            else cv2.resize(
                img, (int(p['preview_width']), max(1, round(int(p['preview_width']) * H / W)))
            )
        )
        sx = color.shape[1] / W
        shade = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        if shade.shape[1] != color.shape[1]:
            shade = cv2.resize(
                shade, (color.shape[1], color.shape[0]), interpolation=cv2.INTER_NEAREST
            )
        for view in (color, shade):
            cv2.rectangle(
                view,
                (0, int(sight.top * sx)),
                (view.shape[1] - 1, int(sight.bottom * sx) - 1),
                GOLD,
                1,
            )
        cv2.line(color, (color.shape[1] // 2, 0), (color.shape[1] // 2, color.shape[0]), GRAY, 1)
        if contour is not None:
            cv2.drawContours(color, [(contour * sx).astype(np.int32)], -1, RED, 2)
            cv2.circle(color, (int(cx * sx), int(cy * sx)), 5, RED, -1)
            cv2.line(
                color, (color.shape[1] // 2, int(cy * sx)), (int(cx * sx), int(cy * sx)), RED, 1
            )
        quality = [cv2.IMWRITE_JPEG_QUALITY, int(p['preview_quality'])]
        with _lock:
            _preview_color = cv2.imencode('.jpg', color, quality)[1].tobytes()
            _preview_mask = cv2.imencode('.jpg', shade, quality)[1].tobytes()
            _state.update(
                {
                    'found': line.found,
                    'error': round(line.error, 4),
                    'steer': round(line.steer, 3),
                    'speed_cmd': round(line.speed, 3),
                    'cx': cx,
                    'cy': cy,
                    'area': int(sight.area),
                    'lost_for': (
                        None
                        if line.found
                        else (round(now - self._last_seen, 1) if self._last_seen else None)
                    ),
                    'res': list(self._res),
                    'proc_res': [W, H],
                    'cam_fps': round(len(self._frame_stamps) / 2.0, 1),
                    'proc_fps': round(len(self._proc_stamps) / 2.0, 1),
                    'hist': LOG.thin(),
                    'marks': list(_marks),
                }
            )

    def _actuate(self) -> None:
        if self.drive_gate.allow(self.follower.speed != 0.0):
            self._pub.publish(labkit.drive_msg(self.follower.speed, self.follower.steer))
        with _lock:
            _state['enc_speed'] = round(self._enc, 3)


class Handler(webui.AppHandler):
    def do_GET(self) -> None:
        if self.serve_asset():
            return
        if self.path == '/':
            self.page(BASE / 'linefollow.html')
        elif self.path.startswith('/frame/color') or self.path.startswith('/frame/mask'):
            with _lock:
                data = _preview_mask if '/mask' in self.path else _preview_color
            if data:
                self.send(200, data, 'image/jpeg', cache='no-store')
            else:
                self.send_error(503)
        elif self.path == '/state':
            with _lock:
                body = json.dumps({**_state, 'params': _params, 'marks': list(_marks)})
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
        else:
            self.send_error(404)
            return
        self.send(200, b'ok', 'text/plain')


def main() -> None:
    TUNING.load()
    rclpy.init()
    node = LineFollowNode()
    print(f'Line follow dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
