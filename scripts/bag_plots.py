"""
The charts Data Review draws from a recording: what each reads, and the math.

PLOTS declares every chart: its title, the topics it needs, and its lines.
`needs` is a list of choices; a chart is offered only when the bag has
messages on at least one topic of every choice, and it reads the first such
topic. Signals collects the raw signals while a bag is read once, and
`series()` returns every line at full rate as [t, value] arrays, t in seconds
from the bag's start.

No ROS imports: messages arrive already deserialized.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import Any

import numpy as np

RAW_IMU = ('/imu/lsm9ds1/raw', '/imu/lsm9ds1', '/imu/fused')
POSE = ('/autonomy/pose', '/amcl_pose')
# /motor is the command after the throttle caps; steering is read before its trim is added.
COMMAND = ('/motor', '/mux_out', '/drive')
STEERING = ('/mux_out', '/drive')
MEASURED = ('/encoder/speed', '/odom')

COMMAND_HOLD_SEC = 0.5  # a command older than this no longer stands
# Between lidar corrections (about 0.3 s apart) the localized pose is carried by the wheels,
# so the two are compared over a window that holds several.
GROUND_WINDOW_SEC = 2.0
SLIP_MIN_MPS = 0.2  # below it a slip ratio is noise
CURVATURE_MIN_MPS = 0.3
SMOOTH_SEC = 0.25
TILT_TAU_SEC = 1.0  # the gyro carries the tilt over times shorter than this
PLAN_START_M = 0.5  # a plan starting farther from the car is a preview of a later leg
BODY_MARGIN_M = 0.03
VIBRATION_WINDOW_SEC = 0.5
PLAN_STALE_SEC = 3.0  # Nav2 plans about once a second while driving
FRONT_HALF_DEG = 30.0

# The IMU body: seconds, degrees, the car's own acceleration (gravity taken out) and turn rate.
BODY_COLUMNS = ('t', 'roll', 'pitch', 'yaw', 'ax', 'ay', 'az', 'turn')
BODY_HZ = 20.0
BODY_ROWS = 6000
GRAVITY = 9.81


@dataclass(frozen=True)
class Line:
    key: str
    name: str
    unit: str
    style: str = 'a'  # charts.js line style
    axis: str = 'l'
    digits: int = 2
    keep: str = 'mean'  # what a slice of samples keeps when thinned: mean or min


@dataclass(frozen=True)
class Plot:
    key: str
    title: str
    needs: tuple[tuple[str, ...], ...]
    lines: tuple[Line, ...]


PLOTS = (
    Plot('speed', 'Speed tracking', (COMMAND, MEASURED), (
        Line('cmd_speed', 'Target', 'm/s'),
        Line('speed', 'Encoder', 'm/s', 'b'),
        Line('speed_odom', 'Odometry', 'm/s', 'c'),
    )),
    Plot('speed_error', 'Speed error', (COMMAND, MEASURED), (
        Line('speed_error', 'Target minus measured', 'm/s'),
    )),
    Plot('steering', 'Steering response', (STEERING, MEASURED, ('/imu/fused',)), (
        Line('cmd_curvature', 'Commanded', '1/m'),
        Line('curvature', 'Achieved', '1/m', 'b'),
    )),
    Plot('yaw_rate', 'Yaw rate', (('/imu/fused',), POSE), (
        Line('yaw_rate_imu', 'Gyro', '\u00b0/s', digits=1),
        Line('yaw_rate_pose', 'Localization', '\u00b0/s', 'b', digits=1),
    )),
    Plot('slip', 'Wheel slip', (('/encoder/speed',), ('/imu/fused',), POSE), (
        Line('wheel_speed', 'Wheel', 'm/s'),
        Line('ground_speed', 'Ground', 'm/s', 'b'),
        Line('slip', 'Slip', '%', 'c', 'r', 0),
    )),
    Plot('vibration', 'Vibration', (RAW_IMU,), (
        Line('vibration', 'Acceleration RMS', 'm/s\u00b2'),
    )),
    Plot('tilt', 'Tilt', (('/imu/fused',),), (
        Line('roll', 'Roll', '\u00b0', digits=1),
        Line('pitch', 'Pitch', '\u00b0', 'b', digits=1),
    )),
    Plot('battery', 'Battery', (('/battery/voltage',), ('/battery/current',)), (
        Line('volts', 'Voltage', 'V'),
        Line('amps', 'Current', 'A', 'b', 'r', 1),
    )),
    Plot('energy', 'Power and energy', (('/battery/voltage',), ('/battery/current',)), (
        Line('watts', 'Power', 'W', digits=1),
        Line('watt_hours', 'Energy', 'Wh', 'b', 'r', 3),
    )),
    Plot('confidence', 'Localization confidence', (POSE,), (
        Line('pose_sd', 'Position spread', 'm', digits=3),
        Line('yaw_sd', 'Heading spread', '\u00b0', 'b', 'r', 1),
    )),
    Plot('tracking', 'Path tracking error', (('/plan',), ('/autonomy/pose',)), (
        Line('path_error', 'Distance to path', 'm', digits=3),
    )),
    Plot('obstacle', 'Obstacle clearance', (('/scan',),), (
        Line('near', 'Any direction', 'm', keep='min'),
        Line('near_front', 'Front', 'm', 'b', keep='min'),
    )),
)  # fmt: skip

# Every topic a chart may read.
TOPICS = tuple(dict.fromkeys(t for p in PLOTS for choice in p.needs for t in choice))
LINES = {line.key: line for p in PLOTS for line in p.lines}


def reads(plot: Plot, counts: Mapping[str, int]) -> list[str] | None:
    """Return the topics the chart reads in a bag with these message counts, None if it cannot."""
    out = []
    for choice in plot.needs:
        found = next((t for t in choice if counts.get(t, 0) > 0), None)
        if found is None:
            return None
        out.append(found)
    return out


def available(counts: Mapping[str, int], series: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Return the charts this bag can show, with their topics and the lines that hold data."""
    out = []
    for plot in PLOTS:
        topics = reads(plot, counts)
        lines = [line for line in plot.lines if len(series.get(line.key, ()))]
        if topics is None or not lines:
            continue
        if any(line.key == 'speed_odom' for line in lines) and '/odom' not in topics:
            topics = [*topics, '/odom']
        out.append({
            'id': plot.key,
            'title': plot.title,
            'topics': topics,
            'lines': [{'key': n.key, 'name': n.name, 'unit': n.unit, 'style': n.style,
                       'axis': n.axis, 'digits': n.digits} for n in lines],
        })  # fmt: skip
    return out


def thin(points: np.ndarray, limit: int, keep: str = 'mean') -> list[list[float]]:
    """Reduce an [n, 2] series to at most `limit` points, one per equal time slice."""
    if len(points) <= limit:
        return [[round(float(t), 3), round(float(v), 4)] for t, v in points]
    t, v = points[:, 0], points[:, 1]
    width = (t[-1] - t[0]) / limit or 1.0
    slot = np.minimum(((t - t[0]) / width).astype(int), limit - 1)
    starts = np.flatnonzero(np.r_[True, slot[1:] != slot[:-1]])
    size = np.diff(np.r_[starts, len(t)])
    ts = np.add.reduceat(t, starts) / size
    vs = np.minimum.reduceat(v, starts) if keep == 'min' else np.add.reduceat(v, starts) / size
    return [[round(float(a), 3), round(float(b), 4)] for a, b in zip(ts, vs, strict=True)]


def _yaw(q: Any) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def smooth(t: np.ndarray, v: np.ndarray, window: float = SMOOTH_SEC) -> np.ndarray:
    """Return the mean of v over `window` seconds around each time."""
    total = np.r_[0.0, np.cumsum(v)]
    lo = np.searchsorted(t, t - window / 2, side='left')
    hi = np.searchsorted(t, t + window / 2, side='right')
    return (total[hi] - total[lo]) / (hi - lo)


def tilt(imu: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return roll and pitch (deg): gravity from the accelerometer, quick changes from the gyro."""
    t = imu[:, 0]
    level = np.column_stack([
        np.arctan2(imu[:, 2], imu[:, 3]),
        np.arctan2(-imu[:, 1], np.hypot(imu[:, 2], imu[:, 3])),
    ])  # fmt: skip
    dt = np.clip(np.diff(t, prepend=t[0]), 0.0, TILT_TAU_SEC)
    keep = TILT_TAU_SEC / (TILT_TAU_SEC + dt)
    out = np.empty_like(level)
    now = level[: max(1, int(np.searchsorted(t, t[0] + SMOOTH_SEC)))].mean(axis=0)
    for i in range(len(t)):
        now = keep[i] * (now + imu[i, 4:6] * dt[i]) + (1.0 - keep[i]) * level[i]
        out[i] = now
    return np.degrees(out[:, 0]), np.degrees(out[:, 1])


def held(times: np.ndarray, values: np.ndarray, at: np.ndarray, max_age: float) -> np.ndarray:
    """Return the last value at or before each time in `at`; NaN when older than max_age."""
    if not len(times):
        return np.full(len(at), np.nan)
    i = np.searchsorted(times, at, side='right') - 1
    out = np.where(i >= 0, values[np.maximum(i, 0)], np.nan)
    out[(i < 0) | (at - times[np.maximum(i, 0)] > max_age)] = np.nan
    return out


def path_distance(x: float, y: float, path: np.ndarray) -> float:
    """Return the distance from a point to a polyline of [x, y] rows."""
    if len(path) == 1:
        return float(math.hypot(x - path[0, 0], y - path[0, 1]))
    a, d = path[:-1], np.diff(path, axis=0)
    p = np.array([x, y])
    length2 = np.maximum((d * d).sum(axis=1), 1e-12)
    f = np.clip(((p - a) * d).sum(axis=1) / length2, 0.0, 1.0)
    return float(np.sqrt((((a + f[:, None] * d) - p) ** 2).sum(axis=1)).min())


class Signals:
    """The raw signals of one bag, and the chart lines computed from them."""

    def __init__(
        self, laser: Sequence[float], body: Sequence[float], table: Any, target: Any
    ) -> None:
        self.laser = laser  # x, y (m) and yaw (rad) of the lidar in base_link
        self.body = body  # front, rear, left, right of the car in base_link, m
        self.table = table  # steering.SteeringTable, or None without a calibration
        self.target = target  # nav.SpeedMap.speed_of: the m/s the firmware holds for a command
        self.raw: dict[str, list[tuple[float, ...]]] = {}
        self.plans: list[tuple[float, np.ndarray]] = []

    def add(self, topic: str, msg: Any, t: float) -> None:
        """Take one message, `t` seconds after the bag's start."""
        put = self.raw.setdefault(topic, []).append
        if topic in COMMAND:
            put((t, self.target(msg.drive.speed), msg.drive.steering_angle))
        elif topic in ('/encoder/speed', '/battery/voltage', '/battery/current'):
            put((t, msg.data))
        elif topic == '/odom':
            put((t, msg.twist.twist.linear.x))
        elif topic in RAW_IMU:
            a = msg.linear_acceleration
            row = (t, a.x, a.y, a.z)
            if topic == '/imu/fused':
                w = msg.angular_velocity
                row += (w.x, w.y, w.z)
            put(row)
        elif topic in POSE:
            p, c = msg.pose.pose.position, msg.pose.covariance
            put((t, p.x, p.y, c[0], c[7], c[35], _yaw(msg.pose.pose.orientation)))
        elif topic == '/plan':
            xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
            if len(xy):
                self.plans.append((t, xy))
        elif topic == '/scan':
            near = self._nearest(msg)
            if near is not None:
                put((t, *near))

    def _nearest(self, msg: Any) -> tuple[float, float] | None:
        """Return the gap from the car's body to the nearest return: anywhere, and ahead."""
        r = np.asarray(msg.ranges, dtype=float)
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        angle = msg.angle_min + msg.angle_increment * np.arange(len(r)) + self.laser[2]
        r, angle = r[ok], angle[ok]
        x, y = self.laser[0] + r * np.cos(angle), self.laser[1] + r * np.sin(angle)
        front, rear, left, right = self.body
        gap = np.hypot(np.maximum(np.maximum(rear - x, x - front), 0.0),
                       np.maximum(np.maximum(right - y, y - left), 0.0))  # fmt: skip
        seen = gap > BODY_MARGIN_M  # the lidar also sees parts of the car
        if not seen.any():
            return None
        ahead = seen & (x > front) & (np.abs(np.arctan2(y, x - self.laser[0]))
                                      <= math.radians(FRONT_HALF_DEG))  # fmt: skip
        return float(gap[seen].min()), float(gap[ahead].min()) if ahead.any() else math.nan

    def _first(self, topics: Sequence[str]) -> np.ndarray | None:
        topic = next((t for t in topics if self.raw.get(t)), None)
        return None if topic is None else np.array(self.raw[topic], dtype=float)

    def series(self) -> dict[str, np.ndarray]:
        """Return every chart line that has data, as [n, 2] arrays of time and value."""
        out: dict[str, np.ndarray] = {}

        def put(key: str, t: np.ndarray, v: np.ndarray) -> None:
            ok = np.isfinite(v)
            if ok.any():
                out[key] = np.column_stack([t[ok], v[ok]])

        command, steer = self._first(COMMAND), self._first(STEERING)
        wheel, measured = self._first(('/encoder/speed',)), self._first(MEASURED)
        odom, imu = self._first(('/odom',)), self._first(('/imu/fused',))
        pose = self._first(POSE)
        if command is not None:
            put('cmd_speed', command[:, 0], command[:, 1])
        if wheel is not None:
            put('speed', wheel[:, 0], wheel[:, 1])
        if odom is not None:
            put('speed_odom', odom[:, 0], odom[:, 1])
        if command is not None and measured is not None:
            stood = held(command[:, 0], command[:, 1], measured[:, 0], COMMAND_HOLD_SEC)
            put('speed_error', measured[:, 0], stood - measured[:, 1])
        if steer is not None and self.table is not None:
            put('cmd_curvature', steer[:, 0], np.array(
                [self.table.curvature_for(a, reverse=v < 0) for v, a in steer[:, 1:3]]
            ))  # fmt: skip
        if imu is not None:
            roll, pitch = tilt(imu)
            put('roll', imu[:, 0], roll)
            put('pitch', imu[:, 0], pitch)
            put('yaw_rate_imu', imu[:, 0], np.degrees(smooth(imu[:, 0], imu[:, 6])))
            if measured is not None:
                v = np.interp(imu[:, 0], measured[:, 0], smooth(measured[:, 0], measured[:, 1]))
                moving = np.abs(v) >= CURVATURE_MIN_MPS
                turn = smooth(imu[:, 0], imu[:, 6])
                put('curvature', imu[moving, 0], turn[moving] / v[moving])
        accel = self._first(RAW_IMU)
        if accel is not None:
            put('vibration', *self._vibration(accel))

        volts, amps = self._first(('/battery/voltage',)), self._first(('/battery/current',))
        if volts is not None:
            put('volts', volts[:, 0], volts[:, 1])
        if amps is not None:
            put('amps', amps[:, 0], amps[:, 1])
        if volts is not None and amps is not None:
            watts = held(volts[:, 0], volts[:, 1], amps[:, 0], 1.0) * amps[:, 1]
            put('watts', amps[:, 0], watts)
            step = np.minimum(np.diff(amps[:, 0], prepend=amps[0, 0]), 1.0)
            put('watt_hours', amps[:, 0], np.cumsum(np.nan_to_num(watts) * step) / 3600.0)

        if pose is not None:
            put('pose_sd', pose[:, 0], np.sqrt(np.maximum(pose[:, 3] + pose[:, 4], 0.0)))
            put('yaw_sd', pose[:, 0], np.degrees(np.sqrt(np.maximum(pose[:, 5], 0.0))))
            self._yaw_rate(put, pose)
            if wheel is not None and imu is not None:
                self._slip(put, wheel, imu, pose)
        track = self._first(('/autonomy/pose',))
        if track is not None and self.plans:
            put('path_error', track[:, 0], self._path_error(track))
        scan = self._first(('/scan',))
        if scan is not None:
            put('near', scan[:, 0], scan[:, 1])
            put('near_front', scan[:, 0], scan[:, 2])
        return out

    def attitude(self) -> dict[str, np.ndarray]:
        """Return {'body': rows of BODY_COLUMNS} from the fused IMU, {} without one."""
        imu, pose = self._first(('/imu/fused',)), self._first(POSE)
        if imu is None:
            return {}
        t = imu[:, 0]
        roll, pitch = tilt(imu)
        if pose is not None:
            yaw = np.interp(t, pose[:, 0], np.unwrap(pose[:, 6]))
        else:  # no compass: the heading counts from the start
            yaw = np.cumsum(imu[:, 6] * np.minimum(np.diff(t, prepend=t[0]), 0.5))
        r, p = np.radians(roll), np.radians(pitch)
        pull = GRAVITY * np.column_stack(
            [-np.sin(p), np.sin(r) * np.cos(p), np.cos(r) * np.cos(p)]
        )
        rows = np.column_stack(
            [t, roll, pitch, np.degrees(yaw), imu[:, 1:4] - pull, np.degrees(imu[:, 6])]
        )
        width = max(1.0 / BODY_HZ, (t[-1] - t[0]) / BODY_ROWS)
        slot = ((t - t[0]) // width).astype(int)
        starts = np.flatnonzero(np.r_[True, slot[1:] != slot[:-1]])
        size = np.diff(np.r_[starts, len(t)])
        return {'body': np.add.reduceat(rows, starts, axis=0) / size[:, None]}

    @staticmethod
    def _vibration(accel: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """RMS of the acceleration about its mean, which holds gravity, per window."""
        slot = (accel[:, 0] // VIBRATION_WINDOW_SEC).astype(int)
        ts, vs = [], []
        for k in np.unique(slot):
            a = accel[slot == k, 1:4]
            if len(a) < 5:
                continue
            ts.append((k + 0.5) * VIBRATION_WINDOW_SEC)
            vs.append(math.sqrt(float(((a - a.mean(axis=0)) ** 2).sum(axis=1).mean())))
        return np.array(ts), np.array(vs)

    @staticmethod
    def _back(t: np.ndarray, window: float) -> tuple[np.ndarray, np.ndarray]:
        """Return the samples that have one about `window` seconds earlier, and those."""
        back = np.searchsorted(t, t - window, side='left')
        now = np.flatnonzero(t - t[back] >= 0.75 * window)
        return now, back[now]

    def _yaw_rate(self, put: Any, pose: np.ndarray) -> None:
        t, yaw = pose[:, 0], np.unwrap(pose[:, 6])
        now, back = self._back(t, GROUND_WINDOW_SEC / 2)
        rate = (yaw[now] - yaw[back]) / (t[now] - t[back])
        put('yaw_rate_pose', (t[now] + t[back]) / 2, np.degrees(rate))

    def _slip(self, put: Any, wheel: np.ndarray, imu: np.ndarray, pose: np.ndarray) -> None:
        """Compare how far the wheels and gyro say the car got with how far localization does."""
        t = wheel[:, 0]
        dt = np.minimum(np.diff(t, prepend=t[0]), 0.5)
        yaw = np.cumsum(np.interp(t, imu[:, 0], imu[:, 6]) * dt)
        x, y = np.cumsum(wheel[:, 1] * np.cos(yaw) * dt), np.cumsum(wheel[:, 1] * np.sin(yaw) * dt)
        tp = pose[:, 0]
        now, back = self._back(tp, GROUND_WINDOW_SEC)
        span = tp[now] - tp[back]
        ground = np.hypot(pose[now, 1] - pose[back, 1], pose[now, 2] - pose[back, 2]) / span
        gone = [np.interp(tp[now], t, k) - np.interp(tp[back], t, k) for k in (x, y)]
        rolled = np.hypot(*gone) / span
        mid = (tp[now] + tp[back]) / 2
        put('wheel_speed', mid, rolled)
        put('ground_speed', mid, ground)
        ratio = np.full(len(mid), np.nan)
        fast = rolled >= SLIP_MIN_MPS
        ratio[fast] = 100.0 * (rolled[fast] - ground[fast]) / rolled[fast]
        put('slip', mid, np.clip(ratio, -100.0, 100.0))

    def _path_error(self, track: np.ndarray) -> np.ndarray:
        out = np.full(len(track), np.nan)
        near = []
        for t, xy in self.plans:
            x, y = (float(np.interp(t, track[:, 0], track[:, k])) for k in (1, 2))
            if math.hypot(xy[0, 0] - x, xy[0, 1] - y) <= PLAN_START_M:
                near.append((t, xy))
        if not near:
            return out
        times = np.array([t for t, _ in near])
        for i, (t, x, y) in enumerate(track[:, :3]):
            k = int(np.searchsorted(times, t, side='right')) - 1
            if k >= 0 and t - times[k] <= PLAN_STALE_SEC:
                out[i] = path_distance(x, y, near[k][1])
        return out
