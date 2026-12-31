"""Tests for scripts/bag_plots.py: which charts a bag offers, and the values they show."""

import math
from types import SimpleNamespace as NS

from conftest import load_script
import numpy as np
import pytest

bp = load_script('bag_plots')

BODY = (0.2875, -0.0597, 0.1045, -0.1045)
LASER = (0.238, 0.0, math.pi)


def signals(table=None):
    return bp.Signals(LASER, BODY, table, lambda c: 2.0 * c)


def drive(speed, steer=0.0):
    return NS(drive=NS(speed=speed, steering_angle=steer))


def imu(accel=(0.0, 0.0, 9.81), gyro=(0.0, 0.0, 0.0)):
    return NS(
        linear_acceleration=NS(x=accel[0], y=accel[1], z=accel[2]),
        angular_velocity=NS(x=gyro[0], y=gyro[1], z=gyro[2]),
    )


def pose(x, y, yaw=0.0, var=0.0, yaw_var=0.0):
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = var, var, yaw_var
    q = NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y), orientation=q), covariance=cov))


def plan(points):
    return NS(poses=[NS(pose=NS(position=NS(x=x, y=y))) for x, y in points])


class TestChoice:
    def test_only_charts_with_every_topic_are_offered(self):
        counts = {'/battery/voltage': 5, '/battery/current': 0, '/scan': 3}
        series = {k: np.ones((2, 2)) for k in bp.LINES}
        assert [p['id'] for p in bp.available(counts, series)] == ['obstacle']

    def test_the_first_recorded_choice_is_read(self):
        vibration = next(p for p in bp.PLOTS if p.key == 'vibration')
        assert bp.reads(vibration, {'/imu/fused': 1}) == ['/imu/fused']
        assert bp.reads(vibration, {'/imu/fused': 1, '/imu/lsm9ds1/raw': 1}) == [
            '/imu/lsm9ds1/raw'
        ]

    def test_a_chart_without_values_is_left_out(self):
        assert bp.available({'/scan': 3}, {}) == []

    def test_ids_and_line_keys_are_unique(self):
        assert len({p.key for p in bp.PLOTS}) == len(bp.PLOTS)
        keys = [line.key for p in bp.PLOTS for line in p.lines]
        assert len(set(keys)) == len(keys)


class TestValues:
    def test_speed_error_uses_the_target_in_meters_per_second(self):
        s = signals()
        for k in range(20):
            s.add('/motor', drive(0.5), k * 0.1)
            s.add('/encoder/speed', NS(data=0.8), k * 0.1)
        s.add('/encoder/speed', NS(data=0.8), 9.0)  # the last command is long gone
        out = s.series()
        assert out['cmd_speed'][0, 1] == pytest.approx(1.0)
        assert out['speed_error'][:, 1] == pytest.approx(0.2)
        assert out['speed_error'][-1, 0] < 3.0

    def test_steering_compares_curvatures(self):
        s = signals(NS(curvature_for=lambda a, reverse=False: 2.0 * a))
        for k in range(100):
            t = k * 0.02
            s.add('/mux_out', drive(0.5, 0.25), t)
            s.add('/encoder/speed', NS(data=0.8), t)
            s.add('/imu/fused', imu(gyro=(0.0, 0.0, 0.4)), t)
        out = s.series()
        assert out['cmd_curvature'][:, 1] == pytest.approx(0.5)
        assert out['curvature'][:, 1] == pytest.approx(0.5)

    def test_tilt_comes_from_gravity(self):
        s = signals()
        a = math.radians(10)
        for k in range(200):
            s.add('/imu/fused', imu((-9.81 * math.sin(a), 0.0, 9.81 * math.cos(a))), k * 0.01)
        out = s.series()
        assert out['pitch'][:, 1] == pytest.approx(10.0, abs=0.01)
        assert out['roll'][:, 1] == pytest.approx(0.0, abs=0.01)

    def test_vibration_leaves_gravity_out(self):
        still, rough = signals(), signals()
        for k in range(200):
            still.add('/imu/lsm9ds1/raw', imu(), k * 0.01)
            rough.add('/imu/lsm9ds1/raw', imu((0, 0, 9.81 + (1 if k % 2 else -1))), k * 0.01)
        assert still.series()['vibration'][:, 1] == pytest.approx(0.0, abs=1e-6)
        assert rough.series()['vibration'][:, 1] == pytest.approx(1.0)

    @pytest.mark.parametrize('turn', [0.0, 0.8])
    @pytest.mark.parametrize('grip, slip', [(1.0, 0.0), (0.75, 25.0)])
    def test_slip_straight_and_in_a_turn(self, turn, grip, slip):
        s = signals()
        x = y = yaw = 0.0
        for k in range(1000):
            t = k * 0.01
            s.add('/encoder/speed', NS(data=1.0), t)
            s.add('/imu/fused', imu(gyro=(0.0, 0.0, turn)), t)
            if k % 5 == 0:
                s.add('/autonomy/pose', pose(x, y, yaw), t)
            x += grip * math.cos(yaw) * 0.01
            y += grip * math.sin(yaw) * 0.01
            yaw += turn * 0.01
        out = s.series()
        assert np.median(out['slip'][:, 1]) == pytest.approx(slip, abs=1.0)
        assert np.median(out['yaw_rate_pose'][:, 1]) == pytest.approx(math.degrees(turn), abs=0.5)

    def test_energy_adds_up(self):
        s = signals()
        for k in range(3601):
            s.add('/battery/voltage', NS(data=8.0), float(k))
            s.add('/battery/current', NS(data=2.0), float(k))
        out = s.series()
        assert out['watts'][:, 1] == pytest.approx(16.0)
        assert out['watt_hours'][-1, 1] == pytest.approx(16.0, rel=1e-3)

    def test_localization_spread(self):
        s = signals()
        s.add('/autonomy/pose', pose(0, 0, var=0.02, yaw_var=0.01), 0.0)
        out = s.series()
        assert out['pose_sd'][0, 1] == pytest.approx(0.2)
        assert out['yaw_sd'][0, 1] == pytest.approx(math.degrees(0.1))

    def test_path_error_ignores_previews_and_old_plans(self):
        s = signals()
        for k in range(100):
            s.add('/autonomy/pose', pose(k * 0.1, 0.2), k * 0.1)
        s.add('/plan', plan([(0.0, 0.0), (10.0, 0.0)]), 0.0)
        s.add('/plan', plan([(8.0, 9.0), (9.0, 9.0)]), 0.5)  # a later leg's preview
        out = s.series()['path_error']
        assert out[:, 1] == pytest.approx(0.2)
        assert out[-1, 0] <= bp.PLAN_STALE_SEC

    def test_clearance_is_from_the_body_and_skips_the_car(self):
        # The lidar faces backward: beam 0 is behind the car, beam 2 ahead.
        msg = NS(angle_min=0.0, angle_increment=math.pi / 2, range_min=0.05, range_max=12.0,
                 ranges=[0.27, math.inf, 1.0, 13.0])  # fmt: skip
        s = signals()
        s.add('/scan', msg, 0.0)
        out = s.series()
        ahead = 1.0 + LASER[0] - BODY[0]
        assert out['near'][0, 1] == pytest.approx(ahead)
        assert out['near_front'][0, 1] == pytest.approx(ahead)


class TestThin:
    def test_averages_into_slices(self):
        pts = np.array([[t / 10, float(t)] for t in range(10_000)])
        out = bp.thin(pts, 100)
        assert len(out) == 100 and out[0][1] == pytest.approx(49.5)

    def test_a_close_call_survives(self):
        pts = np.array([[float(t), 5.0] for t in range(10_000)])
        pts[4321, 1] = 0.1
        assert min(v for _, v in bp.thin(pts, 100, 'min')) == 0.1
