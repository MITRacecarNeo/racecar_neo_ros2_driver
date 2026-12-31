"""scripts/part_live.py: live readings and controls of single parts."""

import json
import math

from conftest import load_script
import pytest
from racecar_neo_ros2_driver.drive_lease import DriveLease


@pytest.fixture
def pl():
    return load_script('part_live')


class FakeNode:
    def __init__(self):
        self.open, self.pubs, self.sent = {}, {}, []

    def create_subscription(self, kind, topic, cb, qos, raw=False):
        self.open[topic] = cb
        return topic

    def destroy_subscription(self, sub):
        del self.open[sub]

    def create_publisher(self, kind, topic, qos):
        node = self

        class Pub:
            def publish(self, msg):
                node.sent.append((topic, msg))

        self.pubs[topic] = Pub()
        return self.pubs[topic]

    def destroy_publisher(self, pub):
        self.pubs = {t: p for t, p in self.pubs.items() if p is not pub}


@pytest.fixture
def clock(monkeypatch, pl):
    now = [100.0]
    monkeypatch.setattr(pl.time, 'monotonic', lambda: now[0])
    return now


@pytest.fixture
def live(pl, tmp_path, monkeypatch, clock):
    monkeypatch.setenv('RACECAR_DRIVE_LEASE_DIR', str(tmp_path))
    out = pl.PartLive(FakeNode(), start=False)
    for gate in out.gates.values():
        gate._clock = lambda: clock[0]
    out.steer = pl.SteerControl(
        out._send_steer, DriveLease('profile', 'Car Profile', tmp_path, lambda: clock[0]),
        lambda: clock[0],
    )  # fmt: skip
    return out


def raw(msg):
    from rclpy.serialization import serialize_message

    return serialize_message(msg)


class TestViews:
    def test_every_view_is_a_part_with_known_feeds(self, pl):
        parts = load_script('profile_app')
        ids = set(parts.PARTS) | {p['id'] for p in parts.NOT_IN_MODEL}
        assert set(pl.VIEWS) <= ids
        assert {f for _, feeds in pl.VIEWS.values() for f in feeds} == set(pl.FEEDS)

    def test_the_page_draws_every_view(self, pl):
        text = (pl.webui.WEB_DIR / 'part_views.js').read_text()
        for kind in {v[0] for v in pl.VIEWS.values()}:
            assert f'    {kind}(' in text or f'    {kind}: (' in text, kind

    def test_feeds_open_with_the_part_and_close_after(self, live, clock):
        live.state('imu')
        assert set(live.node.open) == {'/imu/fused', '/mag'}
        live.state('lidar')
        clock[0] += 2.0
        live.state('lidar')
        clock[0] += 2.0
        live.tick(clock[0])
        assert set(live.node.open) == {'/scan'}

    def test_history_is_sampled_and_sent_once(self, live, clock):
        from std_msgs.msg import Float32

        live.state('encoder')
        for v in (0.0, 0.5):
            live.node.open['/encoder/speed'](raw(Float32(data=v)))
            clock[0] += 0.11
            live.tick(clock[0])
        rows = live.state('encoder')['encoder']
        assert [r[1] for r in rows] == [0.0, 0.5]
        assert [r[1] for r in live.state('encoder', rows[0][0])['encoder']] == [0.5]

    def test_old_reading_is_none(self, live, clock):
        from std_msgs.msg import String

        live.state('steering_servo')
        live.node.open['/mux/state'](raw(String(data=json.dumps({'source': 'idle'}))))
        assert live.state('steering_servo')['source'] == 'idle'
        clock[0] += 2.5
        assert live.state('steering_servo')['source'] is None


class TestAttitude:
    def test_tilt_from_gravity(self, pl):
        s, c = math.sin(math.radians(30)), math.cos(math.radians(30))
        row = pl.Attitude().update(0.0, (0.0, 9.81 * s, 9.81 * c), (0.0, 0.0, 0.0))
        assert row[0] == pytest.approx(30.0) and row[1] == pytest.approx(0.0)
        assert row[3:6] == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)

    def test_gyro_turns_the_heading(self, pl):
        a = pl.Attitude()
        for i in range(101):
            row = a.update(i * 0.01, (0.0, 0.0, 9.81), (0.0, 0.0, math.radians(90)))
        assert row[2] == pytest.approx(90.0) and row[6] == pytest.approx(90.0)

    def test_upside_down_stays_upside_down(self, pl):
        a = pl.Attitude()
        for i in range(200):
            row = a.update(i * 0.01, (0.0, 0.05 * (-1) ** i, -9.81), (0.0, 0.0, 0.0))
            assert abs(row[0]) > 175.0


class TestSteering:
    def drives(self, live):
        return [m.drive for t, m in live.node.sent if t == '/drive']

    def test_speed_is_always_zero_and_right_is_negative(self, live):
        live.control('steer', 5)
        live.tick(100.0)
        (d,) = self.drives(live)
        assert d.speed == 0.0 and d.steering_angle == -1.0

    def test_straightens_and_gives_the_car_back(self, live, clock, tmp_path):
        live.control('steer', -0.5)
        live.tick(clock[0])
        assert (tmp_path / 'drive_lease.json').exists()
        live.control('steer', None)
        live.tick(clock[0])
        assert self.drives(live)[-1].steering_angle == 0.0
        assert not (tmp_path / 'drive_lease.json').exists()
        sent = len(live.node.sent)
        live.tick(clock[0])
        assert len(live.node.sent) == sent

    def test_a_lost_page_lets_go(self, live, clock):
        live.control('steer', 1.0)
        live.tick(clock[0])
        clock[0] += 0.6
        live.tick(clock[0])
        assert self.drives(live)[-1].steering_angle == 0.0
        clock[0] += 6.0
        live.tick(clock[0])
        assert '/drive' not in live.node.pubs

    def test_silent_while_another_drives(self, live, clock, tmp_path):
        other = DriveLease('webteleop', 'Web Teleop', tmp_path, lambda: clock[0])
        assert other.take()
        live.control('steer', 1.0)
        live.tick(clock[0])
        assert not self.drives(live)
        assert live.state('steering_servo')['refused'] == 'Web Teleop is driving.'

    @pytest.mark.parametrize('bad', ['left', float('nan')])
    def test_refuses_no_number(self, live, bad):
        with pytest.raises(ValueError):
            live.control('steer', bad)


class TestLights:
    def test_leds_repeat_until_the_view_closes(self, live, clock):
        live.control('leds', [[255, 0, 0]] * 84)
        for _ in range(3):
            live.tick(clock[0])
            clock[0] += 0.25
        assert [t for t, _ in live.node.sent] == ['/led/pixels'] * 3
        clock[0] += 3.0
        live.tick(clock[0])
        assert len(live.node.sent) == 3 and not live.leds.held

    def test_matrix_text_and_reset(self, live, clock):
        live.control('text', 'Hi')
        live.tick(clock[0])
        assert live.node.sent[0][0] == '/dotmatrix/text' and live.node.sent[0][1].data == 'Hi'
        live.control('pixels', None)
        clock[0] += 2.0
        live.tick(clock[0])
        assert len(live.node.sent) == 1

    def test_no_other_control(self, live):
        with pytest.raises(ValueError):
            live.control('speed', 1.0)
