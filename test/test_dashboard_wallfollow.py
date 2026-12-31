"""
Scan-geometry tests for wallfollow.py.

Runs without a ROS graph or a lidar: LaserScan messages are built by hand at
the RACECAR Neo's pattern (1080 points over 360 degrees) and at the neoracer's
270 degree pattern, so the angle mapping is exercised on both.

    source /opt/ros/jazzy/setup.bash
    source /home/racecar/ros2_ws/install/setup.bash
    pytest -q
"""

import math

from conftest import load_dashboard
import pytest
from racecar_neo_ros2_driver import behaviors, frames
from sensor_msgs.msg import LaserScan

wf = load_dashboard('wallfollow')

NEO_POINTS = 1080


@pytest.fixture(autouse=True)
def shipped_mount(monkeypatch):
    """Use the shipped mount; the module read this car's profile at import."""
    monkeypatch.setattr(wf, 'LASER_YAW', math.pi)


def make_scan(points=NEO_POINTS, span_deg=360.0, fill=5.0):
    """Build a LaserScan with `points` rays evenly covering `span_deg`, centered on raw 0."""
    msg = LaserScan()
    msg.angle_min = math.radians(-span_deg / 2)
    msg.angle_max = math.radians(span_deg / 2)
    msg.angle_increment = (msg.angle_max - msg.angle_min) / (points - 1)
    msg.range_min = 0.05
    msg.range_max = 12.0
    msg.ranges = [fill] * points
    return msg


def scan_of(msg):
    return behaviors.Scan.of(msg, wf.LASER_YAW)


def student_deg(msg, i):
    """Lab angle of ray `i`, -180 to 180."""
    return frames.student_deg(msg.angle_min + i * msg.angle_increment, wf.LASER_YAW)


def place(msg, raw_deg, value):
    """Put a return of `value` at raw angle `raw_deg`."""
    i = round((math.radians(raw_deg) - msg.angle_min) / msg.angle_increment)
    msg.ranges[i % len(msg.ranges)] = value
    return i % len(msg.ranges)


def place_wedge(msg, raw_deg, half_deg, value):
    """
    Fill every ray within `half_deg` of `raw_deg` with `value`.

    A windowed mean there sees only `value`. Returns the center index.
    """
    n = len(msg.ranges)
    centre = round((math.radians(raw_deg) - msg.angle_min) / msg.angle_increment) % n
    half = round(math.radians(half_deg) / msg.angle_increment)
    for k in range(-half, half + 1):
        msg.ranges[(centre + k) % n] = value
    return centre


class TestScanPattern:
    def test_neo_scan_is_1080_points_over_360_degrees(self):
        msg = make_scan()
        assert len(msg.ranges) == 1080
        span = math.degrees(msg.angle_max - msg.angle_min)
        assert span == pytest.approx(360.0)
        assert math.degrees(msg.angle_increment) == pytest.approx(0.3336, abs=1e-3)

    def test_mount_yaw_puts_the_nose_at_the_raw_180_edge(self):
        # Measured on hardware: an object in front reports at raw 180. The
        # neoracer read 0 there, which is the whole of the difference.
        assert math.degrees(wf.LASER_YAW) == pytest.approx(180.0)


class TestAngleMapping:
    @pytest.mark.parametrize('student', [0, 15, 45, 90, 135, 180, -15, -45, -90, -135])
    def test_index_and_angle_round_trip(self, student):
        msg = make_scan()
        back = student_deg(msg, scan_of(msg).index_at(student))
        err = (back - student + 180) % 360 - 180
        assert abs(err) <= math.degrees(msg.angle_increment)

    def test_object_in_front_reads_as_zero_degrees(self):
        # The hardware case the constant exists for: raw 180 is the nose.
        msg = make_scan()
        i = place_wedge(msg, 180.0, 5.0, 1.0)
        assert student_deg(msg, i) == pytest.approx(0.0, abs=0.5)
        assert scan_of(msg).mean_at(0, 4.0) == pytest.approx(1.0, abs=0.01)

    def test_object_off_the_right_reads_as_positive(self):
        # Measured on hardware: an object off the car's right sits at raw +90.
        msg = make_scan()
        i = place_wedge(msg, 90.0, 5.0, 2.0)
        assert student_deg(msg, i) == pytest.approx(90.0, abs=0.5)
        assert scan_of(msg).mean_at(90, 4.0) == pytest.approx(2.0, abs=0.01)

    def test_left_and_right_are_not_mirrored(self):
        # A handedness flip would swap these two and steer the car into the
        # wall it is trying to hold away from.
        msg = make_scan()
        place_wedge(msg, 90.0, 5.0, 2.0)  # car's right
        place_wedge(msg, -90.0, 5.0, 3.0)  # car's left
        assert scan_of(msg).mean_at(90, 4.0) == pytest.approx(2.0, abs=0.01)
        assert scan_of(msg).mean_at(-90, 4.0) == pytest.approx(3.0, abs=0.01)

    def test_mapping_is_a_yaw_not_a_flip(self):
        # student_old = -raw; student_new = 180 - raw. The two differ by a
        # constant 180, so ordering around the circle is preserved.
        msg = make_scan()
        for raw in (-150, -90, -30, 0, 30, 90, 150):
            i = place(msg, raw, 1.0)
            old = -raw
            new = student_deg(msg, i)
            assert ((new - old) % 360) == pytest.approx(180.0, abs=0.5)


class TestOtherScanPatterns:
    def test_270_degree_scan_still_maps(self):
        # Nothing here assumes a sweep width; indices come from the message.
        msg = make_scan(points=811, span_deg=270.0)
        i = place_wedge(msg, 90.0, 5.0, 2.0)
        assert student_deg(msg, i) == pytest.approx(90.0, abs=0.5)
        assert scan_of(msg).mean_at(90, 4.0) == pytest.approx(2.0, abs=0.01)

    def test_forward_facing_lidar_needs_no_offset(self, monkeypatch):
        monkeypatch.setattr(wf, 'LASER_YAW', 0.0)
        msg = make_scan()
        i = place(msg, 0.0, 1.5)
        assert student_deg(msg, i) == pytest.approx(0.0, abs=0.5)


class TestWindowAveraging:
    def test_window_averages_over_its_cone(self):
        msg = make_scan(fill=4.0)
        for raw in (178, 179, 180, -179, -178):
            place(msg, raw, 1.0)
        # A 10 degree window at the nose spans about 30 rays, only 5 of which
        # carry the near return, so the mean sits between the two values.
        got = scan_of(msg).mean_at(0, 10.0)
        assert 1.0 < got < 4.0

    def test_no_return_reads_as_open_space_not_zero(self):
        msg = make_scan(fill=float('inf'))
        assert scan_of(msg).mean_at(0, 5.0) == msg.range_max


class TestModes:
    """Static and dynamic, chosen on the page."""

    @pytest.fixture
    def params(self, monkeypatch, tmp_path):
        monkeypatch.setattr(wf.TUNING, 'path', tmp_path / 'wallfollow.yaml')
        wf._params.clear()
        wf.TUNING.load()
        return wf._params

    def test_the_page_changes_the_mode_and_save_keeps_it(self, params):
        assert params['mode'] == 1 and params['speed'] == 0.0
        assert wf.TUNING.update({'mode': 0}) == ['mode 0']
        wf.TUNING.save()
        assert 'mode: 0 ' in wf.TUNING.path.read_text()
        params.clear()
        wf.TUNING.load()
        assert params['mode'] == 0

    @pytest.mark.parametrize(('text', 'mode'), [('dynamic', 1), ('static', 0), ('1', 1)])
    def test_older_files_spell_the_mode_out(self, params, text, mode):
        wf.TUNING.path.write_text(f'mode: {text}\n')
        wf.TUNING.load()
        assert params['mode'] == mode
        wf.TUNING.update({'mode': 1 - mode})
        wf.TUNING.save()
        wf.TUNING.load()
        assert params['mode'] == 1 - mode

    def test_static_centers_between_the_walls(self, params):
        params.update(mode=0, kp=0.5, kd=0.0)
        msg = make_scan(fill=2.5)
        place_wedge(msg, 180.0 - 55.0, 8.0, 1.0)  # the car's right wall is near
        wall = behaviors.WallFollower()
        wall.look(scan_of(msg), params, None)
        assert wall.overlay['right'] == 1.0 and wall.overlay['left'] == 2.5
        assert wall.steer == pytest.approx(-0.75)  # to the left, away from it

    def test_dynamic_takes_the_open_side(self, params):
        params.update(mode=1, kd=0.0)
        msg = make_scan(fill=0.8)
        place_wedge(msg, 180.0 - 40.0, 15.0, 6.0)  # open to the front right
        wall = behaviors.WallFollower()
        wall.look(scan_of(msg), params, None)
        assert 25 <= wall.overlay['target_deg'] <= 55 and wall.steer > 0

    def test_a_mode_change_does_not_jerk_the_wheels(self, params):
        params.update(mode=0, kp=0.0, kd=4.0)
        msg = make_scan(fill=2.5)
        place_wedge(msg, 180.0 - 55.0, 8.0, 1.0)
        wall = behaviors.WallFollower()
        for _ in range(2):
            wall.look(scan_of(msg), params, None)
        params['mode'] = 1
        wall.look(scan_of(msg), params, None)
        assert wall.steer == 0.0


def test_state_has_every_list_the_page_draws_before_the_first_scan():
    assert {'scan', 'hist', 'marks'} <= set(wf._state)
