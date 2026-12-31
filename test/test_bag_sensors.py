"""Tests for scripts/bag_sensors.py: sensor frames at a moment, on a real bag."""

import math
import struct
from types import SimpleNamespace

from conftest import load_script
import numpy as np
import pytest

rosbag2_py = pytest.importorskip('rosbag2_py')
load_script('racecar_log')  # bag_sensors imports it by name
br = load_script('bag_review')
bs = load_script('bag_sensors')

T0 = 1_796_800_000 * 10**9
COLOR = '/camera/color/image_raw/compressed'
KINDS = {
    COLOR: 'sensor_msgs/msg/CompressedImage',
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/imu/fused': 'sensor_msgs/msg/Imu',
}


def jpeg(value):
    import cv2

    return cv2.imencode('.jpg', np.full((48, 64, 3), value, np.uint8))[1].tobytes()


def write_bag(path, frames=15):
    """Write a frame of each sensor every 0.2 s; the color frame's gray level is 10 per frame."""
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CompressedImage, Imu, LaserScan

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))  # fmt: skip
    for name, kind in KINDS.items():
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=name, type=kind, serialization_format='cdr'))  # fmt: skip
    for k in range(frames):
        t = T0 + k * 200_000_000
        color = CompressedImage(format='jpeg', data=jpeg(10 * k))
        scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi / 50, range_min=0.1,
                         range_max=10.0, ranges=[2.0] * 100)  # fmt: skip
        imu = Imu()
        imu.linear_acceleration.z = 9.81
        for name, msg in ((COLOR, color), ('/scan', scan), ('/imu/fused', imu)):
            writer.write(name, serialize_message(msg), t)
    writer.close()
    return path


@pytest.fixture
def bag(tmp_path):
    return write_bag(tmp_path / '20261215_100000_run')


def gray(frame):
    import cv2

    img = cv2.imdecode(np.frombuffer(bs.color_jpeg(bs.message(frame)), np.uint8), 1)
    return round(float(img.mean()) / 10)


class TestFrames:
    def test_any_order_gives_the_frame_of_the_moment(self, bag):
        frames = bs.Frames()
        for t, k in ((1.0, 5), (1.21, 6), (1.3, 6), (2.0, 10), (0.4, 2), (2.79, 13), (9.0, 14)):
            frame = frames.at(bag, COLOR, t)
            assert gray(frame) == k, t
            assert frame.t == pytest.approx(0.2 * k)
            assert frame.next_t == (pytest.approx(0.2 * (k + 1)) if k < 14 else None)

    def test_nothing_before_the_first_or_without_the_topic(self, bag):
        frames = bs.Frames()
        assert frames.at(bag, COLOR, -0.1) is None
        assert frames.at(bag, '/camera/depth', 1.0) is None

    def test_few_readers_stay_open(self, bag):
        frames = bs.Frames(limit=2)
        for topic in KINDS:
            frames.at(bag, topic, 1.0)
        assert len(frames._open) == 2
        frames.forget(bag)
        assert not frames._open


def test_topic_of():
    assert bs.topic_of('color', {'/camera/color': 3, COLOR: 0}) == '/camera/color'
    assert bs.topic_of('depth', {COLOR: 3}) is None and bs.topic_of('nope', {}) is None


def test_scan_points_are_in_the_car_frame():
    scan = SimpleNamespace(ranges=[1.0, float('inf'), 2.0, 0.01], angle_min=0.0,
                           angle_increment=math.pi / 2, range_min=0.1, range_max=5.0)  # fmt: skip
    assert bs.scan_points(scan, (0.2, 0.0, 0.0)) == [[1.2, 0.0], [-1.8, 0.0]]


def test_compressed_depth():
    import cv2

    png = cv2.imencode('.png', np.full((48, 64), 1500, np.uint16))[1].tobytes()
    msg = SimpleNamespace(
        format='16UC1; compressedDepth png', data=struct.pack('<iff', 0, 0, 0) + png
    )
    assert bs.depth_jpeg(msg).startswith(b'\xff\xd8')
    assert bs.depth_jpeg(SimpleNamespace(format='32FC1; compressedDepth', data=msg.data)) is None
    assert bs.depth_jpeg(SimpleNamespace(format=msg.format, data=b'junk')) is None


def test_level_car_has_no_tilt_or_acceleration(bag):
    br.summary(bag)
    rows = np.array(br.body(bag))
    assert rows[0, 0] == 0.0 and len(rows) == 15
    assert np.abs(rows[:, 1:]).max() < 0.01


def test_displays_say_what_is_missing(bag):
    rows = {d['id']: d for d in br.summary(bag)['displays']}
    assert rows['color']['ready'] and rows['color']['topics'] == [COLOR]
    assert not rows['depth']['ready'] and rows['depth']['needs']
    assert rows['tilt']['ready'] and rows['battery']['needs'] == [
        '/battery/voltage', '/battery/current']  # fmt: skip
    assert not rows['mission']['ready'] and not rows['map']['ready']
