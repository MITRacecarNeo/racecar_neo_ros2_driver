"""
Pipeline and controller tests for linefollow.py.

Runs without a ROS graph or a camera: Node.__init__ and the create_*
factories are stubbed, so the real LineFollowNode.__init__ still sets every
field, and frames are synthetic BGR images carrying a painted stripe.

    source /opt/ros/jazzy/setup.bash
    source /home/racecar/ros2_ws/install/setup.bash
    pytest -q
"""

from pathlib import Path

from conftest import load_dashboard
import cv2
import numpy as np
import pytest
from racecar_neo_ros2_driver import behaviors
from sensor_msgs.msg import Image

BASE = Path(__file__).resolve().parents[1] / 'scripts' / 'dashboards' / 'linefollow_dashboard'
lf = load_dashboard('linefollow')

SHIPPED = None  # yaml as committed, restored after any test that writes it

W, H = 640, 480
BLUE = (255, 80, 0)  # BGR; hue about 105 in OpenCV's 0..179
BLUE_HSV = {'h_low': 95, 'h_high': 125, 's_low': 100, 's_high': 255, 'v_low': 100, 'v_high': 255}
RED = (0, 0, 255)  # hue 0, on the wrap


class Recorder:
    """Stands in for the /drive publisher."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture(autouse=True)
def params(monkeypatch, tmp_path):
    """Fresh parameters per test; saves go to a temporary per-car file."""
    global SHIPPED
    if SHIPPED is None:
        SHIPPED = (BASE / 'linefollow.yaml').read_text()
    monkeypatch.setattr(lf.TUNING, 'path', tmp_path / 'linefollow.yaml')
    monkeypatch.setattr(lf.LOG, 'dir', tmp_path / 'logs')
    lf._params.clear()
    lf._marks.clear()
    lf.LOG.rows.clear()
    lf.LOG.hist.clear()
    lf.TUNING.load()
    lf._params.update(BLUE_HSV)
    yield lf._params


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(lf.Node, '__init__', lambda self, name: None)
    monkeypatch.setattr(
        lf.LineFollowNode, 'create_publisher', lambda self, *a, **k: Recorder(), raising=False
    )
    monkeypatch.setattr(
        lf.LineFollowNode, 'create_subscription', lambda self, *a, **k: None, raising=False
    )
    monkeypatch.setattr(
        lf.LineFollowNode, 'create_timer', lambda self, *a, **k: None, raising=False
    )
    return lf.LineFollowNode()


def frame(stripes=()):
    """Grey floor with vertical stripes. stripes: (x_frac, width_px, bgr, y0_frac, y1_frac)."""
    img = np.full((H, W, 3), 110, np.uint8)
    for x_frac, width, color, y0, y1 in stripes:
        x = int(x_frac * W)
        cv2.rectangle(img, (x - width // 2, int(y0 * H)), (x + width // 2, int(y1 * H)), color, -1)
    return img


def jpeg_msg(img):
    msg = Image()
    msg.encoding = 'jpeg'
    msg.height, msg.width = img.shape[:2]
    msg.data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
    return msg


def feed(node, img):
    """Push a frame through the subscription callback, ignoring the rate gate."""
    node._last_proc = 0.0
    node._image_cb(jpeg_msg(img))


# ---- parameters ----


def test_speed_is_capped():
    assert lf.labkit.clamp_speed(5.0) == lf.labkit.MAX_SPEED
    assert lf.labkit.clamp_speed(-1.0) == 0.0


def test_shipped_yaml_cannot_drive():
    assert yaml_value('speed') == 0.0


def yaml_value(key):
    import yaml

    return yaml.safe_load(SHIPPED)[key]


def test_save_keeps_comments_and_types(params):
    params.update(h_low=12, speed=0.35, crop_top=0.5, min_area=40)
    lf.TUNING.save()
    text = lf.TUNING.path.read_text()
    assert (BASE / 'linefollow.yaml').read_text() == SHIPPED  # defaults untouched
    assert 'Raise this if the car weaves.' in text  # comments survive
    assert 'h_low: 12\n' in text  # ints stay ints
    lf._params.clear()
    lf.TUNING.load()
    assert lf._params['h_low'] == 12
    assert lf._params['speed'] == 0.35
    assert lf._params['crop_top'] == 0.5
    assert lf._params['min_area'] == 40
    assert lf._params['camera_topic'] == '/camera/color'  # non-numeric untouched


def test_update_clamps_hsv_and_speed(params):
    lf.TUNING.update({'h_high': 500, 'v_low': -3, 'speed': 4.0})
    assert params['h_high'] == 179
    assert params['v_low'] == 0
    assert params['speed'] == lf.labkit.MAX_SPEED


def test_update_keeps_the_band_ordered(params):
    lf.TUNING.update({'crop_top': 0.9, 'crop_bottom': 0.4})
    assert params['crop_top'] < params['crop_bottom']
    assert params['crop_bottom'] - params['crop_top'] >= behaviors.MIN_BAND - 1e-9
    assert params['crop_bottom'] <= 1.0


def test_update_marks_only_real_changes(params):
    assert lf.TUNING.update({'speed': 0.0}) == []
    assert lf.TUNING.update({'speed': 0.2}) == ['speed 0.2']
    assert lf._marks[-1][1] == 'speed 0.2'


# ---- threshold and contour ----


def test_threshold_wraps_hue_for_red(params):
    hsv = cv2.cvtColor(np.full((4, 4, 3), RED, np.uint8), cv2.COLOR_BGR2HSV)
    params.update(h_low=170, h_high=10, s_low=100, s_high=255, v_low=100, v_high=255)
    assert behaviors.threshold(hsv, params).all()
    params.update(h_low=20, h_high=160)
    assert not behaviors.threshold(hsv, params).any()


def test_find_line_takes_the_largest_contour_in_the_band():
    mask = np.zeros((240, 320), np.uint8)
    cv2.rectangle(mask, (40, 150), (60, 230), 255, -1)  # small, in band
    cv2.rectangle(mask, (200, 150), (260, 230), 255, -1)  # large, in band
    cv2.rectangle(mask, (150, 0), (170, 100), 255, -1)  # above the band
    contour, (cx, cy), area = behaviors.find_line(mask, 144, 240, 30)
    assert 225 <= cx <= 235
    assert 185 <= cy <= 195  # in full-mask rows, not band rows
    assert contour[:, 0, 1].min() >= 144


def test_find_line_ignores_specks():
    mask = np.zeros((240, 320), np.uint8)
    cv2.rectangle(mask, (100, 200), (103, 203), 255, -1)
    assert behaviors.find_line(mask, 144, 240, 30) is None


# ---- controller ----


def test_line_right_of_center_steers_right(node, params):
    params['angle_kp'] = 1.0
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.found
    assert node.follower.error == pytest.approx(0.5, abs=0.05)  # student convention: + is right
    assert node.follower.steer == pytest.approx(0.5, abs=0.05)


def test_line_left_of_center_steers_left(node):
    feed(node, frame([(0.25, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.error < -0.4
    assert node.follower.steer < 0


def test_stripe_above_the_band_is_not_the_line(node, params):
    params.update(crop_top=0.6, crop_bottom=1.0)
    feed(node, frame([(0.5, 40, BLUE, 0.0, 0.5)]))
    assert not node.follower.found
    params.update(crop_top=0.1, crop_bottom=0.5)
    feed(node, frame([(0.5, 40, BLUE, 0.0, 0.5)]))
    assert node.follower.found


def test_lost_line_holds_the_last_command(node, params):
    params['speed'] = 0.3
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    steer, speed = node.follower.steer, node.follower.speed
    assert speed == 0.3
    feed(node, frame())
    assert not node.follower.found
    assert (node.follower.steer, node.follower.speed) == (steer, speed)
    assert lf._state['lost_for'] is not None


def test_derivative_term_damps_a_jump(node, params):
    params.update(angle_kp=1.0, angle_kd=0.0)
    feed(node, frame([(0.5, 40, BLUE, 0.6, 1.0)]))
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    p_only = node.follower.steer
    params['angle_kd'] = 0.5
    feed(node, frame([(0.5, 40, BLUE, 0.6, 1.0)]))
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.steer > p_only  # the jump adds to the P command


def test_speed_kp_slows_off_center(node, params):
    params.update(speed=1.0, speed_kp=0.0)
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.speed == 1.0
    params['speed_kp'] = 1.0
    feed(node, frame([(0.75, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.speed == pytest.approx(0.5, abs=0.05)
    feed(node, frame([(0.5, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.speed == pytest.approx(1.0, abs=0.05)


def test_steer_is_clamped(node, params):
    params['angle_kp'] = 4.0
    feed(node, frame([(0.9, 40, BLUE, 0.6, 1.0)]))
    assert node.follower.steer == 1.0


def test_previews_and_state_are_produced(node):
    feed(node, frame([(0.5, 40, BLUE, 0.6, 1.0)]))
    assert lf._preview_color[:2] == b'\xff\xd8'
    assert lf._preview_mask[:2] == b'\xff\xd8'
    assert lf._state['res'] == [W, H]
    assert lf._state['proc_res'] == [320, 240]
    assert lf._state['cx'] == pytest.approx(160, abs=3)
    assert lf.LOG.hist[-1][2] == 0
    row = lf.LOG.rows[-1].strip().split(',')
    assert row[5] == '0' and row[6] == str(lf._state['cx'])


def test_lost_rows_are_flagged(node):
    feed(node, frame())
    assert lf.LOG.hist[-1][2] == 1
    assert lf.LOG.rows[-1].strip().split(',')[5:7] == ['1', '']


# ---- actuation ----


def test_actuate_negates_steering_and_caps_speed(node):
    node._proc_stamps = [lf.time.monotonic()]
    node.follower.steer, node.follower.speed = 0.4, 99.0
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.steering_angle == pytest.approx(-0.4)  # wire positive = left
    assert msg.drive.speed == lf.labkit.MAX_SPEED


def test_state_tells_a_missing_camera_from_a_lost_line(node, monkeypatch):
    node._actuate()
    assert lf._state['camera'] is False
    feed(node, frame())
    node._actuate()
    assert lf._state['camera'] is True
    later = lf.time.monotonic() + behaviors.STALE_SEC + 0.1
    monkeypatch.setattr(lf.time, 'monotonic', lambda: later)
    node._actuate()
    assert lf._state['camera'] is False


def test_car_stops_without_a_camera_until_the_line_is_seen_again(node, params, monkeypatch):
    params['speed'] = 0.2
    clock = [1000.0]
    monkeypatch.setattr(lf.time, 'monotonic', lambda: clock[0])
    line = frame([(0.7, 60, BLUE, 0.0, 1.0)])

    def sent():
        node._actuate()
        drive = node._pub.msgs[-1].drive
        return drive.speed, drive.steering_angle

    feed(node, line)
    assert sent()[0] == pytest.approx(0.2)
    clock[0] += behaviors.STALE_SEC
    assert sent()[0] == pytest.approx(0.2)
    clock[0] += 0.01
    assert sent() == (0.0, 0.0)
    assert (lf._state['speed_cmd'], lf._state['steer']) == (0.0, 0.0)
    feed(node, frame())
    assert sent()[0] == 0.0
    feed(node, line)
    assert sent()[0] == pytest.approx(0.2)


def test_frames_that_cannot_be_read_do_not_keep_the_car_driving(node, params, monkeypatch):
    params['speed'] = 0.2
    clock = [1000.0]
    monkeypatch.setattr(lf.time, 'monotonic', lambda: clock[0])
    feed(node, frame([(0.5, 60, BLUE, 0.0, 1.0)]))
    clock[0] += behaviors.STALE_SEC + 0.1
    monkeypatch.setattr(lf.imaging, 'bgr', lambda msg: None)
    feed(node, frame())
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == 0.0
