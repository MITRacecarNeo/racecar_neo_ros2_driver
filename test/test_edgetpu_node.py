"""Unit tests for edgetpu_node pure helpers."""

from pathlib import Path
import re

import numpy as np
import pytest
from racecar_neo_ros2_driver.edgetpu_node import (
    EdgeTPUNode,
    image_msg_to_rgb,
    pauses_for,
    resize_rgb,
)
from sensor_msgs.msg import Image

MODELS = Path(__file__).resolve().parents[1] / 'models'


def _make_image(width, height, encoding, data):
    msg = Image()
    msg.width = width
    msg.height = height
    msg.encoding = encoding
    msg.step = width * 3
    msg.data = bytes(data)
    return msg


class TestImageMsgToRgb:
    def test_rgb8_round_trip(self):
        # Single pixel: red.
        msg = _make_image(1, 1, 'rgb8', [255, 0, 0])
        arr = image_msg_to_rgb(msg)
        assert arr.shape == (1, 1, 3)
        assert arr[0, 0].tolist() == [255, 0, 0]

    def test_bgr8_is_swapped_to_rgb(self):
        # Single pixel: stored as B=255, G=0, R=0 -> should come back as RGB (0, 0, 255).
        msg = _make_image(1, 1, 'bgr8', [255, 0, 0])
        arr = image_msg_to_rgb(msg)
        assert arr[0, 0].tolist() == [0, 0, 255]

    def test_rejects_unknown_encoding(self):
        msg = _make_image(1, 1, 'yuv422', [0, 0, 0])
        with pytest.raises(ValueError):
            image_msg_to_rgb(msg)

    def test_preserves_dimensions(self):
        # 2x3 image, all green pixels in rgb8.
        data = [0, 255, 0] * 6
        msg = _make_image(3, 2, 'rgb8', data)
        arr = image_msg_to_rgb(msg)
        assert arr.shape == (2, 3, 3)
        assert (arr[..., 1] == 255).all()


class TestResizeRgb:
    def test_resize_changes_shape(self):
        src = np.full((10, 10, 3), 128, dtype=np.uint8)
        out = resize_rgb(src, 5, 5)
        assert out.shape == (5, 5, 3)
        assert out.dtype == np.uint8

    def test_resize_preserves_uniform_color(self):
        src = np.full((20, 20, 3), 42, dtype=np.uint8)
        out = resize_rgb(src, 8, 8)
        assert (out == 42).all()

    def test_resize_upscales_too(self):
        src = np.full((4, 4, 3), 100, dtype=np.uint8)
        out = resize_rgb(src, 16, 16)
        assert out.shape == (16, 16, 3)


class _Gate:
    """The rate gate alone, without a node, a TPU or a ROS graph."""

    def __init__(self, rate_hz):
        self._inference_period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        self._last_inference_at = 0.0
        self._frames_dropped = 0

    _rate_limited = EdgeTPUNode._rate_limited


class TestInferenceRateCap:
    def test_frames_inside_the_interval_are_dropped(self):
        # 15 Hz against a 60 fps camera: one frame in four is inferred.
        g = _Gate(15.0)
        kept = [t for t in range(24) if not g._rate_limited(now=100.0 + t / 60.0)]
        assert len(kept) == 6
        assert g._frames_dropped == 18

    def test_the_first_frame_is_never_dropped(self):
        g = _Gate(15.0)
        assert g._rate_limited(now=100.0) is False

    def test_the_interval_is_measured_from_the_last_inference(self):
        """Not from the last frame, or a fast camera would starve the gate."""
        g = _Gate(10.0)
        assert g._rate_limited(now=100.0) is False  # inferred
        assert g._rate_limited(now=100.05) is True  # too soon
        assert g._rate_limited(now=100.09) is True  # still too soon
        assert g._rate_limited(now=100.10) is False  # a full interval on

    def test_a_frame_a_little_early_is_kept(self):
        """A 60 fps camera jitters; at 30 Hz every second frame must still count."""
        g = _Gate(30.0)
        jitter = [0.0, 0.002, -0.001, 0.001, -0.002]
        kept = [n for n in range(60) if not g._rate_limited(100.0 + n / 60 + jitter[n % 5])]
        assert kept == list(range(0, 60, 2))

    def test_zero_disables_the_cap(self):
        g = _Gate(0.0)
        assert [g._rate_limited(now=100.0 + t / 60.0) for t in range(5)] == [False] * 5
        assert g._frames_dropped == 0

    def test_a_slow_camera_is_never_gated(self):
        # 5 fps under a 15 Hz cap: every frame is already late.
        g = _Gate(15.0)
        assert [g._rate_limited(now=100.0 + t / 5.0) for t in range(5)] == [False] * 5


class TestShippedConfig:
    def test_the_shipped_config_caps_at_30(self):
        cfg = (MODELS.parent / 'config' / 'edgetpu.yaml').read_text()
        assert re.search(r'^\s*inference_rate_hz:\s*30\.0\s*$', cfg, re.M)

    def test_the_diagnostic_nominal_matches_the_cap(self):
        """A nominal above the cap would fail a healthy car."""
        cfg = (MODELS.parent / 'config' / 'edgetpu.yaml').read_text()
        rate = float(re.search(r'inference_rate_hz:\s*([\d.]+)', cfg).group(1))
        diag = (MODELS.parent / 'scripts' / 'diagnose.py').read_text()
        nominal = float(
            re.search(r"TopicSpec\('/edgetpu/inference',[^,]+,\s*([\d.]+)", diag).group(1)
        )
        assert nominal == rate

    def test_the_shipped_score_threshold(self):
        cfg = (MODELS.parent / 'config' / 'edgetpu.yaml').read_text()
        assert re.search(r'^\s*score_threshold:\s*0\.4\s*$', cfg, re.M)


class _Pausable:
    """The status handling of EdgeTPUNode without the TPU or rclpy."""

    _status_cb = EdgeTPUNode._status_cb
    _subscribe_images = EdgeTPUNode._subscribe_images

    def __init__(self, enabled=True):
        self._pause_while_mapping = enabled
        self._paused = False
        self._image_topic = '/camera/color'
        self._image_cb = None
        self._last_image_time = 'stale'
        self._image_sub = 'sub-0'
        self.created, self.destroyed = 0, []
        self.log = []

    def create_subscription(self, *_):
        self.created += 1
        return f'sub-{self.created}'

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)

    def get_logger(self):
        return self

    def info(self, text):
        self.log.append(text)


def _status(mode):
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

    values = [KeyValue(key='map', value='m'), KeyValue(key='mode', value=mode)]
    return DiagnosticStatus(values=values)


class TestPauseWhileMapping:
    def test_pauses_for_mapping_only(self):
        assert pauses_for('mapping', True)
        assert not pauses_for('localization', True)
        assert not pauses_for('off', True)
        assert not pauses_for('mapping', False)

    def test_unsubscribes_while_mapping_and_resubscribes_after(self):
        node = _Pausable()
        node._status_cb(_status('mapping'))
        assert node._paused and node.destroyed == ['sub-0'] and node._image_sub is None
        node._status_cb(_status('mapping'))  # no change, nothing repeated
        assert node.destroyed == ['sub-0'] and node.created == 0
        node._status_cb(_status('off'))
        assert not node._paused and node._image_sub == 'sub-1'
        assert node._last_image_time is None  # the stale check restarts with the stream

    def test_setting_off_keeps_inferring(self):
        node = _Pausable(enabled=False)
        node._status_cb(_status('mapping'))
        assert not node._paused and node.destroyed == []
