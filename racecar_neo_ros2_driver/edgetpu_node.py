"""
Coral EdgeTPU object-detection node.

Subscribes to the color camera topic, resizes each frame to the model's input
shape, runs inference on the M.2 (PCIe) EdgeTPU, and publishes
vision_msgs/Detection2DArray on /edgetpu/inference plus a periodic
diagnostic_msgs/DiagnosticArray on /diagnostics.

Inference is capped at inference_rate_hz, independent of the camera; frames
above the cap are dropped before decode.

With pause_while_mapping, the node drops its camera subscription while
/autonomy/status reports mode 'mapping' and subscribes again on any other
mode: receiving 60 fps color frames costs about half a core even when
inference skips them, which slam_toolbox needs while a map is built.

Setting model_path (and labels_path) while the node runs loads that model; one
that cannot be loaded is refused and the old one stays. What a model file
holds and how its outputs are read is in detection_model.py.

Numpy-only image path; no cv_bridge or cv2 dependency.
"""

import os
from pathlib import Path
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
from PIL import Image as PILImage
from pycoral.utils.edgetpu import list_edge_tpus, make_interpreter
from racecar_neo_ros2_driver import detection_model
from racecar_neo_ros2_driver.detection_model import (
    Box,
    class_names,
    load_labels,
    map_output_tensors,
)
from racecar_neo_ros2_driver.params import declare_params
from racecar_neo_ros2_driver.qos import LATCHED
from racecar_neo_ros2_driver.spin import run_node
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
    Point2D,
    Pose2D,
)


def pauses_for(mode: str, enabled: bool) -> bool:
    """Report whether inference pauses for an /autonomy/status mode."""
    return enabled and mode == 'mapping'


def image_msg_to_rgb(msg: Image) -> np.ndarray:
    """
    Decode a sensor_msgs/Image into an (H, W, 3) uint8 RGB array.

    Supports rgb8 / bgr8 encodings only; the RealSense color stream on
    /camera/color publishes rgb8.
    """
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        arr = arr[:, :, ::-1]
    return arr


def resize_rgb(rgb: np.ndarray, target_w: int, target_h: int) -> np.ndarray:
    """Bilinear-resize an (H, W, 3) uint8 array via PIL; Coral expects uint8."""
    pil = PILImage.fromarray(rgb, mode='RGB')
    return np.asarray(pil.resize((target_w, target_h), PILImage.BILINEAR))


# Only the newest frame: a model slower than the camera would otherwise infer
# on frames that waited in the queue.
NEWEST_IMAGE = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
)
# Part of the interval a frame may come early. The camera's frames arrive a few
# milliseconds off the beat, and waiting for the next one would halve the rate.
EARLY = 0.004


class Model:
    """A model loaded on the Edge TPU."""

    def __init__(self, path: str, labels: dict[int, str]) -> None:
        self.path = Path(path)
        self.labels = labels
        self._interpreter = make_interpreter(path)
        self._interpreter.allocate_tensors()
        self._input = self._interpreter.get_input_details()[0]
        self._outputs = self._interpreter.get_output_details()
        _, height, width, _ = (int(v) for v in self._input['shape'])
        self.size = (width, height)
        self.kind = detection_model.layout(self._outputs, self.size)

    def prepare(self, rgb: np.ndarray) -> np.ndarray:
        """Return the picture as the model's input."""
        width, height = self.size
        if self.kind == 'ssd':
            picture = resize_rgb(rgb, width, height)
        else:
            _, w, h = detection_model.fit(rgb.shape[1], rgb.shape[0], width, height)
            picture = np.full((height, width, 3), detection_model.PAD_VALUE, np.uint8)
            picture[:h, :w] = resize_rgb(rgb, w, h)
        if self._input['dtype'] == np.int8:
            picture = (picture ^ 0x80).view(np.int8)  # 0..255 to -128..127
        return picture[np.newaxis]

    def infer(self, tensor: np.ndarray) -> float:
        """Run the model; return the milliseconds it took."""
        self._interpreter.set_tensor(self._input['index'], tensor)
        start = time.monotonic()
        self._interpreter.invoke()
        return (time.monotonic() - start) * 1000

    def boxes(self, picture: tuple[int, int], min_score: float) -> list[Box]:
        """Return the detections of the last run, in pixels of a (width, height) picture."""
        values = [
            detection_model.dequantize(self._interpreter.get_tensor(od['index']), od)
            for od in self._outputs
        ]
        if self.kind == 'ssd':
            return detection_model.decode_ssd(self._outputs, values, picture, min_score)
        return detection_model.decode_yolo(self.kind, values, self.size, picture, min_score)

    def scores_in_range(self) -> bool:
        """
        Report whether the scores of the last run are confidences.

        Class ids are not in [0, 1]. An SSD model whose outputs defeat the
        name and shape mapping would be thresholded on its class ids.
        """
        if self.kind != 'ssd':
            return True
        detail = self._outputs[map_output_tensors(self._outputs)[1]]
        scores = self._interpreter.get_tensor(detail['index'])
        return not scores.size or (float(scores.min()) >= 0.0 and float(scores.max()) <= 1.0)

    def label(self, class_id: int) -> str:
        return self.labels.get(class_id, str(class_id))


# Parameters and their defaults; values come from the launch YAML.
DEFAULTS: dict[str, Any] = {
    'model_path': '',
    'labels_path': '',
    'score_threshold': 0.4,
    'max_detections': 0,
    'image_topic': '/camera/color',
    'inference_rate_hz': 30.0,
    'diagnostics_period_sec': 1.0,
    'image_timeout_sec': 5.0,
    'pause_while_mapping': True,
}


def _in_share(path: str) -> str:
    """Return a path as given when absolute, else inside the package share."""
    if os.path.isabs(path):
        return path
    return os.path.join(get_package_share_directory('racecar_neo_ros2_driver'), path)


def detection_msg(box: Box, label: str, image: Image) -> Detection2D:
    hypothesis = ObjectHypothesis(class_id=label, score=box.score)
    return Detection2D(
        header=image.header,
        results=[ObjectHypothesisWithPose(hypothesis=hypothesis)],
        bbox=BoundingBox2D(
            center=Pose2D(
                position=Point2D(x=(box.x0 + box.x1) / 2, y=(box.y0 + box.y1) / 2), theta=0.0
            ),
            size_x=box.x1 - box.x0,
            size_y=box.y1 - box.y0,
        ),
    )


class EdgeTPUNode(Node):
    def __init__(self) -> None:
        super().__init__('edgetpu_node')

        declare_params(self, DEFAULTS)

        model_path = self.get_parameter('model_path').value
        labels_path = self.get_parameter('labels_path').value
        self._score_threshold = self.get_parameter('score_threshold').value
        self._max_detections = self.get_parameter('max_detections').value
        image_topic = self.get_parameter('image_topic').value
        rate_hz = float(self.get_parameter('inference_rate_hz').value)
        # 0 disables the cap and infers on every frame.
        self._inference_period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        diag_period = self.get_parameter('diagnostics_period_sec').value
        self._image_timeout = self.get_parameter('image_timeout_sec').value
        self._pause_while_mapping = bool(self.get_parameter('pause_while_mapping').value)

        if not model_path:
            self.get_logger().fatal('model_path parameter is required')
            raise SystemExit(1)

        tpus = list_edge_tpus()
        if not tpus:
            self.get_logger().fatal('No EdgeTPU device detected')
            raise SystemExit(1)
        self.get_logger().info(f'EdgeTPU found: {tpus[0]["type"]} at {tpus[0]["path"]}')

        self._model = self._first_model(model_path, labels_path)
        self.add_on_set_parameters_callback(self._on_parameters)

        self._inference_count = 0
        self._detection_count = 0
        self._last_inference_ms = 0.0
        self._avg_inference_ms = 0.0
        self._last_image_time: Time | None = None
        self._last_inference_at = 0.0
        self._frames_dropped = 0
        self._tpu_ok = True
        self._scores_checked = False

        self._det_pub = self.create_publisher(Detection2DArray, '/edgetpu/inference', 10)
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self._image_topic = image_topic
        self._image_sub: Any = None
        self._paused = False
        self._subscribe_images()
        latched = LATCHED
        self.create_subscription(DiagnosticStatus, '/autonomy/status', self._status_cb, latched)
        self.create_timer(diag_period, self._publish_diagnostics)

        self.get_logger().info(f'Subscribed to {image_topic}, publishing /edgetpu/inference')

    def _subscribe_images(self) -> None:
        self._image_sub = self.create_subscription(
            Image, self._image_topic, self._image_cb, NEWEST_IMAGE
        )

    def _load(self, model_path: str, labels_path: str) -> Model:
        """Return the model with its class names; raise when the Edge TPU cannot run it."""
        path = _in_share(model_path)
        if labels_path:
            labels = load_labels(_in_share(labels_path))
        else:
            labels = class_names(Path(path))
        model = Model(path, labels)
        width, height = model.size
        self.get_logger().info(
            f'Model loaded: {model.path.name} (input {width}x{height}, {len(labels)} labels, '
            f'{model.kind} outputs, threshold {self._score_threshold})'
        )
        return model

    def _first_model(self, model_path: str, labels_path: str) -> Model:
        """Load the chosen model; the shipped one when that fails, so detections keep working."""
        try:
            return self._load(model_path, labels_path)
        except (OSError, ValueError, RuntimeError) as e:
            fallback = detection_model.shipped_dir() / next(iter(detection_model.SHIPPED))
            self.get_logger().error(f'Cannot load {model_path}: {e}. Loading {fallback.name}.')
            return self._load(str(fallback), '')

    def _on_parameters(self, params: list[Parameter]) -> SetParametersResult:
        values = {p.name: p.value for p in params}
        if 'model_path' in values or 'labels_path' in values:
            path = values.get('model_path', self.get_parameter('model_path').value)
            labels = values.get('labels_path', self.get_parameter('labels_path').value)
            try:
                self._model = self._load(path, labels)
            except (OSError, ValueError, RuntimeError) as e:
                self.get_logger().error(f'Cannot load {path}: {e}')
                return SetParametersResult(successful=False, reason='The model did not load.')
            self._avg_inference_ms = 0.0
            self._scores_checked = False
        return SetParametersResult(successful=True)

    def _status_cb(self, msg: DiagnosticStatus) -> None:
        mode = next((kv.value for kv in msg.values if kv.key == 'mode'), '')
        pause = pauses_for(mode, self._pause_while_mapping)
        if pause == self._paused:
            return
        self._paused = pause
        if pause:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
            self.get_logger().info('Mapping: inference paused, camera unsubscribed.')
        else:
            self._last_image_time = None
            self._subscribe_images()
            self.get_logger().info('Mapping ended: inference resumed.')

    def _image_cb(self, msg: Image) -> None:
        # Stamped for every frame, before the rate gate: the stale-input
        # watchdog is asking whether the camera is alive, not whether this
        # node chose to infer.
        self._last_image_time = self.get_clock().now()

        if self._rate_limited():
            return

        try:
            rgb = image_msg_to_rgb(msg)
        except ValueError as e:
            self.get_logger().warn(f'Image decode failed: {e}')
            return

        model = self._model
        try:
            elapsed_ms = model.infer(model.prepare(rgb))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'EdgeTPU inference failed: {e}')
            self._tpu_ok = False
            return

        self._tpu_ok = True
        self._last_inference_ms = elapsed_ms
        self._inference_count += 1
        if self._avg_inference_ms == 0.0:
            self._avg_inference_ms = elapsed_ms
        else:
            self._avg_inference_ms = 0.9 * self._avg_inference_ms + 0.1 * elapsed_ms
        if not self._scores_checked:
            self._scores_checked = True
            if not model.scores_in_range():
                self.get_logger().error(
                    'Scores tensor holds values outside [0, 1]; scores and classes are '
                    'probably swapped for this model. Check the output tensor names '
                    'against map_output_tensors().'
                )

        boxes = model.boxes((rgb.shape[1], rgb.shape[0]), self._score_threshold)
        if self._max_detections > 0:
            boxes = boxes[: self._max_detections]
        det_array = Detection2DArray()
        det_array.header = msg.header
        det_array.detections = [detection_msg(b, model.label(b.class_id), msg) for b in boxes]
        n_det = len(boxes)
        self._detection_count += n_det
        self._det_pub.publish(det_array)

    def _rate_limited(self, now: float | None = None) -> bool:
        """
        Report whether this frame falls inside the inference interval.

        Counts the drop and returns True when it does. Called before the
        decode, so a dropped frame costs nothing but the callback.
        """
        if not self._inference_period:
            return False
        now = time.monotonic() if now is None else now
        if now - self._last_inference_at < self._inference_period - EARLY:
            self._frames_dropped += 1
            return True
        self._last_inference_at = now
        return False

    def _publish_diagnostics(self) -> None:
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.name = 'EdgeTPU Inference'
        status.hardware_id = 'coral_edgetpu_m2'

        if not self._tpu_ok:
            status.level = DiagnosticStatus.ERROR
            status.message = 'EdgeTPU inference failed'
        elif self._paused:
            status.level = DiagnosticStatus.OK
            status.message = 'Paused while mapping'
        elif self._last_image_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = 'No images received yet'
        else:
            age = (self.get_clock().now() - self._last_image_time).nanoseconds / 1e9
            if age > self._image_timeout:
                status.level = DiagnosticStatus.WARN
                status.message = f'No image for {age:.1f}s'
            else:
                status.level = DiagnosticStatus.OK
                status.message = f'Running ({self._avg_inference_ms:.1f} ms avg)'

        status.values = [
            KeyValue(key='inference_count', value=str(self._inference_count)),
            KeyValue(key='detection_count', value=str(self._detection_count)),
            KeyValue(key='last_inference_ms', value=f'{self._last_inference_ms:.1f}'),
            KeyValue(key='avg_inference_ms', value=f'{self._avg_inference_ms:.1f}'),
            KeyValue(key='model', value=str(self._model.path)),
            KeyValue(key='model_input', value='x'.join(str(n) for n in self._model.size)),
            KeyValue(key='score_threshold', value=str(self._score_threshold)),
            KeyValue(
                key='inference_rate_hz',
                value=(
                    f'{1.0 / self._inference_period:.1f}' if self._inference_period else 'uncapped'
                ),
            ),
            KeyValue(key='frames_dropped', value=str(self._frames_dropped)),
            KeyValue(key='tpu_ok', value=str(self._tpu_ok)),
        ]
        msg.status.append(status)
        self._diag_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    run_node(EdgeTPUNode, args, spinner=rclpy.spin)


if __name__ == '__main__':
    main()
