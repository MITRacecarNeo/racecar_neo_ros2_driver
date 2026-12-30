"""
Object detection models for the Coral Edge TPU: files, class names, and output decoding.

A model is a .tflite file compiled for the Edge TPU. Three output layouts are read:

- ssd:  four tensors from TFLite's detection postprocess (EfficientDet-Lite,
        SSD MobileNet); the picture is stretched to the input size
- yolo: one tensor of box values and class scores per cell (Ultralytics
        export: YOLO26, YOLO11, YOLOv8); the picture keeps its shape
- slim: box distances and class values in two tensors (YOLOv9-s for the
        Coral); the picture keeps its shape

Models ship in models/ of the package; a student's own go in
models/detection/ under the data root. Class names come from the metadata
Ultralytics stores in the file, or from a text file of the same name beside
it, one class per line. No ROS and no Edge TPU are needed here.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import re
from typing import Any
import zipfile

import numpy as np

# Name of the operation the Edge TPU compiler puts in a compiled file.
COMPILED_MARK = b'edgetpu-custom-op'
SUFFIX = '.tflite'
STUDENT_DIR = 'models/detection'
# Shipped files: the name shown, and the labels file beside them.
SHIPPED = {
    'efficientdet_lite0_generic_edgetpu.tflite': ('Cars', 'labels.txt'),
    'efficientdet_lite0_320_coco_edgetpu.tflite': ('COCO objects', 'coco_labels.txt'),
}
STRIDES = (8, 16, 32)  # cells of the YOLO output, in input pixels
IOU_LIMIT = 0.45  # boxes of one class that overlap more than this are one object
PAD_VALUE = 114  # gray around a picture that keeps its shape, as in training
MAX_BOXES = 300  # best boxes kept before overlaps are removed


@dataclass
class Box:
    """One detection in picture pixels."""

    class_id: int
    score: float
    x0: float
    y0: float
    x1: float
    y1: float


@dataclass
class ModelFile:
    path: Path
    title: str
    student: bool  # uploaded, not shipped


def load_labels(path: str) -> dict[int, str]:
    """Parse a one-class-per-line labels file into {index: name}."""
    labels = {}
    with open(path) as f:
        for i, line in enumerate(f):
            line = line.strip()
            if line:
                labels[i] = line
    return labels


# TFLite's detection postprocess emits four outputs in a fixed order, boxes,
# classes, scores, count, but get_output_details() does not report them in
# that order and two of them share the shape (1, N). The export encodes the
# true order in the tensor name suffix, reversed, so :3 is boxes and :0 is
# count. This is the same order pycoral's detect.get_objects() assumes.
_ROLE_BY_NAME_SUFFIX = {3: 'boxes', 2: 'classes', 1: 'scores', 0: 'count'}


def roles_from_names(
    output_details: list[dict[str, Any]],
) -> tuple[int, int, int, int] | None:
    """
    Match output tensors to roles by their name suffix.

    Returns (boxes, scores, classes, count) indices, or None when the names
    do not parse or the shapes disagree with the roles they name.
    """
    roles = {}
    for i, od in enumerate(output_details):
        m = re.search(r':(\d+)$', od.get('name', ''))
        if not m:
            return None
        role = _ROLE_BY_NAME_SUFFIX.get(int(m.group(1)))
        if role is None or role in roles:
            return None
        roles[role] = i
    if set(roles) != set(_ROLE_BY_NAME_SUFFIX.values()):
        return None
    # A name is only worth trusting when the shape agrees with it.
    if tuple(output_details[roles['boxes']]['shape'])[-1:] != (4,):
        return None
    if tuple(output_details[roles['count']]['shape']) != (1,):
        return None
    if len(tuple(output_details[roles['scores']]['shape'])) != 2:
        return None
    if len(tuple(output_details[roles['classes']]['shape'])) != 2:
        return None
    return roles['boxes'], roles['scores'], roles['classes'], roles['count']


def map_output_tensors(
    output_details: list[dict[str, Any]],
) -> tuple[int, int, int | None, int | None]:
    """
    Match an SSD-style model's output tensors to (boxes, scores, classes, count) indices.

    EfficientDet-Lite and other SSD-family models have four outputs but
    get_output_details() does not order them consistently. Prefer the name
    suffix, which distinguishes scores from classes; fall back to shape when a
    model does not carry the standard names, where the two (1, N) tensors can
    only be told apart by position:
      - boxes:   (1, N, 4)
      - scores:  (1, N)
      - classes: (1, N), same shape as scores; whichever comes second
      - count:   (1,)
    """
    named = roles_from_names(output_details)
    if named is not None:
        return named

    idx_boxes = idx_scores = idx_classes = idx_count = None
    for i, od in enumerate(output_details):
        shape = tuple(od['shape'])
        if len(shape) == 3 and shape[-1] == 4:
            idx_boxes = i
        elif shape == (1,):
            idx_count = i
        elif len(shape) == 2 and idx_scores is None:
            idx_scores = i
        elif len(shape) == 2:
            idx_classes = i
    if idx_boxes is None or idx_scores is None:
        raise ValueError(
            f'Cannot identify SSD output layout: '
            f'{[tuple(od["shape"]) for od in output_details]}'
        )
    return idx_boxes, idx_scores, idx_classes, idx_count


def metadata(path: Path) -> dict[str, Any]:
    """Return the metadata Ultralytics appends to a .tflite as a ZIP; {} without one."""
    try:
        with zipfile.ZipFile(path) as z:
            name = next((n for n in z.namelist() if n.endswith('metadata.json')), None)
            data = json.loads(z.read(name)) if name else {}
    except (OSError, ValueError, zipfile.BadZipFile):
        return {}
    return data if isinstance(data, dict) else {}


def class_names(path: Path) -> dict[int, str]:
    """Return {class id: name}; {} when the model carries none."""
    names = metadata(path).get('names')
    if isinstance(names, dict):
        return {int(k): str(v) for k, v in names.items()}
    if isinstance(names, list):
        return {i: str(v) for i, v in enumerate(names)}
    beside = path.with_suffix('.txt')
    if path.name in SHIPPED:
        beside = path.with_name(SHIPPED[path.name][1])
    return load_labels(str(beside)) if beside.is_file() else {}


def is_compiled(path: Path) -> bool:
    return COMPILED_MARK in path.read_bytes()


def cell_count(size: tuple[int, int]) -> int:
    return sum((size[0] // s) * (size[1] // s) for s in STRIDES)


def layout(output_details: list[dict[str, Any]], size: tuple[int, int]) -> str:
    """
    Return 'ssd', 'yolo' or 'slim' for an input of `size` (width, height).

    ValueError when the outputs fit none: a YOLO model has one row per cell,
    which tells it from older YOLO models with three.
    """
    shapes = [tuple(int(v) for v in od['shape']) for od in output_details]
    cells = cell_count(size)
    if len(shapes) == 1 and len(shapes[0]) == 3:
        rest = [n for n in shapes[0][1:] if n != cells]
        if len(rest) == 1 and rest[0] > 4:
            return 'yolo'
    if len(shapes) == 2 and all(len(s) == 3 and s[1] == cells for s in shapes):
        if sum(s[2] == 4 for s in shapes) == 1:
            return 'slim'
    if len(shapes) == 4:
        map_output_tensors(output_details)
        return 'ssd'
    raise ValueError(f'unknown outputs {shapes}')


def dequantize(values: np.ndarray, detail: dict[str, Any]) -> np.ndarray:
    scale, zero = detail.get('quantization', (0.0, 0))
    if not scale:
        return values
    return (values.astype(np.float32) - zero) * scale


def fit(width: int, height: int, model_w: int, model_h: int) -> tuple[float, int, int]:
    """Return the scale, width and height of a picture that keeps its shape in the input."""
    scale = min(model_w / width, model_h / height)
    return scale, max(1, int(width * scale)), max(1, int(height * scale))


def overlaps_removed(boxes: np.ndarray, scores: np.ndarray, classes: np.ndarray) -> list[int]:
    """Return the indices kept, best first: one box per object and class."""
    area = np.clip(boxes[:, 2:] - boxes[:, :2], 0, None).prod(1)
    order = np.argsort(-scores)[:MAX_BOXES]
    kept: list[int] = []
    while len(order):
        best, rest = order[0], order[1:]
        kept.append(int(best))
        low = np.maximum(boxes[best, :2], boxes[rest, :2])
        high = np.minimum(boxes[best, 2:], boxes[rest, 2:])
        shared = np.clip(high - low, 0, None).prod(1)
        iou = shared / (area[best] + area[rest] - shared + 1e-9)
        order = rest[(iou < IOU_LIMIT) | (classes[rest] != classes[best])]
    return kept


def _cells(model_w: int, model_h: int) -> tuple[np.ndarray, np.ndarray]:
    """Return every cell's center, in cells, and its size, in input pixels."""
    centers, sizes = [], []
    for stride in STRIDES:
        rows, cols = np.mgrid[: model_h // stride, : model_w // stride]
        centers.append(np.stack([cols.ravel() + 0.5, rows.ravel() + 0.5], 1))
        sizes.append(np.full((rows.size, 1), stride))
    return np.concatenate(centers), np.concatenate(sizes)


def decode_ssd(
    output_details: list[dict[str, Any]],
    outputs: list[np.ndarray],
    picture: tuple[int, int],
    min_score: float,
) -> list[Box]:
    """Return the boxes of an 'ssd' output in the model's order, in picture pixels."""
    at_boxes, at_scores, at_classes, at_count = map_output_tensors(output_details)
    scores = outputs[at_scores].flatten()
    corners = outputs[at_boxes].reshape(-1, 4)
    count = len(scores) if at_count is None else int(outputs[at_count].flatten()[0])
    classes = np.zeros(len(scores)) if at_classes is None else outputs[at_classes].flatten()
    width, height = picture
    found = []
    for i in range(min(count, len(scores))):
        if scores[i] >= min_score:
            y0, x0, y1, x1 = (float(v) for v in corners[i])
            found.append(
                Box(int(classes[i]), float(scores[i]), x0 * width, y0 * height,
                    x1 * width, y1 * height)
            )  # fmt: skip
    return found


def decode_yolo(
    kind: str, outputs: list[np.ndarray], size: tuple[int, int], picture: tuple[int, int],
    min_score: float,
) -> list[Box]:  # fmt: skip
    """
    Return the boxes in a 'yolo' or 'slim' output, best first, in picture pixels.

    `outputs` are the dequantized tensors, `size` the model input's and
    `picture` the camera frame's (width, height).
    """
    model_w, model_h = size
    tensors = [o.reshape(o.shape[-2:]) for o in outputs]
    if kind == 'yolo':
        table = tensors[0]
        if table.shape[0] != cell_count(size):
            table = table.T
        scores_all = table[:, 4:]
    else:
        table = next(t for t in tensors if t.shape[1] == 4)
        raw = next(t for t in tensors if t.shape[1] != 4)
        scores_all = 1.0 / (1.0 + np.exp(-raw))
    scores = scores_all.max(1)
    found = scores >= min_score
    if not found.any():
        return []
    classes = scores_all[found].argmax(1)
    scores = scores[found]
    if kind == 'yolo':
        middle = table[found, :2] * [model_w, model_h]
        half = table[found, 2:4] * [model_w, model_h] / 2
        boxes = np.concatenate([middle - half, middle + half], 1)
    else:
        centers, sizes = _cells(model_w, model_h)
        near, far = table[found, :2], table[found, 2:]
        boxes = np.concatenate([centers[found] - near, centers[found] + far], 1) * sizes[found]
    scale, _, _ = fit(*picture, model_w, model_h)
    boxes = np.clip(boxes / scale, 0, [picture[0], picture[1]] * 2)
    return [
        Box(int(classes[i]), float(scores[i]), *(float(v) for v in boxes[i]))
        for i in overlaps_removed(boxes, scores, classes)
    ]


# -- model files --


def shipped_dir() -> Path:
    """Return models/ beside this code (source tree or symlink install), else the share."""
    beside = Path(__file__).resolve().parent.parent / 'models'
    if beside.is_dir():
        return beside
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('racecar_neo_ros2_driver')) / 'models'


def student_dir() -> Path:
    from racecar_neo_ros2_driver import data_root

    return data_root.data_dir(STUDENT_DIR)


def model_files(shipped: Path | None = None, student: Path | None = None) -> list[ModelFile]:
    """Return the shipped models, then the uploaded ones by name."""
    shipped, student = shipped or shipped_dir(), student or student_dir()
    found = [ModelFile(shipped / n, t, False) for n, (t, _) in SHIPPED.items()]
    found += [ModelFile(p, title(p.name), True) for p in sorted(student.glob(f'*{SUFFIX}'))]
    return [m for m in found if m.path.is_file()]


def title(file_name: str) -> str:
    """Return the name shown for an uploaded model: the file name without its endings."""
    return re.sub(r'(_full_integer_quant)?(_edgetpu)?\.tflite$', '', file_name) or file_name


def safe_name(name: str) -> str:
    """Return `name` as a plain .tflite file name; ValueError when nothing is left of it."""
    stem = Path(name.replace('\\', '/')).name
    if not stem.lower().endswith(SUFFIX):
        raise ValueError('Choose a .tflite file.')
    stem = re.sub(r'[^A-Za-z0-9._-]+', '_', stem[: -len(SUFFIX)]).strip('._')
    if not stem:
        raise ValueError('The file has no name.')
    return stem + SUFFIX


def _read_shapes(path: Path) -> tuple[tuple[int, ...], list[dict[str, Any]]]:
    """Return the input shape and the outputs of a model file, read without the Edge TPU."""
    import tflite_runtime.interpreter as tflite

    model = tflite.Interpreter(str(path))
    shape = tuple(int(v) for v in model.get_input_details()[0]['shape'])
    return shape, model.get_output_details()


def input_size(path: Path) -> tuple[int, int]:
    _, height, width, _ = _read_shapes(path)[0]
    return width, height


def problem(path: Path) -> str:
    """Return why the car cannot run this file, '' when it can."""
    if not is_compiled(path):
        return 'The model is not compiled for the Edge TPU.'
    try:
        (_, height, width, channels), outputs = _read_shapes(path)
        layout(outputs, (width, height))
    except (ValueError, RuntimeError):
        return 'The car cannot read this type of model.'
    return '' if channels == 3 else 'The model does not take a color picture.'
