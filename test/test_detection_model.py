"""Unit tests for detection_model: model files, class names, output decoding."""

import json
from pathlib import Path
import zipfile

import numpy as np
import pytest
from racecar_neo_ros2_driver import detection_model
from racecar_neo_ros2_driver.detection_model import (
    load_labels,
    map_output_tensors,
    roles_from_names,
)

MODELS = Path(__file__).resolve().parents[1] / 'models'
SIZE = (320, 320)
CELLS = 2100


class TestLoadLabels:
    def test_one_per_line(self, tmp_path):
        f = tmp_path / 'labels.txt'
        f.write_text('cat\ndog\nbird\n')
        assert load_labels(str(f)) == {0: 'cat', 1: 'dog', 2: 'bird'}

    def test_blank_lines_skipped_but_indices_consume_position(self, tmp_path):
        # Blank lines are dropped but still advance the class index.
        f = tmp_path / 'labels.txt'
        f.write_text('cat\n\ndog\n')
        labels = load_labels(str(f))
        assert labels == {0: 'cat', 2: 'dog'}

    def test_strips_whitespace(self, tmp_path):
        f = tmp_path / 'labels.txt'
        f.write_text('  cat  \n  dog  \n')
        assert load_labels(str(f)) == {0: 'cat', 1: 'dog'}


class TestMapOutputTensors:
    @staticmethod
    def _od(shape):
        # Mimic the dict shape returned by tflite get_output_details().
        return {'shape': np.array(shape)}

    def test_efficientdet_lite_layout(self):
        # EfficientDet-Lite0 emits (1,25) scores, (1,25,4) boxes, (1,) count, (1,25) classes.
        details = [
            self._od((1, 25)),  # scores
            self._od((1, 25, 4)),  # boxes
            self._od((1,)),  # count
            self._od((1, 25)),  # classes
        ]
        boxes, scores, classes, count = map_output_tensors(details)
        assert boxes == 1
        assert scores == 0
        assert classes == 3
        assert count == 2

    def test_missing_boxes_raises(self):
        details = [self._od((1, 25)), self._od((1, 25)), self._od((1,))]
        with pytest.raises(ValueError):
            map_output_tensors(details)

    def test_missing_scores_raises(self):
        details = [self._od((1, 25, 4)), self._od((1,))]
        with pytest.raises(ValueError):
            map_output_tensors(details)


def _named(shape, suffix):
    return {'shape': np.array(shape), 'name': f'StatefulPartitionedCall:{suffix}'}


class TestRolesFromNames:
    """
    The name suffix is what separates scores from classes.

    Both share the shape (1, N), so shape alone can only guess by position,
    and the two models this repository ships report them in opposite orders.
    """

    def test_names_beat_position(self):
        # The COCO model's order: boxes, classes, scores, count. Position
        # would call index 1 the scores; the name says it is the classes.
        details = [_named((1, 25, 4), 3), _named((1, 25), 2), _named((1, 25), 1), _named((1,), 0)]
        boxes, scores, classes, count = map_output_tensors(details)
        assert (boxes, scores, classes, count) == (0, 2, 1, 3)

    def test_shapes_must_agree_with_the_names(self):
        # A name claiming :3 on a tensor that is not (1, N, 4) is not
        # trustworthy, so the mapping falls back to shape.
        details = [_named((1, 25), 3), _named((1, 25), 2), _named((1, 25, 4), 1), _named((1,), 0)]
        assert roles_from_names(details) is None

    def test_unnamed_outputs_fall_back_to_shape(self):
        details = [
            {'shape': np.array((1, 25, 4))},
            {'shape': np.array((1, 25))},
            {'shape': np.array((1, 25))},
            {'shape': np.array((1,))},
        ]
        assert roles_from_names(details) is None
        assert map_output_tensors(details) == (0, 1, 2, 3)

    def test_duplicate_suffixes_are_rejected(self):
        details = [_named((1, 25, 4), 3), _named((1, 25), 1), _named((1, 25), 1), _named((1,), 0)]
        assert roles_from_names(details) is None


class TestShippedModels:
    """
    Pin the mapping against the real files, not a hand-written stub.

    Both models are EdgeTPU-compiled, so they cannot be run without the
    accelerator, but their output metadata reads on any machine.
    """

    @staticmethod
    def _details(name):
        tflite = pytest.importorskip('tflite_runtime.interpreter')
        path = MODELS / name
        if not path.is_file():
            pytest.skip(f'{name} not present')
        return tflite.Interpreter(model_path=str(path)).get_output_details()

    @pytest.mark.parametrize(
        'model',
        [
            'efficientdet_lite0_320_coco_edgetpu.tflite',
            'efficientdet_lite0_generic_edgetpu.tflite',
        ],
    )
    def test_scores_and_classes_are_not_swapped(self, model):
        details = self._details(model)
        _, scores, classes, _ = map_output_tensors(details)
        assert details[scores]['name'].endswith(':1')
        assert details[classes]['name'].endswith(':2')

    def test_coco_labels_cover_every_class_the_model_can_emit(self):
        labels = load_labels(str(MODELS / 'coco_labels.txt'))
        assert len(labels) == 90
        assert labels[0] == 'person'
        assert labels[2] == 'car'


def _out(*shape):
    return {'shape': np.array(shape)}


class TestLayout:
    def test_yolo_has_one_row_per_cell_either_way_round(self):
        assert detection_model.cell_count(SIZE) == CELLS
        assert detection_model.layout([_out(1, 84, CELLS)], SIZE) == 'yolo'
        assert detection_model.layout([_out(1, CELLS, 5)], SIZE) == 'yolo'

    def test_slim_has_boxes_and_classes_apart(self):
        assert detection_model.layout([_out(1, CELLS, 80), _out(1, CELLS, 4)], SIZE) == 'slim'

    def test_ssd(self):
        details = [_out(1, 25), _out(1, 25, 4), _out(1), _out(1, 25)]
        assert detection_model.layout(details, SIZE) == 'ssd'

    @pytest.mark.parametrize(
        'details',
        [
            [_out(1, 3 * CELLS, 85)],  # YOLOv5: three rows per cell
            [_out(1, 1000)],  # a classifier
            [_out(1, 300, 6)],  # YOLO26 with its own final selection
        ],
    )
    def test_other_models_are_refused(self, details):
        with pytest.raises(ValueError):
            detection_model.layout(details, SIZE)


class TestDecode:
    @staticmethod
    def _table(rows, classes=2):
        table = np.zeros((CELLS, 4 + classes), np.float32)
        for i, row in enumerate(rows):
            table[i] = row
        return table

    def test_yolo_boxes_in_picture_pixels(self):
        # A 640x480 picture fills 320x240 of the input: scale 0.5, padding below.
        table = self._table([(0.5, 0.375, 0.25, 0.25, 0.1, 0.9)])
        for out in (table[None], table.T[None]):
            (box,) = detection_model.decode_yolo('yolo', [out], SIZE, (640, 480), 0.5)
            assert box.class_id == 1 and box.score == pytest.approx(0.9)
            assert (box.x0, box.y0, box.x1, box.y1) == pytest.approx((240, 160, 400, 320))

    def test_overlaps_of_one_class_are_one_object(self):
        rows = [
            (0.5, 0.3, 0.2, 0.2, 0.8, 0),
            (0.51, 0.3, 0.2, 0.2, 0.9, 0),
            (0.5, 0.3, 0.2, 0.2, 0, 0.7),
        ]
        boxes = detection_model.decode_yolo(
            'yolo', [self._table(rows)[None]], SIZE, (640, 480), 0.5
        )
        assert [(b.class_id, round(b.score, 2)) for b in boxes] == [(0, 0.9), (1, 0.7)]

    def test_nothing_above_the_score(self):
        out = self._table([(0.5, 0.3, 0.2, 0.2, 0.4, 0)])[None]
        assert detection_model.decode_yolo('yolo', [out], SIZE, (640, 480), 0.5) == []

    def test_slim_boxes(self):
        # Cell 41 of the 8 pixel grid is column 1, row 1: center (12, 12).
        sides, classes = np.zeros((1, CELLS, 4)), np.full((1, CELLS, 3), -9.0)
        sides[0, 41] = (1, 0.5, 2, 3)
        classes[0, 41, 2] = 3.0
        (box,) = detection_model.decode_yolo('slim', [classes, sides], SIZE, (320, 240), 0.5)
        assert box.class_id == 2
        assert (box.x0, box.y0, box.x1, box.y1) == pytest.approx((4, 8, 28, 36))

    def test_ssd_boxes(self):
        details = [_out(1, 3), _out(1, 3, 4), _out(1), _out(1, 3)]
        corners = np.array([[[0.1, 0.2, 0.5, 0.6]] * 3])
        outputs = [np.array([[0.9, 0.3, 0.8]]), corners, np.array([2.0]), np.array([[4, 5, 6]])]
        # The third is past the count, the second below the score.
        (box,) = detection_model.decode_ssd(details, outputs, (100, 200), 0.4)
        assert (box.class_id, box.score) == (4, 0.9)
        assert (box.x0, box.y0, box.x1, box.y1) == pytest.approx((20, 20, 60, 100))


class TestModelFiles:
    def test_names_from_the_metadata(self, tmp_path):
        model = tmp_path / 'm_edgetpu.tflite'
        with zipfile.ZipFile(model, 'w') as z:
            z.writestr('temp/metadata.json', json.dumps({'names': {'0': 'car', '1': 'cone'}}))
        assert detection_model.class_names(model) == {0: 'car', 1: 'cone'}

    def test_names_from_the_file_beside_it(self, tmp_path):
        model = tmp_path / 'm.tflite'
        model.write_bytes(b'TFL3')
        assert detection_model.class_names(model) == {}
        (tmp_path / 'm.txt').write_text('car\n')
        assert detection_model.class_names(model) == {0: 'car'}

    def test_shipped_models_first_with_their_names(self, tmp_path):
        (tmp_path / 'cones_full_integer_quant_edgetpu.tflite').write_bytes(b'x')
        found = detection_model.model_files(student=tmp_path)
        assert [(m.title, m.student) for m in found] == [
            ('Cars', False),
            ('COCO objects', False),
            ('cones', True),
        ]
        assert detection_model.class_names(found[1].path)[2] == 'car'

    def test_safe_name(self):
        assert detection_model.safe_name('../../etc/my model.tflite') == 'my_model.tflite'
        assert detection_model.safe_name('C:\\a\\b.TFLITE') == 'b.tflite'
        for bad in ('model.pt', '..tflite', ''):
            with pytest.raises(ValueError):
                detection_model.safe_name(bad)

    def test_a_file_not_compiled_is_refused(self, tmp_path):
        model = tmp_path / 'm.tflite'
        model.write_bytes(b'TFL3')
        assert 'not compiled' in detection_model.problem(model)

    def test_a_damaged_file_is_refused(self, tmp_path):
        pytest.importorskip('tflite_runtime.interpreter')
        model = tmp_path / 'm.tflite'
        model.write_bytes(b'TFL3' + detection_model.COMPILED_MARK)
        assert detection_model.problem(model) == 'The car cannot read this type of model.'

    def test_the_shipped_models_pass(self):
        pytest.importorskip('tflite_runtime.interpreter')
        for name in detection_model.SHIPPED:
            assert detection_model.problem(MODELS / name) == ''
