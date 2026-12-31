"""Tests for scripts/car_model.py: the small copy of the car's 3D model."""

import hashlib
import json
import os

from conftest import load_script
import numpy as np
import pytest

cm = load_script('car_model')


def grid_glb(n=50, node=None):
    """Return a flat 1 m sheet of n x n squares as a .glb, under `node`'s placement."""
    x, y = np.meshgrid(np.linspace(0, 1, n + 1), np.linspace(0, 1, n + 1))
    points = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)]).astype('<f4').tobytes()
    corner = (np.arange(n)[:, None] * (n + 1) + np.arange(n)).ravel()
    faces = np.concatenate([np.column_stack([corner, corner + 1, corner + n + 2]),
                            np.column_stack([corner, corner + n + 2, corner + n + 1]),
                            ])  # fmt: skip
    raw = faces.astype('<u4').tobytes()
    doc = {
        'asset': {'version': '2.0'}, 'scenes': [{'nodes': [0]}],
        'nodes': [{'children': [1], **(node or {})}, {'mesh': 0}],
        'meshes': [{'primitives': [{'attributes': {'POSITION': 0}, 'indices': 1, 'material': 0}]}],
        'materials': [{'name': 'red', 'pbrMetallicRoughness': {
            'baseColorFactor': [1, 0, 0, 1], 'baseColorTexture': {'index': 0}}}],
        'accessors': [
            {'bufferView': 0, 'componentType': 5126, 'count': x.size, 'type': 'VEC3'},
            {'bufferView': 1, 'componentType': 5125, 'count': faces.size, 'type': 'SCALAR'}],
        'bufferViews': [{'buffer': 0, 'byteLength': len(points)},
                        {'buffer': 0, 'byteOffset': len(points), 'byteLength': len(raw)}],
        'buffers': [{'byteLength': len(points) + len(raw)}],
    }  # fmt: skip
    head = json.dumps(doc).encode()
    head += b' ' * (-len(head) % 4)
    body = points + raw
    return (cm.GLB_HEAD.pack(b'glTF', 2, 28 + len(head) + len(body))
            + cm.CHUNK_HEAD.pack(len(head), b'JSON') + head
            + cm.CHUNK_HEAD.pack(len(body), b'BIN\0') + body)  # fmt: skip


def corners(data):
    gltf, blob = cm.read_glb(data)
    return np.concatenate([p for _, p in cm._triangles(gltf, blob)]).reshape(-1, 3, 3)


def area(tri):
    return 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)


class TestShrink:
    def test_fewer_triangles_same_surface(self):
        full = grid_glb()
        small = corners(cm.shrink(full, cell=0.1))
        assert len(corners(full)) == 5000 and len(small) < 300
        assert area(small).sum() == pytest.approx(1.0, abs=0.12)
        assert np.abs(small[..., 2]).max() == 0

    def test_placement_is_kept(self):
        # A quarter turn about z, twice the size, moved up: x runs along y.
        node = {
            'translation': [0, 0, 3],
            'rotation': [0, 0, 0.5**0.5, 0.5**0.5],
            'scale': [2, 2, 2],
        }
        points = corners(cm.shrink(grid_glb(node=node), cell=0.01)).reshape(-1, 3)
        assert points.min(0) == pytest.approx([-2, 0, 3], abs=0.01)
        assert points.max(0) == pytest.approx([0, 2, 3], abs=0.01)

    def test_file_is_whole(self):
        data = cm.shrink(grid_glb(), cell=0.1)
        gltf, blob = cm.read_glb(data)
        assert int.from_bytes(data[8:12], 'little') == len(data)
        assert gltf['buffers'][0]['byteLength'] == len(blob)
        # The color stays; a texture the file no longer holds does not.
        assert gltf['materials'][0]['pbrMetallicRoughness'] == {'baseColorFactor': [1, 0, 0, 1]}


class TestSmallPath:
    @pytest.fixture
    def source(self, tmp_path, monkeypatch):
        path = tmp_path / cm.MODEL_NAME
        path.write_bytes(grid_glb())
        monkeypatch.setattr(cm, 'model_path', lambda: path)
        return path

    def test_made_once_until_the_model_changes(self, source, monkeypatch):
        calls, real = [], cm.shrink
        monkeypatch.setattr(cm, 'shrink', lambda data: calls.append(1) or real(data))
        out = cm.small_path()
        assert cm.small_path() == out and out.parent == source.parent and len(calls) == 1
        os.utime(source, (1, 1))
        assert cm.small_path() == out and len(calls) == 2

    def test_none_without_a_usable_model(self, source, monkeypatch):
        source.write_bytes(b'not a model')
        assert cm.small_path() is None
        monkeypatch.setattr(cm, 'model_path', lambda: None)
        assert cm.small_path() is None and cm.file_of(None) is None


def test_the_real_model():
    source = cm.model_path()
    if source is None:
        pytest.skip('no model on this machine')
    data = cm.shrink(source.read_bytes())
    tri = corners(data)
    assert len(data) < 1_000_000 and 20_000 < len(tri) < 80_000
    full = corners(source.read_bytes()).reshape(-1, 3)
    assert np.abs(tri.reshape(-1, 3).min(0) - full.min(0)).max() < 2 * cm.CELL_M
    assert np.abs(tri.reshape(-1, 3).max(0) - full.max(0)).max() < 2 * cm.CELL_M


class TestInstall:
    @pytest.fixture
    def place(self, tmp_path, monkeypatch):
        """Pin the bytes b'model'; return where the model goes."""
        pin = tmp_path / 'pin.yaml'
        digest = hashlib.sha256(b'model').hexdigest()
        pin.write_text(f'url: http://127.0.0.1:9/model\nsha256: {digest}\n')
        monkeypatch.setattr(cm, 'PIN_FILE', pin)
        return tmp_path / 'models' / 'car' / cm.MODEL_NAME

    def test_from_a_file(self, place, tmp_path):
        source = tmp_path / 'copy.glb'
        source.write_bytes(b'model')
        assert cm.install(str(source), place) == ''
        assert place.read_bytes() == b'model'
        assert [p.name for p in place.parent.iterdir()] == [cm.MODEL_NAME]

    def test_another_file_is_refused_and_the_old_model_stays(self, place, tmp_path):
        place.parent.mkdir(parents=True)
        place.write_bytes(b'old')
        source = tmp_path / 'copy.glb'
        source.write_bytes(b'other')
        assert 'not the 3D car model' in cm.install(str(source), place)
        assert place.read_bytes() == b'old'
        assert [p.name for p in place.parent.iterdir()] == [cm.MODEL_NAME]

    def test_a_larger_file_than_the_limit_is_refused(self, place, tmp_path, monkeypatch):
        monkeypatch.setattr(cm, 'MAX_BYTES', 3)
        source = tmp_path / 'copy.glb'
        source.write_bytes(b'model')
        assert cm.install(str(source), place)
        assert not place.exists()

    def test_no_connection_and_no_file_are_named(self, place, tmp_path):
        assert cm.install('', place).startswith('Could not download')
        assert cm.install(str(tmp_path / 'none.glb'), place).startswith('Could not read')
        assert not place.exists()

    def test_the_shipped_pin_is_a_release_file(self):
        pin = cm.yaml.safe_load(cm.PIN_FILE.read_text())
        assert pin['url'].endswith(f'/{cm.MODEL_NAME}') and len(pin['sha256']) == 64
