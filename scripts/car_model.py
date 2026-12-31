#!/usr/bin/env python3
"""
The car's 3D model file, and a small copy of it for a pane that redraws all the time.

The model is <data root>/models/car/MODEL_NAME, not part of the driver. The
small copy is made on first use and kept beside it: every vertex inside one
CELL_M cube becomes one vertex, and the parts are merged by material, which
takes half a million triangles to about 40 thousand. Part names are lost.

`racecar setup model [FILE or URL]` installs the model of config/car_model.yaml,
from its address there or from a copy, such as another car's
http://<address>:8088/model. A file with another checksum is refused.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
import threading
from typing import Any
import urllib.request

import numpy as np
import yaml

MODEL_NAME = 'racecar_neo_v2_high.glb'
PIN_FILE = Path(__file__).resolve().parent.parent / 'config' / 'car_model.yaml'
TIMEOUT_SEC = 20.0
BLOCK = 1 << 20
MAX_BYTES = 200 * BLOCK
CELL_M = 0.004
SMALL_SUFFIX = '_small1.glb'  # raise the number when the output changes
DTYPES = {5121: '<u1', 5123: '<u2', 5125: '<u4', 5126: '<f4'}
WIDTHS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}
GLB_HEAD, CHUNK_HEAD = struct.Struct('<4sII'), struct.Struct('<I4s')

_LOCK = threading.Lock()


@dataclass
class ModelFile:
    path: Path
    etag: str
    size: int


def model_place() -> Path:
    from racecar_neo_ros2_driver import data_root

    return data_root.data_dir('models/car') / MODEL_NAME


def model_path() -> Path | None:
    path = model_place()
    return path if path.is_file() else None


def install(source: str = '', place: Path | None = None) -> str:
    """Put the pinned model in its place from `source`, a file or an address; return the error."""
    pin = yaml.safe_load(PIN_FILE.read_text())
    place, source = place or model_place(), source or str(pin['url'])
    web = source.startswith(('http://', 'https://'))
    part = place.with_suffix('.part')
    digest, size = hashlib.sha256(), 0
    try:
        place.parent.mkdir(parents=True, exist_ok=True)
        with (
            (
                urllib.request.urlopen(source, timeout=TIMEOUT_SEC)
                if web
                else Path(source).expanduser().open('rb')
            ) as src,
            part.open('wb') as out,
        ):
            while block := src.read(BLOCK):
                size += len(block)
                if size > MAX_BYTES:
                    break
                digest.update(block)
                out.write(block)
        if digest.hexdigest() != pin['sha256']:
            return 'The file is not the 3D car model of this driver.'
        part.replace(place)
    except (OSError, ValueError) as exc:
        return f'Could not {"download" if web else "read"} the 3D car model: {exc}'
    finally:
        part.unlink(missing_ok=True)
    return ''


def file_of(path: Path | None) -> ModelFile | None:
    """Return a model with an ETag from its size and modification time."""
    if path is None:
        return None
    st = path.stat()
    tag = hashlib.sha1(f'{st.st_size}:{st.st_mtime_ns}'.encode()).hexdigest()[:16]
    return ModelFile(path, f'"{tag}"', st.st_size)


def small_path() -> Path | None:
    """Return the small copy, made again when the model changed; None without a usable model."""
    source = model_path()
    if source is None:
        return None
    out = source.with_name(source.stem + SMALL_SUFFIX)
    stamp = source.stat().st_mtime_ns
    with _LOCK:
        if out.is_file() and out.stat().st_mtime_ns == stamp:
            return out
        tmp = out.with_suffix('.tmp')
        try:
            tmp.write_bytes(shrink(source.read_bytes()))
            os.utime(tmp, ns=(stamp, stamp))
            tmp.replace(out)
        except (OSError, ValueError, KeyError, IndexError, struct.error):
            return None
    return out


def send(handler: Any, model: ModelFile | None) -> None:
    """Answer a request for a model: the file, 304 when the browser has it, 404 without one."""
    if model is None:
        handler.send(404, b'no model on this car', 'text/plain')
        return
    fresh = handler.headers.get('If-None-Match') == model.etag
    handler.send(304 if fresh else 200, b'' if fresh else model.path.read_bytes(),
                 'model/gltf-binary', cache='no-cache', headers={'ETag': model.etag})  # fmt: skip


def read_glb(data: bytes) -> tuple[dict[str, Any], bytes]:
    """Return a .glb file's JSON and its binary chunk."""
    if data[:4] != b'glTF':
        raise ValueError('not a .glb file')
    size, _kind = CHUNK_HEAD.unpack_from(data, GLB_HEAD.size)
    start = GLB_HEAD.size + CHUNK_HEAD.size
    end = start + size
    binary = end + CHUNK_HEAD.size
    return json.loads(data[start:end]), data[binary:]


def _accessor(gltf: dict[str, Any], blob: bytes, index: int) -> np.ndarray:
    acc = gltf['accessors'][index]
    view = gltf['bufferViews'][acc['bufferView']]
    width, dtype = WIDTHS[acc['type']], np.dtype(DTYPES[acc['componentType']])
    if view.get('byteStride', dtype.itemsize * width) != dtype.itemsize * width:
        raise ValueError('interleaved model')
    start = view.get('byteOffset', 0) + acc.get('byteOffset', 0)
    return np.frombuffer(blob, dtype, acc['count'] * width, start).reshape(-1, width)


def _matrix(node: dict[str, Any]) -> np.ndarray:
    if 'matrix' in node:
        return np.array(node['matrix'], dtype=float).reshape(4, 4).T
    x, y, z, w = node.get('rotation', (0, 0, 0, 1))
    turn = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])  # fmt: skip
    out = np.eye(4)
    out[:3, :3] = turn * np.array(node.get('scale', (1, 1, 1)))
    out[:3, 3] = node.get('translation', (0, 0, 0))
    return out


def _triangles(gltf: dict[str, Any], blob: bytes) -> Iterator[tuple[int, np.ndarray]]:
    """Yield (material, corners of its triangles) for every mesh, in the model's frame."""
    todo = [(i, np.eye(4)) for i in gltf['scenes'][gltf.get('scene', 0)]['nodes']]
    while todo:
        index, above = todo.pop()
        node = gltf['nodes'][index]
        place = above @ _matrix(node)
        todo += [(child, place) for child in node.get('children', [])]
        for part in gltf['meshes'][node['mesh']]['primitives'] if 'mesh' in node else []:
            points = _accessor(gltf, blob, part['attributes']['POSITION']).astype(float)
            points = points @ place[:3, :3].T + place[:3, 3]
            if 'indices' in part:
                points = points[_accessor(gltf, blob, part['indices']).ravel()]
            yield part.get('material', 0), points


def shrink(data: bytes, cell: float = CELL_M) -> bytes:
    """Return a .glb whose vertices are merged per `cell` meters, one mesh part per material."""
    gltf, blob = read_glb(data)
    groups: dict[int, list[np.ndarray]] = {}
    for material, points in _triangles(gltf, blob):
        groups.setdefault(material, []).append(points)
    chunks: list[bytes] = []
    views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []
    parts = []

    def add(values: np.ndarray, code: int, kind: str, **more: Any) -> int:
        raw = values.astype(DTYPES[code]).tobytes()
        views.append({'buffer': 0, 'byteOffset': sum(map(len, chunks)), 'byteLength': len(raw)})
        chunks.append(raw + b'\0' * (-len(raw) % 4))
        accessors.append({'bufferView': len(views) - 1, 'componentType': code,
                          'count': len(values), 'type': kind, **more})  # fmt: skip
        return len(accessors) - 1

    for material, pieces in sorted(groups.items()):
        points = np.concatenate(pieces)
        _, owner = np.unique(np.floor(points / cell).astype(np.int64), axis=0, return_inverse=True)
        owner = owner.ravel()
        size = np.bincount(owner)
        vertices = np.column_stack([np.bincount(owner, points[:, k]) / size for k in range(3)])
        faces = owner.reshape(-1, 3)
        a, b, c = faces.T
        faces = faces[(a != b) & (b != c) & (a != c)]
        _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
        faces = faces[first]
        if not len(faces):
            continue
        used, faces = np.unique(faces, return_inverse=True)
        vertices = vertices[used].astype(np.float32)
        parts.append({
            'attributes': {'POSITION': add(vertices, 5126, 'VEC3', min=vertices.min(0).tolist(),
                                           max=vertices.max(0).tolist())},
            'indices': add(faces.ravel(), 5125 if len(vertices) > 65535 else 5123, 'SCALAR'),
            **({'material': material} if gltf.get('materials') else {}),
        })  # fmt: skip
    if not parts:
        raise ValueError('no triangles in the model')
    body = b''.join(chunks)
    # Textures are left out: materials keep their plain colors.
    keep = ('name', 'pbrMetallicRoughness', 'emissiveFactor', 'doubleSided')
    materials = [{k: m[k] for k in keep if k in m} for m in gltf.get('materials', [])]
    for m in materials:
        color = m.get('pbrMetallicRoughness') or {}
        m['pbrMetallicRoughness'] = {k: v for k, v in color.items() if k.endswith('Factor')}
    head = json.dumps({
        'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': [0]}],
        'nodes': [{'mesh': 0}], 'meshes': [{'primitives': parts}], 'accessors': accessors,
        'bufferViews': views, 'buffers': [{'byteLength': len(body)}],
        **({'materials': materials} if materials else {}),
    }).encode()  # fmt: skip
    head += b' ' * (-len(head) % 4)
    total = GLB_HEAD.size + 2 * CHUNK_HEAD.size + len(head) + len(body)
    return b''.join((GLB_HEAD.pack(b'glTF', 2, total), CHUNK_HEAD.pack(len(head), b'JSON'), head,
                     CHUNK_HEAD.pack(len(body), b'BIN\0'), body))  # fmt: skip


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar setup model', description="Install the car's 3D model for Car Profile."
    )
    parser.add_argument(
        'source', nargs='?', default='', help='a file or an address to take it from'
    )
    error = install(parser.parse_args(argv).source)
    print(error or '3D car model installed.', file=sys.stderr if error else sys.stdout)
    return 1 if error else 0


if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    sys.exit(main())
