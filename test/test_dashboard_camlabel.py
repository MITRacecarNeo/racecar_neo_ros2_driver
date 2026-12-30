"""Tests for camlabel.py's dataset download, without a ROS graph or a camera."""

import http.client
import io
import threading
import zipfile

from conftest import load_dashboard
import pytest

cl = load_dashboard('camlabel')


@pytest.fixture
def dataset(tmp_path, monkeypatch):
    for name, path in (
        ('DATASET', tmp_path),
        ('UNLABELED', tmp_path / 'unlabeled'),
        ('IMAGES', tmp_path / 'images'),
        ('LABELS', tmp_path / 'labels'),
    ):
        monkeypatch.setattr(cl, name, path)
    cl._ensure_dataset()
    return tmp_path


@pytest.fixture
def get():
    server = cl.webui.ThreadingHTTPServer(('127.0.0.1', 0), cl.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path):
        c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
        c.request('GET', path)
        r = c.getresponse()
        return r.status, r.headers, r.read()

    yield ask
    server.shutdown()
    server.server_close()


def test_the_download_holds_the_labeled_images_only(dataset, get):
    (dataset / 'unlabeled' / 'u9.jpg').write_bytes(b'new')
    (dataset / 'classes.txt').write_text('car\n')
    (dataset / 'images' / 'img1.jpg').write_bytes(b'one')
    (dataset / 'labels' / 'img1.txt').write_text('0 0.5 0.5 0.1 0.1\n')
    (dataset / 'images' / 'img2.jpg').write_bytes(b'two')  # a negative without a label file
    code, headers, body = get('/dataset.zip')
    assert code == 200 and 'camlabel_dataset.zip' in headers['Content-Disposition']
    with zipfile.ZipFile(io.BytesIO(body)) as z:
        assert sorted(z.namelist()) == [
            'classes.txt',
            'images/img1.jpg',
            'images/img2.jpg',
            'labels/img1.txt',
            'labels/img2.txt',
        ]
        assert z.read('images/img1.jpg') == b'one' and z.read('labels/img2.txt') == b''
        assert z.read('classes.txt') == b'car\n'
    assert not list(dataset.glob('.dataset-*'))  # the working file is gone


def test_nothing_labeled_is_not_a_dataset(dataset, get):
    assert get('/dataset.zip')[0] == 404


def test_the_page_links_the_notebook(dataset, get):
    import json

    info = json.loads(get('/info')[2])
    assert info['notebook'].startswith('https://colab.research.google.com/github/')
    assert info['notebook'].endswith('.ipynb')
