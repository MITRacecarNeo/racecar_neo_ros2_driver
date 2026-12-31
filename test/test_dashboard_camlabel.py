"""Tests for camlabel.py's datasets, labels and download, without a ROS graph or a camera."""

import http.client
import io
import json
import threading
import time
import zipfile

from conftest import load_dashboard
import cv2
import numpy as np
import pytest

cl = load_dashboard('camlabel')
JPEG = cv2.imencode('.jpg', np.zeros((48, 64, 3), np.uint8))[1].tobytes()
BAD_NAMES = ('', ' ', '..', '../x', 'a/b', '.hidden', 'Images', 'unsorted', 'CONES', 'x' * 41)
BAD_NAMES += ('ucounter',)
BOX = {'cls': 'car', 'cx': 0.5, 'cy': 0.5, 'w': 0.1, 'h': 0.2}


@pytest.fixture
def root(tmp_path, monkeypatch):
    monkeypatch.setattr(cl, 'ROOT', tmp_path)
    monkeypatch.setattr(cl, '_live', JPEG)
    cl.make(tmp_path)
    return tmp_path


@pytest.fixture
def web(root):
    server = cl.webui.ThreadingHTTPServer(('127.0.0.1', 0), cl.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
        data = None if body is None else json.dumps(body)
        c.request('GET' if body is None else 'POST', path, data, headers or {})
        r = c.getresponse()
        return r.status, r.headers, r.read()

    yield ask
    server.shutdown()
    server.server_close()


def post(web, path, **body):
    code, _, data = web(path, body)
    return code, json.loads(data)


def info(web, name=''):
    return json.loads(web(f'/info?dataset={name}')[2])


def ids(web, name=''):
    return [p['id'] for p in info(web, name)['pictures']]


class TestDatasets:
    def test_pictures_from_before_datasets_are_unsorted(self, root, web):
        (root / 'unlabeled' / 'u1.jpg').write_bytes(JPEG)
        d = info(web)
        assert d['datasets'] == [{'name': '', 'unlabeled': 1, 'labeled': 0}]
        assert d['pictures'][0]['id'] == 'u1' and d['pictures'][0]['boxes'] is None

    def test_a_snap_goes_to_the_chosen_dataset(self, root, web):
        assert post(web, '/datasets/create', name='  Red   cones ')[1]['name'] == 'Red cones'
        assert post(web, '/snap', dataset='Red cones')[1] == {'ok': True, 'id': 'u1'}
        assert (root / 'Red cones' / 'unlabeled' / 'u1.jpg').read_bytes() == JPEG
        assert ids(web) == [] and ids(web, 'Red%20cones') == ['u1']

    @pytest.mark.parametrize('name', BAD_NAMES)
    def test_names_that_are_refused(self, root, web, name):
        (root / 'ucounter').write_text('0')
        cl.create_dataset('cones')
        before = sorted(root.rglob('*'))
        code, reply = post(web, '/datasets/create', name=name)
        assert code == 409 and reply['message'] and sorted(root.rglob('*')) == before

    @pytest.mark.parametrize('name', ['../..', 'images', 'gone', '/etc', None, 3, ['']])
    def test_only_a_dataset_can_be_named(self, root, web, name):
        for path in ('/snap', '/datasets/delete', '/datasets/rename'):
            code, reply = post(web, path, dataset=name, name='new')
            assert code == 409 and not reply['ok']
        assert not list(root.rglob('*.jpg'))

    def test_rename(self, root, web):
        cl.create_dataset('cones')
        cl.create_dataset('cars')
        cl.snap(root / 'cones', JPEG)
        assert post(web, '/datasets/rename', dataset='cones', name='cars')[0] == 409
        assert post(web, '/datasets/rename', dataset='cones', name='Cones')[1]['name'] == 'Cones'
        assert ids(web, 'Cones') == ['u1'] and not (root / 'cones').exists()
        assert post(web, '/datasets/rename', dataset='', name='x')[0] == 409

    def test_delete_takes_its_own_files_only(self, root, web):
        for name in ('cones', 'cars'):
            cl.create_dataset(name)
            pid = cl.snap(root / name, JPEG)
            cl.save_labels(root / name, pid, [BOX])
        (root / 'cars' / 'images' / 'notes.txt').write_text('mine')
        assert post(web, '/datasets/delete', dataset='cones')[0] == 200
        assert not (root / 'cones').exists()
        assert post(web, '/datasets/delete', dataset='cars')[0] == 409
        assert (root / 'cars' / 'images' / 'img1.jpg').exists()
        assert post(web, '/datasets/delete', dataset='')[0] == 409

    def test_a_gone_dataset_opens_unsorted(self, web):
        assert info(web, 'gone')['open'] == ''


class TestLabels:
    def test_labeling_moves_the_picture_and_keeps_its_place(self, root, web):
        for _ in range(3):
            cl.snap(root, JPEG)
        assert ids(web) == ['u3', 'u2', 'u1']
        assert post(web, '/label', dataset='', id='u2', boxes=[BOX, BOX])[1]['id'] == 'img1'
        assert [(p['id'], p['boxes']) for p in info(web)['pictures']] == [
            ('u3', None),
            ('img1', 2),
            ('u1', None),
        ]
        assert (root / 'labels' / 'img1.txt').read_text() == (
            '0 0.500000 0.500000 0.100000 0.200000\n' * 2
        )

    def test_pictures_taken_at_once_keep_their_order(self, root, web):
        for _ in range(40):
            cl.snap(root, JPEG)
        post(web, '/label', dataset='', id='u20', boxes=[BOX])
        expected = [f'u{n}' for n in range(40, 0, -1)]
        expected[20] = 'img1'
        assert ids(web) == expected

    def test_no_boxes_is_labeled_too(self, root, web):
        cl.snap(root, JPEG)
        post(web, '/label', dataset='', id='u1', boxes=[])
        assert info(web)['pictures'][0]['boxes'] == 0
        assert (root / 'labels' / 'img1.txt').read_text() == ''

    def test_a_labeled_picture_can_be_labeled_again(self, root, web):
        cl.save_labels(root, cl.snap(root, JPEG), [BOX])
        assert post(web, '/label', dataset='', id='img1', boxes=[{**BOX, 'cls': 'cone'}])[0] == 200
        assert json.loads(web('/label?dataset=&id=img1')[2])['boxes'] == [{**BOX, 'cls': 'cone'}]
        assert ids(web) == ['img1'] and info(web)['classes'] == ['car', 'cone']

    def test_a_box_without_a_class_changes_nothing(self, root, web):
        cl.snap(root, JPEG)
        bad = [{**BOX, 'cls': 'new'}, {**BOX, 'cls': ' \n'}]
        assert post(web, '/label', dataset='', id='u1', boxes=bad)[0] == 409
        assert ids(web) == ['u1'] and info(web)['classes'] == []

    def test_a_class_name_stays_on_one_line(self, root, web):
        cl.snap(root, JPEG)
        post(web, '/label', dataset='', id='u1', boxes=[{**BOX, 'cls': 'traffic\nlight'}])
        assert info(web)['classes'] == ['traffic light']


class TestSorting:
    def test_class_numbers_follow_the_names(self, root, web):
        cl.create_dataset('mixed')
        mixed = root / 'mixed'
        cl.save_labels(mixed, cl.snap(mixed, JPEG), [{**BOX, 'cls': 'cone'}])
        cl.save_labels(root, cl.snap(root, JPEG), [BOX, {**BOX, 'cls': 'cone'}])
        cl.snap(root, JPEG)
        assert post(web, '/move', dataset='', to='mixed', ids=['img1', 'u3'])[0] == 200
        assert ids(web) == [] and ids(web, 'mixed') == ['u3', 'img2', 'img1']
        assert [b['cls'] for b in cl.boxes(mixed, 'img2')] == ['car', 'cone']
        assert (mixed / 'labels' / 'img2.txt').read_text().startswith('1 ')
        assert not list((root / 'labels').iterdir())

    def test_unlabeled_numbers_are_never_reused(self, root):
        cl.create_dataset('a')
        cl.move(root, root / 'a', cl.snap(root, JPEG))
        (root / 'ucounter').unlink()  # copied without it
        assert cl.snap(root, JPEG) == 'u2'

    def test_delete_several(self, root, web):
        cl.save_labels(root, cl.snap(root, JPEG), [BOX])
        cl.snap(root, JPEG)
        assert post(web, '/delete', dataset='', ids=['img1', 'u2'])[0] == 200
        assert ids(web) == [] and not (root / 'labels' / 'img1.txt').exists()

    @pytest.mark.parametrize('pid', ['../classes', 'u', 'u1/../u1', 'img9', ''])
    def test_only_a_picture_can_be_named(self, root, web, pid):
        cl.snap(root, JPEG)
        assert post(web, '/delete', dataset='', ids=[pid])[0] == 409 and ids(web) == ['u1']
        assert web(f'/picture?id={pid}')[0] == 404


class TestDownload:
    def test_holds_one_datasets_labeled_pictures(self, root, web):
        cl.create_dataset('Red cones')
        path = root / 'Red cones'
        cl.save_labels(path, cl.snap(path, JPEG), [BOX])
        cl.save_labels(path, cl.snap(path, JPEG), [])
        (path / 'labels' / 'img2.txt').unlink()  # a picture copied in without a label file
        cl.snap(path, JPEG)
        cl.save_labels(root, cl.snap(root, JPEG), [BOX])
        code, headers, body = web('/dataset.zip?dataset=Red%20cones')
        assert code == 200 and 'camlabel_Red_cones.zip' in headers['Content-Disposition']
        with zipfile.ZipFile(io.BytesIO(body)) as z:
            assert sorted(z.namelist()) == [
                'classes.txt',
                'images/img1.jpg',
                'images/img2.jpg',
                'labels/img1.txt',
                'labels/img2.txt',
            ]
            assert z.read('images/img1.jpg') == JPEG and z.read('labels/img2.txt') == b''
            assert z.read('classes.txt') == b'car\n'
        # The server removes its working file just after the last byte is sent.
        deadline = time.monotonic() + 2.0
        while list(root.glob('.dataset-*')) and time.monotonic() < deadline:
            time.sleep(0.01)
        assert not list(root.glob('.dataset-*'))
        assert 'camlabel_dataset.zip' in web('/dataset.zip')[1]['Content-Disposition']

    def test_nothing_labeled_is_not_a_dataset(self, web):
        assert web('/dataset.zip')[0] == 404


def test_another_site_changes_nothing(root, web):
    cl.snap(root, JPEG)
    headers = {'Origin': 'http://elsewhere.test'}
    for path in ('/snap', '/delete', '/datasets/create'):
        body = {'dataset': '', 'ids': ['u1'], 'name': 'x'}
        assert web(path, body, headers)[0] == 403
    assert ids(web) == ['u1'] and cl.dataset_names() == ['']


def test_no_camera_picture(web, monkeypatch):
    monkeypatch.setattr(cl, '_live', b'')
    assert post(web, '/snap', dataset='') == (409, {'ok': False, 'message': 'No camera picture.'})


def test_the_page_and_its_pictures(root, web):
    cl.snap(root, JPEG)
    assert web('/')[0] == 200 and web('/thumb?id=u1')[2][:2] == b'\xff\xd8'
    assert web('/picture?id=u1')[2] == JPEG
    notebook = info(web)['notebook']
    assert notebook.startswith('https://colab.research.google.com/github/')
    assert notebook.endswith('.ipynb')
