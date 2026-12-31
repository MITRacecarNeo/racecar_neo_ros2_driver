"""Reset on the tuning dashboards: the shipped settings come back over HTTP, whatever is saved."""

from http.server import ThreadingHTTPServer
import json
import threading
import urllib.error
import urllib.request

from conftest import load_dashboard
import pytest
import yaml

APPS = ('teleop', 'linefollow', 'wallfollow', 'markerfollow', 'carfollow')


@pytest.fixture(params=APPS)
def app(request, monkeypatch, tmp_path):
    """One dashboard's module with its server, and its saved settings in a temporary folder."""
    module = load_dashboard(request.param)
    monkeypatch.setattr(module.TUNING, 'path', tmp_path / 'saved.yaml')
    module._params.clear()
    module.TUNING.load()
    module._marks.clear()
    server = ThreadingHTTPServer(('127.0.0.1', 0), module.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield module, f'http://127.0.0.1:{server.server_port}'
    server.shutdown()
    server.server_close()
    module._params.clear()
    module._marks.clear()


def post(url, data=None, origin=None):
    headers = {'Content-Type': 'application/json'}
    if origin:
        headers['Origin'] = origin
    body = json.dumps(data or {}).encode()
    request = urllib.request.Request(url, data=body, headers=headers, method='POST')
    with urllib.request.urlopen(request, timeout=5) as answer:
        return answer.status


def page_settings(module):
    keys = (*module.TUNING.keys, *module.TUNING.text_keys)
    return {k: module._params[k] for k in keys}


def test_reset_gives_the_shipped_settings_after_a_save_and_load_the_saved_ones(app):
    module, url = app
    shipped = page_settings(module)
    assert post(f'{url}/params', {'speed': 0.3}) == 200
    assert post(f'{url}/save') == 200
    saved, text = page_settings(module), module.TUNING.path.read_text()
    assert saved != shipped
    assert post(f'{url}/reset') == 200
    assert page_settings(module) == shipped
    assert module._params['speed'] == 0.0
    assert module.TUNING.path.read_text() == text
    assert post(f'{url}/load') == 200
    assert page_settings(module) == saved


def test_every_setting_of_the_page_is_in_the_shipped_file(app):
    module, _ = app
    shipped = yaml.safe_load(module.TUNING.defaults.read_text())
    assert set(page_settings(module)) <= set(shipped)


def test_reset_from_another_site_changes_nothing(app):
    module, url = app
    post(f'{url}/params', {'speed': 0.3})
    with pytest.raises(urllib.error.HTTPError):
        post(f'{url}/reset', origin='http://other.site')
    assert module._params['speed'] == 0.3


def test_the_page_asks_for_a_reset(app):
    module, _ = app
    name = module.TUNING.defaults.stem
    page = module.TUNING.defaults.with_name(f'{name}.html').read_text()
    assert "function reset() { post('reset'); }" in page
    assert "function loadTune() { post('load'); }" in page
