"""Shared test helpers: load scripts/*.py by path (scripts/ is not a package)."""

import importlib.util
import os
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest

# Tests never take the car's own drive lease: with no such folder nothing is enforced.
os.environ['RACECAR_DRIVE_LEASE_DIR'] = '/nonexistent/drive-lease'

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
# Script folders searched by load_script, in order.
SCRIPT_DIRS = (SCRIPTS, SCRIPTS / 'calibration', SCRIPTS / 'validation')
# The calibration tools import each other by name.
sys.path.append(str(SCRIPTS / 'calibration'))


def load_script(name: str) -> ModuleType:
    """
    Import scripts/<name>.py and register it in sys.modules under `name`.

    Registration is required: dataclasses resolve annotations through
    sys.modules, and dashboard.py and watchdog.py import sysinfo by that name.
    A module already loaded from the same file is returned as is, so every
    test file sees one module object to monkeypatch.
    """
    path = next((d / f'{name}.py' for d in SCRIPT_DIRS if (d / f'{name}.py').is_file()), None)
    assert path is not None, f'{name}.py not found in {SCRIPT_DIRS}'
    existing = sys.modules.get(name)
    if existing is not None and Path(getattr(existing, '__file__', '') or '').resolve() == path:
        return existing
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def load_dashboard(name: str) -> ModuleType:
    """Import scripts/dashboards/<name>_dashboard/<name>.py, registered as `name`."""
    path = SCRIPTS / 'dashboards' / f'{name}_dashboard' / f'{name}.py'
    existing = sys.modules.get(name)
    if existing is not None and Path(getattr(existing, '__file__', '') or '').resolve() == path:
        return existing
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def load_launch(name: str) -> ModuleType:
    """Import launch/<name>.launch.py (not registered: launch files are read, never imported)."""
    path = SCRIPTS.parent / 'launch' / f'{name}.launch.py'
    spec = importlib.util.spec_from_file_location(f'{name}_launch', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def completed(stdout: str = '', returncode: int = 0, stderr: str = '') -> SimpleNamespace:
    """Stand in for the subprocess.CompletedProcess a fake run returns."""
    return SimpleNamespace(stdout=stdout, returncode=returncode, stderr=stderr)


@pytest.fixture(scope='session', autouse=True)
def _car_profile_session(tmp_path_factory):
    """Point the car profile away from the car's own before module fixtures run."""
    with pytest.MonkeyPatch.context() as mp:
        mp.setenv('RACECAR_CONFIG_DIR', str(tmp_path_factory.mktemp('car_profile_session')))
        yield


@pytest.fixture(autouse=True)
def car_profile_dir(_car_profile_session, tmp_path, monkeypatch):
    """Point the car profile at a temporary folder, so no test touches the car's own."""
    path = tmp_path / 'car_profile'
    monkeypatch.setenv('RACECAR_CONFIG_DIR', str(path))
    return path


@pytest.fixture(scope='session', autouse=True)
def _data_root_session(tmp_path_factory):
    """
    Point the data root at a temporary folder for the whole session.

    Session scope runs before module fixtures that import scripts, which read
    the data root into module constants (LOG_DIR, DATASET).
    """
    from racecar_neo_ros2_driver import data_root

    path = tmp_path_factory.mktemp('data_root')
    with pytest.MonkeyPatch.context() as mp:
        mp.setenv('RACECAR_DATA_DIR', str(path))
        data_root.reset()
        yield path
    data_root.reset()


@pytest.fixture
def data_root_dir(_data_root_session):
    return _data_root_session
