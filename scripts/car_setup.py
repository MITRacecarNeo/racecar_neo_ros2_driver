#!/usr/bin/env python3
"""
Guided first setup of a car, behind `racecar setup car`.

After `setup_all.sh` and its reboot, this walks a new car through every step
that needs a person, in order: hardware, the NVMe drive, identity and
hostname, the access point, a reboot, firmware, software extras, the ESC,
measurements, the car record, calibration, health, and a backup. Each step has a check
that reads the car's state, so the checklist shows what is already done and
the tool can stop and start again at any point. A step is done when its check
passes or the operator marks it done (`racecar setup car done STEP`).

The state lives in the car profile's car.yaml under `setup:` (step: when, and
whether the check or the operator closed it); the car record under `record:`.
The 8080 apps page keeps every app outside the Core group closed until every
step is done (setup_complete).

    racecar setup car             the checklist, then the next open step
    racecar setup car status      the checklist only
    racecar setup car STEP        run one step
    racecar setup car done STEP   mark a step done
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import socket
import subprocess
import sys
import time
from typing import Any
import urllib.request

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from racecar_neo_ros2_driver import car_profile, data_root, fileio  # noqa: E402, I100
from racecar_neo_ros2_driver.check_words import STEP_NAMES  # noqa: E402
from racecar_neo_ros2_driver.paths import config_dir, student_library  # noqa: E402
from racecar_neo_ros2_driver.term import paint, use_color  # noqa: E402
import car_model  # noqa: E402, I100
import sysinfo  # noqa: E402

HOSTNAME_BASE = 'racecar-neo'
NETWORKING_FILE = 'networking' + '.env'  # racecar setup networking writes it
MAX_CAR_ID = 54  # eth0 is 192.168.52.(200 + id)
STAMP = '%Y-%m-%d %H:%M'
HOME_PORT = 8080
FIRMWARE_REPO = 'https://github.com/MITRacecarNeo/racecar-pit-firmware'
FLASH_TOOL = 'teensy_loader_cli'
FLASH_TRIES = 3  # the first write after the soft reboot often fails
FLASH_RETRY_SEC = 2.0
FLASH_READBACK_SEC = 30.0
DOWNLOAD_TIMEOUT_SEC = 30.0
# The step prompt, in racecar calibrate's option form.
STEP_PROMPT = 'Press Enter to run or confirm a step, d to mark done, s to skip, and q to stop'

# The fleet build (handbook calibration page, car record); defaults for the
# record prompts.
RECORD_FIELDS: tuple[tuple[str, str, str], ...] = (
    ('esc_model', 'ESC model (label)', 'Hobbywing QuicRun 10BL60 G2 Sensored'),
    (
        'esc_program',
        'ESC program settings (program card, items 1 to 12)',
        '3,4,3,5,3,2,1,2,1,9,1,1',
    ),
    ('esc_calibration_date', 'ESC throttle calibration date', ''),
    ('motor', 'Motor (label)', 'LCE019 DPM 2845 sensored'),
    ('pinion', 'Pinion (label)', 'L6200, 17T'),
    ('spur', 'Spur gear', 'LC Racing L6005 slipper spur, 60T, 0.5 module'),
    ('servo', 'Servo (label)', 'L6094 Batan D135F'),
    ('boost_converter', 'Boost converter (board label)', 'Pololu U3V70F9 (9 V, 7 A)'),
    ('pi_regulator', 'Pi regulator (board label)', 'Pololu D24V90F5 (5 V, 9 A)'),
    ('battery', 'Battery (label)', 'Gens ace 5000 mAh 2S 7.4 V 60C short-size'),
    ('idle_current', 'Idle battery current (optional; 8080 Current chip, car on a stand)', ''),
)
# Fields the record may leave empty.
OPTIONAL_FIELDS = ('idle_current',)
# Fields the ESC step fills; the record step asks the rest.
ESC_FIELDS = ('esc_model', 'esc_program', 'esc_calibration_date')

# frames.yaml keys the operator may change from the stock geometry.
MEASURED_FRAMES: tuple[tuple[str, str], ...] = (
    ('laser_x_mm', 'Lidar center ahead of the rear axle (mm)'),
    ('laser_z_mm', 'Lidar scan plane above the floor (mm)'),
    ('camera_front_x_mm', 'Camera front face ahead of the rear axle (mm)'),
    ('imu_x_mm', 'LSM9DS1 IMU center ahead of the rear axle (mm)'),
    ('imu_y_mm', 'LSM9DS1 IMU center left of the car center (mm)'),
    ('imu_z_mm', 'LSM9DS1 IMU above the floor (mm)'),
)


@dataclass(frozen=True)
class Result:
    done: bool
    detail: str
    # The check could not read the car (a service restarting, say): a step
    # already done stays done.
    unknown: bool = False


@dataclass(frozen=True)
class Step:
    key: str
    title: str
    check: Callable[[Car], Result]
    run: Callable[[Car], int]


# -- the car's state ----------------------------------------------------------


class Car:
    """What the checks read, each read once per run."""

    def __init__(self, run: Callable[..., Any] = subprocess.run) -> None:
        self.run = run
        self._cache: dict[str, Any] = {}

    def _once(self, key: str, read: Callable[[], Any]) -> Any:
        if key not in self._cache:
            self._cache[key] = read()
        return self._cache[key]

    def info(self) -> dict[str, Any]:
        return self._once('info', lambda: car_profile.read_yaml(car_yaml()))

    def car_id(self) -> int | None:
        value = self.info().get('id')
        return value if isinstance(value, int) else None

    def hostname(self) -> str:
        return self._once('hostname', socket.gethostname)

    def static_hostname(self) -> str:
        return self._once('static_hostname', lambda: read_text(Path('/etc/hostname')).strip())

    def networking(self) -> dict[str, str]:
        path = car_profile.profile_dir() / NETWORKING_FILE
        return self._once('net', lambda: fileio.read_keyvals(path))

    def active_connections(self) -> list[str]:
        argv = ['nmcli', '-t', '-f', 'NAME', 'connection', 'show', '--active']
        return self._once('nm', lambda: sysinfo.run_cmd(argv).split())

    def about(self) -> dict[str, Any]:
        return self._once('about', lambda: fetch_json(f'http://127.0.0.1:{HOME_PORT}/api/about'))

    def data_root(self) -> str:
        return self._once('root', lambda: read_text(data_root.RUN_FILE).strip())

    def drive(self) -> Any:
        import racecar_disk

        return self._once('drive', racecar_disk.read_drive)

    def drive_state(self) -> str:
        import racecar_disk

        return racecar_disk.situation(self.drive())

    def calibrations(self) -> dict[str, str]:
        """Return each calibration's state: calibrated, stock or default."""
        rows = self._once('cal', lambda: load_calibrate().status_rows(config_dir()))
        return {key: state for key, state, _ in rows}


def load_calibrate() -> Any:
    folder = str(HERE / 'calibration')
    if folder not in sys.path:
        sys.path.insert(0, folder)
    import calibrate

    return calibrate


def car_yaml() -> Path:
    return car_profile.profile_dir() / 'car.yaml'


def read_text(path: Path) -> str:
    try:
        return path.read_text()
    except OSError:
        return ''


def fetch_json(url: str) -> dict[str, Any]:
    try:
        with urllib.request.urlopen(url, timeout=2) as r:  # noqa: S310  local page
            return dict(json.loads(r.read()))
    except (OSError, ValueError):
        return {}


def pinned() -> dict[str, Any]:
    return car_profile.read_yaml(config_dir() / 'firmware.yaml')


def update_car(values: dict[str, Any]) -> Path:
    """Merge `values` into car.yaml (nested one level), keeping the rest."""
    data = car_profile.read_yaml(car_yaml())
    for key, value in values.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict):
            data[key] = {**data[key], **value}
        else:
            data[key] = value
    return car_profile.write_text(
        car_yaml(),
        '# This car. Written by racecar setup car and racecar profile.\n'
        + yaml.safe_dump(data, sort_keys=False),
    )


# Answers from the command line (--set KEY=VALUE), by field key; a step asks
# only for what is not here.
ANSWERS: dict[str, str] = {}


def ask(prompt: str, default: str = '', key: str = '') -> str:
    if key in ANSWERS:
        print(f'{prompt}: {ANSWERS[key]}')
        return ANSWERS[key]
    shown = f' [{default}]' if default else ''
    try:
        answer = input(f'{prompt}{shown}: ').strip()
    except EOFError:
        answer = ''
    return answer or default


def shell(*argv: str) -> int:
    """Run a racecar command in the operator's terminal; return its exit code."""
    tool = HERE / 'racecar-tool.sh'
    cmd = f'source {tool}; racecar ' + ' '.join(argv)
    return subprocess.run(['bash', '-c', cmd], check=False).returncode


# -- checks ---------------------------------------------------------------------


def check_identity(car: Car) -> Result:
    info, car_id = car.info(), car.car_id()
    if not info.get('name') or car_id is None:
        return Result(False, 'not set')
    want = f'{HOSTNAME_BASE}-{car_id}'
    if car.static_hostname() != want:
        return Result(False, f'hostname not set to {want}')
    nickname = f' ({info["nickname"]})' if info.get('nickname') else ''
    return Result(True, f'{info["name"]}{nickname}, number {car_id}, {want}')


def check_hardware(car: Car) -> Result:
    import diagnose

    bad = [c for c in diagnose.check_devices() if c.status == diagnose.FAIL]
    if bad:
        return Result(False, 'missing: ' + ', '.join(f'{c.name} ({c.detail})' for c in bad))
    return Result(True, '')


DRIVE_STATES = {
    'none': 'no drive found',
    'ready': 'not in use',
    'ours': 'not mounted',
    'blank': 'blank drive',
    'other': 'holds other data',
}


def check_nvme(car: Car) -> Result:
    state, root = car.drive_state(), car.data_root()
    if state == 'ready' and root.startswith('/mnt/nvme'):
        return Result(True, root)
    return Result(False, DRIVE_STATES[state])


def check_access_point(car: Car) -> Result:
    car_id, net = car.car_id(), car.networking()
    if car_id is None:
        return Result(False, 'needs the car number')
    if net.get('RACECAR_AP_ID') != str(car_id):
        other = net.get('RACECAR_AP_ID')
        return Result(False, f'set for car {other}' if other else 'not set up')
    if 'racecar-neo-ap' not in car.active_connections():
        return Result(False, 'not running')
    return Result(True, f'racecar-neo-{car_id}')


def reboot_reasons(car: Car) -> list[str]:
    reasons = []
    if car.static_hostname() and car.static_hostname() != car.hostname():
        reasons.append('the new hostname')
    fstab = read_text(Path('/etc/fstab'))
    waiting = '/mnt/nvme' in fstab and not car.data_root().startswith('/mnt/nvme')
    if waiting or data_root.REBOOT_FILE.exists():
        reasons.append('the NVMe drive')
    return reasons


def check_reboot(car: Car) -> Result:
    reasons = reboot_reasons(car)
    if reasons:
        return Result(False, 'needed for ' + ' and '.join(reasons))
    return Result(True, '')


def check_firmware(car: Car) -> Result:
    want = str(pinned().get('teensy', {}).get('version', ''))
    if not want:
        return Result(False, 'required version unknown. Run racecar build in a terminal')
    have = car.about().get('firmware')
    if not have:
        return Result(False, 'no version read. Restart teleop', unknown=True)
    if have != want:
        return Result(False, f'{have} installed, {want} needed')
    return Result(True, have)


def check_esc(car: Car) -> Result:
    record = car.info().get('record') or {}
    missing = [f for f in ESC_FIELDS if not record.get(f)]
    if missing:
        return Result(False, 'not recorded')
    return Result(True, f'recorded, throttle calibration {record["esc_calibration_date"]}')


def realsense_firmware() -> str:
    log = fileio.latest_log_dir()
    text = read_text(log / 'teleop.log') if log else ''
    found = re.findall(r'Device FW version: ([0-9.]+)', text)
    return found[-1] if found else ''


def older(have: str, want: str) -> bool:
    """Return whether version `have` is older than `want`; False when either is unknown."""
    if not have or not want:
        return False
    return [int(n) for n in have.split('.')] < [int(n) for n in want.split('.')]


def check_extras(car: Car) -> Result:
    problems = []
    if student_library() is None:
        problems.append('student library not installed')
    want = str(pinned().get('realsense', {}).get('version', ''))
    have = realsense_firmware()
    if older(have, want):
        problems.append(f'camera firmware {have} installed, {want} needed')
    if problems:
        return Result(False, ', '.join(problems))
    return Result(True, '')


def check_measurements(car: Car) -> Result:
    return Result(False, 'not confirmed')


def open_calibrations(car: Car) -> list[str]:
    """Return the required calibrations with no values, stock or measured."""
    optional = {s.key for s in load_calibrate().STEPS if s.optional}
    return [k for k, s in car.calibrations().items() if s == 'default' and k not in optional]


def stock_choices(car: Car) -> list[str]:
    """Return the calibrations without values that have stock ones."""
    stock = load_calibrate().stock
    return [k for k, s in car.calibrations().items() if s == 'default' and stock.values(k)]


def check_calibration(car: Car) -> Result:
    left = open_calibrations(car)
    if left:
        return Result(False, 'not calibrated: ' + ', '.join(STEP_NAMES[k] for k in left))
    on_stock = [STEP_NAMES[k] for k, state in car.calibrations().items() if state == 'stock']
    return Result(True, f'stock values: {", ".join(on_stock)}' if on_stock else '')


HEALTH_NEEDED = ('power', 'link')
HEALTH_GROUPS = (*HEALTH_NEEDED, 'nvme')


def newest_health(root: Path) -> dict[str, tuple[str, bool]]:
    """Return (time, failed) of each health check from this car's newest report that holds it."""
    found: dict[str, tuple[str, bool]] = {}
    for path in sorted(root.glob('*/report.json'), reverse=True):
        try:
            report = dict(json.loads(path.read_text()))
        except (OSError, ValueError):
            continue
        if not sysinfo.own_report(report):
            continue
        for group in HEALTH_GROUPS:
            mine = [c for c in report.get('checks', []) if c.get('group') == group]
            if mine and group not in found:
                failed = any(c.get('status') == 'FAIL' for c in mine)
                found[group] = (str(report.get('time', '')), failed)
        if len(found) == len(HEALTH_GROUPS):
            break
    return found


def check_health(car: Car) -> Result:
    from racecar_neo_ros2_driver.data_root import data_dir

    found = newest_health(data_dir('health'))
    failed = [f'{group} failed ({when})' for group, (when, bad) in found.items() if bad]
    if failed:
        return Result(False, ', '.join(failed))
    missing = [group for group in HEALTH_NEEDED if group not in found]
    if missing:
        return Result(False, f'{" and ".join(missing)} not run')
    return Result(True, f'passed {min(when for when, _ in found.values())}')


def check_record(car: Car) -> Result:
    record = car.info().get('record') or {}
    missing = [
        key for key, _, _ in RECORD_FIELDS if key not in OPTIONAL_FIELDS and not record.get(key)
    ]
    if missing:
        return Result(False, f'{len(missing)} field{"" if len(missing) == 1 else "s"} empty')
    return Result(True, '')


def check_finish(car: Car) -> Result:
    backup = (car.info().get('setup') or {}).get('finish', {}).get('backup')
    if not backup:
        return Result(False, 'not made')
    return Result(True, str(backup))


# -- runs ------------------------------------------------------------------------


def run_identity(car: Car) -> int:
    info = car.info()
    name = ask('Car name', str(info.get('name') or ''), 'name')
    nickname = ask('Nickname (optional)', str(info.get('nickname') or ''), 'nickname')
    while True:
        raw = ask(f'Car number (0 to {MAX_CAR_ID})',
                  '' if car.car_id() is None else str(car.car_id()), 'id')  # fmt: skip
        if raw.isdigit() and int(raw) <= MAX_CAR_ID:
            car_id = int(raw)
            break
        print(f'Type a number from 0 to {MAX_CAR_ID}.')
        if 'id' in ANSWERS:
            return 2
    update_car({'name': name, 'nickname': nickname, 'id': car_id})
    host = f'{HOSTNAME_BASE}-{car_id}'
    print(f'Hostname: {host}')
    code = subprocess.run(['sudo', 'hostnamectl', 'set-hostname', host], check=False).returncode
    if code == 0:
        hosts = read_text(Path('/etc/hosts'))
        line = f'127.0.1.1\t{host}'
        new = re.sub(r'^127\.0\.1\.1\s.*$', line, hosts, flags=re.M)
        if new == hosts and line not in hosts:
            new = hosts.rstrip('\n') + f'\n{line}\n'
        if new != hosts:
            subprocess.run(['sudo', 'tee', '/etc/hosts'], input=new, text=True,
                           stdout=subprocess.DEVNULL, check=False)  # fmt: skip
        print(f'Car address: http://{host}.local:{HOME_PORT}')
    return code


def run_hardware(car: Car) -> int:
    print('Turn the car off before you fit a part.')
    print('If the controller is missing, unplug its receiver and plug it back in.')
    return shell('status', '--quick', '--section', 'devices')


def run_nvme(car: Car) -> int:
    if 'serial' not in ANSWERS:
        return shell('disk', 'setup')
    argv = ['--yes']
    if ANSWERS.get('erase') == 'y':
        argv.append(f'--erase={shlex.quote(ANSWERS["serial"])}')
    if ANSWERS.get('copy') == 'y':
        argv.append('--copy')
    return shell('disk', 'setup', *argv)


def run_access_point(car: Car) -> int:
    if car.car_id() is None:
        print('Run the identity step first: racecar setup car identity')
        return 1
    return shell('setup', 'networking', f'--id={car.car_id()}')


def run_reboot(car: Car) -> int:
    if ANSWERS.get('reboot') == 'yes':
        print('Rebooting.')
        return subprocess.run(['sudo', 'reboot'], check=False).returncode
    print('Run: sudo reboot')
    print('Then run: racecar setup car')
    return 0


def firmware_release(tag: str) -> tuple[str, str, str]:
    """Return the .hex name, its URL and the SHA256SUMS URL of a firmware release."""
    name = f'racecar-pit-firmware-{tag}-teensy41.hex'
    base = f'{FIRMWARE_REPO}/releases/download/{tag}'
    return name, f'{base}/{name}', f'{base}/SHA256SUMS'


def checksum_ok(data: bytes, sums: str, name: str) -> bool:
    """Return True when SHA256SUMS lists `name` with the digest of `data`."""
    digest = hashlib.sha256(data).hexdigest()
    for line in sums.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1].lstrip('*') == name:
            return parts[0].lower() == digest
    return False


def download(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=DOWNLOAD_TIMEOUT_SEC) as r:  # noqa: S310  pinned URL
        return bytes(r.read())


def run_firmware(car: Car) -> int:
    from racecar_neo_ros2_driver.data_root import data_dir

    want = pinned().get('teensy', {})
    version, tag = str(want.get('version', '')), str(want.get('tag', ''))
    if not tag:
        print('No firmware release is pinned. Run: racecar build')
        return 1
    name, hex_url, sums_url = firmware_release(tag)
    print('Connect the Teensy USB cable to the Pi.')
    print(f'Downloading firmware {version}.')
    try:
        data, sums = download(hex_url), download(sums_url).decode()
    except OSError as exc:
        print(f'Download failed: {exc}. Connect the car to the internet.')
        return 1
    if not checksum_ok(data, sums, name):
        print('The downloaded file does not match its checksum. Nothing was flashed.')
        return 1
    path = data_dir('firmware') / name
    path.write_bytes(data)
    if shutil.which(FLASH_TOOL) is None:
        print('Installing the flashing tool.')
        code = subprocess.run(
            ['sudo', 'apt-get', 'install', '-y', 'teensy-loader-cli'], check=False
        ).returncode
        if code != 0:
            return code
    for attempt in range(1, FLASH_TRIES + 1):
        print(f'Flashing, try {attempt} of {FLASH_TRIES}.')
        code = subprocess.run(
            [FLASH_TOOL, '--mcu=TEENSY41', '-w', '-s', '-v', str(path)], check=False
        ).returncode
        if code == 0:
            break
        time.sleep(FLASH_RETRY_SEC)
    else:
        print('Flashing failed. Check the Teensy USB cable.')
        return 1
    print('Waiting for the board to start.')
    deadline = time.monotonic() + FLASH_READBACK_SEC
    while time.monotonic() < deadline:
        if fetch_json(f'http://127.0.0.1:{HOME_PORT}/api/about').get('firmware') == version:
            print(f'Firmware {version} is running.')
            return 0
        time.sleep(1.0)
    print('The board did not report the new version. Restart teleop.')
    return 1


def run_esc(car: Car) -> int:
    print('Set up the ESC as the handbook calibration page shows.')
    print('Then enter its values.')
    record = car.info().get('record') or {}
    values = {
        key: ask(label, str(record.get(key) or default), key)
        for key, label, default in RECORD_FIELDS
        if key in ESC_FIELDS
    }
    if not values.get('esc_calibration_date'):
        values['esc_calibration_date'] = datetime.now().strftime('%Y-%m-%d')
    update_car({'record': values})
    return 0


def run_extras(car: Car) -> int:
    code = 0
    if student_library() is None:
        code |= shell('library', 'install')
    want = str(pinned().get('realsense', {}).get('version', ''))
    if older(realsense_firmware(), want):
        code |= shell('setup', 'realsense')
    if car_model.model_path() is None:
        # The page works without the model, so the step is done without it too.
        shell('setup', 'model')
    return code


def run_measurements(car: Car) -> int:
    from racecar_neo_ros2_driver.frames import load_frames

    stock = load_frames(config_dir())
    print('Stock geometry:')
    for key, label in MEASURED_FRAMES:
        print(f'  {label}: {stock.get(key)}')
    keep = not ask('Keep the stock geometry? [Y/n]', '', 'stock').lower().startswith('n')
    if not keep:
        changed = {}
        for key, label in MEASURED_FRAMES:
            raw = ask(label, str(stock.get(key)), key)
            try:
                value = float(raw)
            except ValueError:
                print(f'Not a number. {label} stays {stock.get(key)}.')
                continue
            if value != stock.get(key):
                changed[key] = value
        if changed:
            car_profile.write_values(
                'frames', changed, '# Per-car values; written by racecar setup car.\n'
            )
            print('To apply it, run: racecar service restart teleop')
    mark(car, 'measurements', 'user', note='stock' if keep else 'measured')
    return 0


def run_calibration(car: Car) -> int:
    choices = stock_choices(car)
    if choices:
        names = ', '.join(STEP_NAMES[k] for k in choices)
        print('Calibrating every step by hand takes up to 30 minutes.')
        answer = ask(f'Use the stock values for {names}? [Y/n]', '', 'stock').lower()
        if not answer.startswith('n'):
            code = shell('calibrate', 'stock', *choices, '--yes')
            if code or 'stock' in ANSWERS:
                return code
            car = Car(car.run)
    left = open_calibrations(car)
    code = shell('calibrate', *left) if left else 0
    return code or shell('calibrate', 'check')


def run_health(car: Car) -> int:
    return shell('health')


def run_record(car: Car) -> int:
    record = car.info().get('record') or {}
    values = {}
    for key, label, default in RECORD_FIELDS:
        if key in ESC_FIELDS:
            continue
        values[key] = ask(label, str(record.get(key) or default), key)
    update_car({'record': values})
    return 0


def run_finish(car: Car) -> int:
    from racecar_neo_ros2_driver.data_root import data_dir

    folder = data_dir('profile-backups')
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f'{datetime.now():%Y%m%d_%H%M%S}_profile.tar.gz'
    car_profile.export(path)
    update_car({'setup': {'finish': {'done': now(), 'by': 'check', 'backup': str(path)}}})
    print(f'Profile backup: {path}')
    return shell('status', '--quick')


# In order: groups on the page follow one another in the same sequence.
STEPS: tuple[Step, ...] = (
    Step('hardware', 'Hardware connection check', check_hardware, run_hardware),
    Step('nvme', 'NVMe data drive', check_nvme, run_nvme),
    Step('identity', 'Car identity', check_identity, run_identity),
    Step('access_point', 'Access point', check_access_point, run_access_point),
    Step('reboot', 'Reboot', check_reboot, run_reboot),
    Step('firmware', 'Teensy firmware', check_firmware, run_firmware),
    Step('extras', 'Student library and camera firmware', check_extras, run_extras),
    Step('esc', 'ESC setup', check_esc, run_esc),
    Step('measurements', 'Car geometry', check_measurements, run_measurements),
    Step('record', 'Car record', check_record, run_record),
    Step('calibration', 'Car calibration', check_calibration, run_calibration),
    Step('health', 'Hardware health check', check_health, run_health),
    Step('finish', 'Profile backup', check_finish, run_finish),
)
STEP_KEYS = [s.key for s in STEPS]
# The Car Profile Setup page: one column per group, (title, icon, steps).
STEP_GROUPS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    ('Hardware', 'board', ('hardware', 'nvme')),
    ('Identity and Network', 'wifi', ('identity', 'access_point', 'reboot')),
    ('Software', 'code', ('firmware', 'extras')),
    ('Car Details', 'car', ('esc', 'measurements', 'record')),
    ('Calibration', 'target', ('calibration',)),
    ('Finish', 'check', ('health', 'finish')),
)
# Steps that wait for others.
NEEDS = {
    'access_point': ('identity',),
    'finish': tuple(k for k in STEP_KEYS if k != 'finish'),
}
# About how long each step takes, shown before it runs.
STEP_TIME = {
    'identity': 'about 5 seconds',
    'hardware': 'about 10 seconds',
    'nvme': 'about 1 minute',
    'access_point': 'about 30 seconds',
    'reboot': 'about 1 minute',
    'firmware': 'about 1 minute',
    'extras': '2 to 5 minutes',
    'esc': 'about 15 minutes at the car',
    'measurements': 'about 10 minutes with a tape measure',
    'record': 'about 5 minutes',
    'calibration': 'up to 30 minutes to calibrate by hand',
    'health': 'about 2 minutes',
    'finish': 'about 10 seconds',
}


def step_note(car: Car, key: str) -> str:
    """Return what a step found on this car, shown before it runs."""
    if key != 'nvme' or car.drive() is None:
        return ''
    import racecar_disk

    drive = car.drive()
    text = f'{drive.model}, {racecar_disk.human(drive.size)}'
    if car.drive_state() == 'other':
        text += f'. Contents: {racecar_disk.contents(drive) or "unknown"}'
    return text


def drive_fields(car: Car) -> list[dict[str, str]]:
    drive, state = car.drive(), car.drive_state()
    if drive is None:
        return []
    fields = [field('serial', 'Serial', drive.serial, 'hidden')]
    if state == 'other':
        fields.append(field('erase', 'Erase everything on this drive', 'n', 'must'))
    home = data_root.fallback()
    if state != 'ready' and home.is_dir() and any(home.iterdir()):
        fields.append(field('copy', 'Copy the car data from the SD card', 'y', 'yes-no'))
    return fields


def field(key: str, label: str, value: Any, kind: str = 'text') -> dict[str, str]:
    return {'key': key, 'label': label, 'value': '' if value is None else str(value), 'kind': kind}


def step_fields(car: Car, key: str) -> list[dict[str, str]]:
    """
    Return the questions a step asks, with current values.

    kind: text, number, yes-no, must (a yes the step cannot run without), hidden.
    """
    info = car.info()
    record = info.get('record') or {}
    if key == 'identity':
        return [
            field('name', 'Car name', info.get('name')),
            field('nickname', 'Nickname (optional)', info.get('nickname')),
            field('id', f'Car number (0 to {MAX_CAR_ID})', car.car_id(), 'number'),
        ]
    if key in ('esc', 'record'):
        return [
            field(k, label, record.get(k) or default)
            for k, label, default in RECORD_FIELDS
            if (k in ESC_FIELDS) == (key == 'esc')
        ]
    if key == 'measurements':
        from racecar_neo_ros2_driver.frames import load_frames

        stock = load_frames(config_dir())
        keep = field('stock', 'Keep the stock geometry', 'y', 'yes-no')
        return [keep] + [field(k, label, stock.get(k), 'number') for k, label in MEASURED_FRAMES]
    if key == 'nvme':
        return drive_fields(car)
    if key == 'calibration':
        return (
            [field('stock', 'Use the stock values', 'y', 'hidden')] if stock_choices(car) else []
        )
    if key == 'reboot':
        return [field('reboot', 'Reboot the car now', 'yes', 'hidden')]
    return []


# -- state ------------------------------------------------------------------------


def now() -> str:
    return datetime.now().strftime(STAMP)


def mark(car: Car, key: str, by: str, note: str = '') -> None:
    entry = {'done': now(), 'by': by}
    if note:
        entry['note'] = note
    update_car({'setup': {key: entry}})
    car._cache.pop('info', None)


def unmark(car: Car, key: str) -> None:
    data = car_profile.read_yaml(car_yaml())
    setup = dict(data.get('setup') or {})
    if setup.pop(key, None) is not None:
        data['setup'] = setup
        car_profile.write_text(car_yaml(), yaml.safe_dump(data, sort_keys=False))
    car._cache.pop('info', None)


def evaluate(car: Car, step: Step) -> tuple[bool, str, str]:
    """
    Return (done, by, detail) for a step and keep car.yaml in step with it.

    A passing check records the step; a check that stops passing removes a
    record the check wrote. A step the operator marked stays done.
    """
    recorded = (car.info().get('setup') or {}).get(step.key) or {}
    try:
        result = step.check(car)
    except Exception as exc:  # noqa: BLE001  one broken check must not stop the list
        result = Result(False, f'check failed: {exc}')
    if result.done:
        if not recorded:
            mark(car, step.key, 'check')
        return True, recorded.get('by', 'check'), result.detail
    if recorded.get('by') == 'user':
        return True, 'user', recorded.get('note') or 'marked done'
    if recorded.get('by') == 'check' and step.key != 'finish' and not result.unknown:
        unmark(car, step.key)
    return False, '', result.detail


def setup_complete(info: dict[str, Any]) -> bool:
    """Return True when car.yaml records every step done (the 8080 apps page reads it)."""
    setup = info.get('setup') or {}
    return all(isinstance(setup.get(k), dict) and setup[k].get('done') for k in STEP_KEYS)


def open_steps(info: dict[str, Any]) -> list[str]:
    setup = info.get('setup') or {}
    return [s.title for s in STEPS if not (isinstance(setup.get(s.key), dict))]


# -- command line ------------------------------------------------------------------


MARK = {True: '[DONE]', False: '[OPEN]'}


def checklist(car: Car) -> list[tuple[Step, bool, str]]:
    """Print one row per step, as `racecar status` does; return (step, done, detail)."""
    color = use_color()
    width = max(len(s.title) for s in STEPS)
    rows = []
    for step in STEPS:
        done, _, detail = evaluate(car, step)
        mark = paint(MARK[done], 'OK' if done else 'FAIL', color)
        print(f'  {mark}  {step.title:<{width}}  {detail}'.rstrip())
        rows.append((step, done, detail))
    return rows


def handbook_url(car: Car, key: str) -> str:
    """Return the installation page link for a step, in the Car Profile app."""
    from racecar_neo_ros2_driver import apps

    return f'http://{car.hostname()}.local:{apps.port("profile")}/handbook/installation#{key}'


def lock_path() -> Path:
    runtime = os.environ.get('XDG_RUNTIME_DIR') or f'/run/user/{os.getuid()}'
    folder = Path(runtime) if Path(runtime).is_dir() else Path('/tmp')  # noqa: S108
    return folder / 'racecar-setup.lock'


class Busy(Exception):
    """Another setup step holds the lock; the message names it."""


@contextmanager
def step_lock(key: str, path: Path | None = None) -> Iterator[None]:
    """Hold the setup lock while a step runs; raise Busy when another step has it."""
    path = path or lock_path()
    with open(path, 'a+') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            f.seek(0)
            raise Busy(f.read().strip() or 'another step') from None
        f.seek(0)
        f.truncate()
        f.write(f'{key} (started {datetime.now():%H:%M})')
        f.flush()
        try:
            yield
        finally:
            f.seek(0)
            f.truncate()
            fcntl.flock(f, fcntl.LOCK_UN)


def run_step(car: Car, step: Step) -> int:
    print(f'\n=== {STEPS.index(step) + 1}/{len(STEPS)} {step.title} ===')
    try:
        with step_lock(step.key):
            code = step.run(car)
    except Busy as exc:
        print(f'Another setup step is running: {exc}')
        return 1
    fresh = Car(car.run)
    done, _, detail = evaluate(fresh, step)
    print(f'{step.title}: ' + ('done' if done else 'open') + (f' ({detail})' if detail else ''))
    if not done:
        print(f'Handbook: {handbook_url(fresh, step.key)}')
    return code


def guided(car: Car) -> int:
    rows = checklist(car)
    for step, done, _ in rows:
        if done:
            continue
        print(f'\nNext: {step.title}')
        answer = ask(STEP_PROMPT).lower()
        if answer == 'q':
            return 0
        if answer == 's':
            continue
        if answer == 'd':
            mark(car, step.key, 'user')
            continue
        run_step(car, step)
        if step.key == 'reboot' and reboot_reasons(Car()):
            return 0
    left = open_steps(Car().info())
    print('\nSetup complete.' if not left else f'\nOpen: {", ".join(left)}')
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar setup car', description=__doc__.split('\n\n')[0]
    )
    parser.add_argument('action', nargs='?', default='', help='status, done, or a step name')
    parser.add_argument('step', nargs='?', default='', help='with done: the step to mark')
    parser.add_argument(
        '--set',
        action='append',
        default=[],
        metavar='KEY=VALUE',
        help="an answer to one of the step's questions, by field",
    )
    args = parser.parse_args(argv)
    for item in args.set:
        key, sep, value = item.partition('=')
        if not sep:
            parser.error(f'--set needs KEY=VALUE: {item}')
        ANSWERS[key] = value
    car_profile.ensure_profile()
    car = Car()
    by_key = {s.key: s for s in STEPS}
    if args.action == '':
        return guided(car)
    if args.action == 'status':
        checklist(car)
        return 0
    if args.action == 'done':
        if args.step not in by_key:
            print(f'Steps: {", ".join(STEP_KEYS)}', file=sys.stderr)
            return 2
        mark(car, args.step, 'user')
        print(f'{by_key[args.step].title}: marked done')
        return 0
    if args.action in by_key:
        return run_step(car, by_key[args.action])
    print(f'Unknown step {args.action!r}. Steps: {", ".join(STEP_KEYS)}', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
