#!/usr/bin/env python3
"""Host facts shared by the dashboard, the watchdog and `racecar status`."""

from __future__ import annotations

from datetime import datetime
from functools import cache
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
from typing import Any

# Rechargeable RTC backup cell, usable 2.7-3.0 V. 2.7 V is the PCF85063's own
# floor: below it the clock resets on the next power-off, so it is the
# recharge line. OK above 2.8 V leaves a "recharge soon" band before it.
RTC_OK_VOLTS = 2.8
RTC_LOW_VOLTS = 2.7

# EXT5V, the Pi 5's 5 V input: 4.75 V is the Pi's own minimum; under
# EXT5V_WARN_VOLTS the supply has little margin left.
EXT5V_MIN_VOLTS = 4.75
EXT5V_WARN_VOLTS = 4.85

# The NVMe drive: its controller, and the temperature it reports to hwmon
# without root. SMART needs root; setup installs a sudoers rule for exactly
# NVME_SMART_ARGV (scripts/sudoers.d-racecar-nvme).
NVME_SYS = Path('/sys/class/nvme/nvme0')
NVME_CONTROLLER = '/dev/nvme0'
NVME_SMART_ARGV = ['sudo', '-n', 'nvme', 'smart-log', '-o', 'json', NVME_CONTROLLER]
# Consumer drives throttle from about 70 C and are rated to about 85 C.
NVME_TEMP_WARN_C = 70.0
NVME_TEMP_FAIL_C = 80.0
# SMART percentage_used: share of the rated write endurance spent.
NVME_WEAR_WARN_PCT = 90

# Bit meanings of `vcgencmd get_throttled`. The low bits are live conditions;
# the 16+ bits are sticky and record that it happened at some point this boot.
THROTTLE_BITS = {
    0: 'under-voltage',
    1: 'arm frequency capped',
    2: 'currently throttled',
    3: 'soft temperature limit',
    16: 'under-voltage has occurred',
    17: 'arm frequency cap has occurred',
    18: 'throttling has occurred',
    19: 'soft temperature limit has occurred',
}

# Stream rates published on /diagnostics, by status name: the RealSense
# driver's per-stream rates, and pit_node's Teensy link, whose frame rate is
# the rate of every PIT topic (racecar_neo_ros2_driver/pit_link.py).
LINK_STATUS_NAME = 'pit: teensy link'
# pit_node's firmware info and stall protection statuses
# (racecar_neo_ros2_driver/pit_info.py, pit_stall.py).
FIRMWARE_STATUS_NAME = 'pit: firmware'
STALL_STATUS_NAME = 'pit: stall'
DIAGNOSTIC_RATE_NAMES = {
    'camera: color': '/camera/color',
    'camera: depth': '/camera/depth',
    'camera: gyro': '/imu/realsense',
    LINK_STATUS_NAME: '/imu/lsm9ds1',
}
DIAGNOSTIC_RATE_KEY = 'Actual frequency (Hz)'

# Written by watchdog.py into the session log directory on every poll.
WATCHDOG_STATE_FILE = 'watchdog_state.json'
# A state file older than this many polls means the watchdog has stopped.
WATCHDOG_STALE_POLLS = 4


def run_cmd(cmd: list[str], timeout: float = 5.0) -> str:
    """Run a command and return stdout, or an empty string on any failure."""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except (subprocess.TimeoutExpired, OSError):
        return ''
    return r.stdout if r.returncode == 0 else ''


@cache
def board_id(path: Path = Path('/proc/device-tree/serial-number')) -> str:
    """Return a short hash of the Pi's serial number, or '' when it has none."""
    try:
        serial = path.read_text().strip('\0\n ')
    except OSError:
        return ''
    return hashlib.sha256(serial.encode()).hexdigest()[:12] if serial else ''


def installed_at(path: Path = Path('/etc/machine-id')) -> str:
    """Return when the operating system was set up, as a report's time, or ''."""
    try:
        return datetime.fromtimestamp(path.stat().st_mtime).strftime('%Y-%m-%d %H:%M:%S')
    except OSError:
        return ''


def own_report(report: dict[str, Any]) -> bool:
    """
    Return whether a health report was made on this car since its installation.

    The data drive may hold reports of another car or an earlier installation.
    """
    board = report.get('board')
    if board and board != board_id():
        return False
    return str(report.get('time', '')) >= installed_at()


def parse_unit_state(text: str) -> dict[str, str] | None:
    """Return load, active and enabled from `systemctl show` output, or None when empty."""
    keys = {'LoadState': 'load', 'ActiveState': 'active', 'UnitFileState': 'enabled'}
    out = {}
    for line in text.splitlines():
        key, _, value = line.partition('=')
        if key in keys:
            out[keys[key]] = value.strip()
    return out if 'load' in out else None


def unit_state(unit: str) -> dict[str, str] | None:
    """
    Return a systemd unit's load, active and enabled state, or None without systemctl.

    `systemctl is-active` and `is-enabled` exit non-zero for a stopped or
    disabled unit, which `run_cmd` reads as no output; `systemctl show` exits 0
    and reports `load` as `not-found` for a unit that is not installed.
    """
    return parse_unit_state(
        run_cmd(['systemctl', 'show', '-p', 'LoadState,ActiveState,UnitFileState', unit])
    )


def read_diagnostic_rates(msg: Any, into: dict[str, float]) -> None:
    """Copy the RealSense per-stream rates from one DiagnosticArray into `into`."""
    for status in msg.status:
        topic = DIAGNOSTIC_RATE_NAMES.get(status.name.lower())
        if topic is None:
            continue
        for value in status.values:
            if value.key != DIAGNOSTIC_RATE_KEY:
                continue
            try:
                into[topic] = float(value.value)
            except (TypeError, ValueError):
                pass
            break


def read_link_status(msg: Any) -> dict[str, float] | None:
    """
    Return pit_node's Teensy link report from one DiagnosticArray, or None.

    Keys: rate_hz, gap_ms (both the last second), longest_gap_ms, and the
    counters since pit_node started (frames, crc_failures, dropped_frames,
    skipped_bytes, reconnects, resets); level is 0 OK, 1 WARN, 2 ERROR.
    """
    for status in msg.status:
        if status.name != LINK_STATUS_NAME:
            continue
        out: dict[str, float] = {}
        for value in status.values:
            try:
                key = 'rate_hz' if value.key == DIAGNOSTIC_RATE_KEY else value.key
                out[key] = float(value.value)
            except (TypeError, ValueError):
                continue
        level = status.level
        out['level'] = float(level[0] if isinstance(level, (bytes, bytearray)) else level)
        return out
    return None


def read_firmware_status(msg: Any) -> dict[str, Any] | None:
    """
    Return pit_node's firmware info status from one DiagnosticArray, or None.

    Keys: level (0 OK, 1 WARN), message, and values (state pending, known or
    unknown, plus fw.version, fw.label, fw.git, fw.speed_control and the other
    keys the firmware reported).
    """
    return _read_status(msg, FIRMWARE_STATUS_NAME)


def read_stall_status(msg: Any) -> dict[str, Any] | None:
    """
    Return pit_node's stall protection status from one DiagnosticArray, or None.

    Keys as read_firmware_status; values hold supported ('1', '0', or '' while
    the firmware info is being read), state, name, seconds_left, and trips.
    """
    return _read_status(msg, STALL_STATUS_NAME)


def _read_status(msg: Any, name: str) -> dict[str, Any] | None:
    for status in msg.status:
        if status.name != name:
            continue
        level = status.level
        return {
            'level': level[0] if isinstance(level, (bytes, bytearray)) else int(level),
            'message': status.message,
            'values': {v.key: v.value for v in status.values},
        }
    return None


def read_rtc_voltage() -> float | None:
    """Return the Pi 5 RTC backup cell voltage in volts, or None when unavailable."""
    try:
        r = subprocess.run(
            ['vcgencmd', 'pmic_read_adc', 'BATT_V'],
            capture_output=True,
            text=True,
            timeout=3,
        )
    except (subprocess.TimeoutExpired, OSError):
        return None
    if r.returncode != 0:
        return None
    m = re.search(r'BATT_V\s+volt\(\d+\)=([0-9.]+)V', r.stdout)
    return float(m.group(1)) if m else None


def parse_pmic_adc(text: str) -> dict[str, float]:
    """
    Parse `vcgencmd pmic_read_adc` into {rail: value}.

    Rails keep the PMIC's names: `EXT5V_V` in volts, `VDD_CORE_A` in amps.
    """
    return {
        m.group(1): float(m.group(2))
        for m in re.finditer(r'(\w+)\s+(?:volt|current)\(\d+\)=([-0-9.]+)[VA]', text)
    }


def read_pmic_rails(rail: str = '') -> dict[str, float]:
    """Return every PMIC rail, or one rail when named; empty when unreadable."""
    argv = ['vcgencmd', 'pmic_read_adc'] + ([rail] if rail else [])
    return parse_pmic_adc(run_cmd(argv, timeout=3))


def read_ext5v() -> float | None:
    """Return the Pi 5's 5 V input in volts, or None."""
    return read_pmic_rails('EXT5V_V').get('EXT5V_V')


def classify_ext5v(volts: float | None) -> str:
    """Return 'healthy', 'stale' (under EXT5V_WARN_VOLTS) or 'dead' (under EXT5V_MIN_VOLTS)."""
    if volts is None or volts < EXT5V_MIN_VOLTS:
        return 'dead'
    return 'healthy' if volts >= EXT5V_WARN_VOLTS else 'stale'


def read_nvme_temp(nvme_sys: Path = NVME_SYS) -> float | None:
    """Return the NVMe drive's temperature in Celsius from hwmon, or None."""
    for temp in sorted(nvme_sys.glob('hwmon*/temp1_input')):
        try:
            return int(temp.read_text().strip()) / 1000.0
        except (OSError, ValueError):
            continue
    return None


def read_nvme_smart(run: Any = subprocess.run) -> dict[str, Any] | None:
    """
    Return the NVMe SMART log, or None when it cannot be read without a password.

    `temperature` comes back in Celsius; nvme-cli reports Kelvin.
    """
    try:
        r = run(NVME_SMART_ARGV, capture_output=True, text=True, timeout=5)
    except (subprocess.TimeoutExpired, OSError):
        return None
    if r.returncode != 0:
        return None
    try:
        log: dict[str, Any] = json.loads(r.stdout)
    except ValueError:
        return None
    kelvin = log.get('temperature')
    if isinstance(kelvin, (int, float)) and kelvin > 200:
        log['temperature'] = kelvin - 273
    return log


def under_voltage_alarm_path() -> Path | None:
    """
    Locate the Pi 5 PMIC sticky low-voltage alarm file, or None.

    hwmon numbering is not stable across boots, so match on the driver name.
    The flag reads 1 from the first under-voltage event until reboot.
    """
    for h in Path('/sys/class/hwmon').glob('hwmon*'):
        try:
            if (h / 'name').read_text().strip() == 'rpi_volt':
                alarm = h / 'in0_lcrit_alarm'
                if alarm.exists():
                    return alarm
        except OSError:
            continue
    return None


def read_under_voltage_alarm() -> bool | None:
    """Return the Pi 5 PMIC sticky low-voltage alarm, or None if unavailable."""
    alarm = under_voltage_alarm_path()
    if alarm is None:
        return None
    try:
        return alarm.read_text().strip() == '1'
    except OSError:
        return None


def classify_rtc(volts: float | None) -> tuple[str, str]:
    """Map an RTC cell voltage to a (status, label) pair for display."""
    if volts is None:
        return ('dead', 'No reading')
    if volts >= RTC_OK_VOLTS:
        return ('healthy', f'{volts:.2f} V')
    if volts >= RTC_LOW_VOLTS:
        return ('stale', f'{volts:.2f} V. Recharge soon')
    return ('dead', f'{volts:.2f} V. Recharge now')


def read_soc_temp() -> float | None:
    """Return the SoC temperature in Celsius from the thermal zone, or None."""
    try:
        raw = Path('/sys/class/thermal/thermal_zone0/temp').read_text().strip()
    except OSError:
        return None
    try:
        return int(raw) / 1000.0
    except ValueError:
        return None


def read_throttled() -> tuple[int | None, list[str]]:
    """Return (raw flags, active condition names) from `vcgencmd get_throttled`."""
    try:
        r = subprocess.run(
            ['vcgencmd', 'get_throttled'],
            capture_output=True,
            text=True,
            timeout=3,
        )
    except (subprocess.TimeoutExpired, OSError):
        return (None, [])
    return decode_throttled(r.stdout)


def decode_throttled(text: str) -> tuple[int | None, list[str]]:
    """Parse `throttled=0x...` into (raw flags, set condition names in bit order)."""
    m = re.search(r'throttled=0x([0-9a-fA-F]+)', text)
    if not m:
        return (None, [])
    flags = int(m.group(1), 16)
    active = [name for bit, name in THROTTLE_BITS.items() if flags & (1 << bit)]
    return (flags, active)


def read_cpu_times() -> tuple[int, int] | None:
    """Return (busy, total) jiffies summed over every CPU since boot."""
    try:
        return parse_cpu_times(Path('/proc/stat').read_text())
    except OSError:
        return None


def parse_cpu_times(text: str) -> tuple[int, int] | None:
    """
    Reduce the aggregate `cpu` line of /proc/stat to (busy, total) jiffies.

    idle and iowait count as not busy. guest and guest_nice are already
    included in user and nice, so only the first eight fields are summed.
    """
    for line in text.splitlines():
        parts = line.split()
        if not parts or parts[0] != 'cpu':
            continue
        try:
            fields = [int(p) for p in parts[1:9]]
        except ValueError:
            return None
        if len(fields) < 5:
            return None
        total = sum(fields)
        return (total - fields[3] - fields[4], total)
    return None


def read_arm_clock() -> tuple[int | None, int | None]:
    """
    Return (current, maximum) ARM clock in MHz; either may be None.

    The current value comes from the firmware because cpufreq reports the
    governor's request, not a clock the firmware has capped under-voltage.
    """
    current = None
    m = re.search(r'=(\d+)', run_cmd(['vcgencmd', 'measure_clock', 'arm'], timeout=3))
    if m:
        current = round(int(m.group(1)) / 1e6)
    maximum = None
    try:
        khz = Path('/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq').read_text()
        maximum = round(int(khz) / 1000)
    except (OSError, ValueError):
        pass
    return (current, maximum)


def read_memory() -> dict[str, int] | None:
    """Return memory totals in MiB: total, available, used."""
    try:
        text = Path('/proc/meminfo').read_text()
    except OSError:
        return None
    return parse_meminfo(text)


def parse_meminfo(text: str) -> dict[str, int] | None:
    """Reduce /proc/meminfo text to MiB totals: total, available, used."""
    fields = {}
    for key in ('MemTotal', 'MemAvailable'):
        m = re.search(rf'^{key}:\s+(\d+) kB', text, re.MULTILINE)
        if not m:
            return None
        fields[key] = int(m.group(1)) // 1024
    return {
        'total': fields['MemTotal'],
        'available': fields['MemAvailable'],
        'used': fields['MemTotal'] - fields['MemAvailable'],
    }


def read_disk(path: str = '/') -> dict[str, int] | None:
    """Return filesystem usage for `path` in GiB, plus percent used."""
    try:
        total, used, free = shutil.disk_usage(path)
    except OSError:
        return None
    gib = 1024**3
    return {
        'total': total // gib,
        'used': used // gib,
        'free': free // gib,
        'percent_used': round(used * 100 / total) if total else 0,
    }


def read_uptime() -> float | None:
    """Return the system uptime in seconds."""
    try:
        return float(Path('/proc/uptime').read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return None


def ntp_synchronized() -> bool | None:
    """Return True when the clock is NTP-synchronized, or None if unreadable."""
    try:
        r = subprocess.run(
            ['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
            capture_output=True,
            text=True,
            timeout=3,
        )
    except (subprocess.TimeoutExpired, OSError):
        return None
    if r.returncode != 0:
        return None
    return r.stdout.strip() == 'yes'


def format_uptime(seconds: float) -> str:
    """Render an uptime in seconds as a compact `1d 2h 3m` string."""
    total = int(seconds)
    days, rem = divmod(total, 86400)
    hours, rem = divmod(rem, 3600)
    minutes = rem // 60
    if days:
        return f'{days}d {hours}h {minutes}m'
    if hours:
        return f'{hours}h {minutes}m'
    return f'{minutes}m'


def read_watchdog_state(log_dir: Path | None = None) -> dict[str, Any] | None:
    """
    Return the watchdog's state file, or None when it is absent or unreadable.

    Adds `age_sec` (seconds since the watchdog last wrote it) and `stale`
    (older than WATCHDOG_STALE_POLLS polls).
    """
    from racecar_neo_ros2_driver import fileio

    path = (log_dir or fileio.latest_log_dir()) / WATCHDOG_STATE_FILE
    try:
        state: dict[str, Any] = json.loads(path.read_text())
        updated = datetime.fromisoformat(state['updated'])
    except (OSError, ValueError, KeyError, TypeError):
        return None
    age = (datetime.now() - updated).total_seconds()
    state['age_sec'] = age
    state['stale'] = age > WATCHDOG_STALE_POLLS * float(state.get('poll_sec', 5))
    return state
