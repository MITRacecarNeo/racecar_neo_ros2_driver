#!/usr/bin/env python3
"""
Guided whole-car calibration behind `racecar calibrate`.

Runs the calibrate_*.py tools in this folder in a fixed order, each with its
own prompts, then shows old and new values and offers to restart teleop so
the nodes load them. `racecar calibrate status` lists each calibration's state without ROS.
`racecar calibrate check` runs each tool's --check against the live sensors,
the last step of car prep: calibrate, restart teleop, check. `racecar calibrate
stock` writes the stock values (stock.py) in place of a calibration. `save` and
`load` keep every value in one file (values_file.py).

The tools write the car profile (params/<name>.yaml under ~/.config/racecar,
racecar_neo_ros2_driver.car_profile), outside the driver folder; launch reads
it, so no rebuild is needed.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any

from racecar_neo_ros2_driver import car_profile, steering, units
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from calibrate_common import (  # noqa: E402, I100
    criteria_lines,
    Criterion,
    MARK,
    paint,
    read_line,
    SESSION_ENV,
    source_config_dir,
    use_color,
)
import progress  # noqa: E402
import stock  # noqa: E402
import values_file  # noqa: E402

TELEOP_UNIT = units.TELEOP
CAL_STATE_KEY = 'calibration'
RUN_PROMPT = 'Press Enter to run, s to skip, and q to stop: '
RUN_PROMPT_BACK = 'Press Enter to run, s to skip, b to go back a step, and q to stop: '
SUMMARY_MARK = {**MARK, 'skipped': '[SKIP]', 'not run': '[SKIP]'}
LIDAR_SETUP = (
    'Use a clear straight path of about 2 meters with walls or furniture nearby.\n'
    'Connect the controller. Hold RB to autonomously drive the car.'
)
CAMERA_SETUP = (
    'Turn the camera on: 8080 home page, Features, Camera.\n'
    'Set the car on its wheels on a flat floor.\n'
    'Clear the floor 2 meters ahead of the car.'
)
STEERING_SETUP = (
    'Use a clear area of about 3 by 3 meters surrounded by walls or furniture.\n'
    'Connect the controller. Hold RB to autonomously drive the car.'
)
DYNAMICS_SETUP = (
    'Use a clear straight path of about 4 meters with walls or furniture nearby.\n'
    'Use a clear area of about 2.3 by 1.6 meters for driving circles.\n'
    'Connect the controller. Hold RB to autonomously drive the car.'
)
# calibrate_dynamics.py writes these; per speed (0.25, 0.5, 0.75, 1.0 forward;
# 0.25, 0.5, 1.0 reverse) and per side.
DYNAMICS_KEYS = tuple(
    [
        f'{name}_{tag}'
        for tag in ('025', '05', '075', '10', 'rev025', 'rev05', 'rev10')
        for name in ('steady_speed_mps', 'rise_90_s', 'stop_distance_mm', 'stop_time_s')
    ]
    + [
        f'{name}_{side}'
        for side in ('right', 'left')
        for name in (
            'turn_radius_mm',
            'steer_inner_deg',
            'steer_outer_deg',
            'outer_front_track_diameter_mm',
            'encoder_turn_overread',
            'servo_center_to_lock_s',
        )
    ]
    + ['servo_lock_to_lock_s']
)
ODOM_SETUP = (
    'Use a room with walls or furniture nearby.\n'
    'Use a clear area of about 3 by 3 meters for driving circles.\n'
    'Clear a straight path of 3 to 5 meters that ends at a wall or furniture.'
)


@dataclass(frozen=True)
class Step:
    """One calibration in the sequence."""

    key: str
    label: str
    tool: str
    position: str
    local_name: str
    keys: tuple[str, ...]
    check: str = ''  # how to place the car for the tool's --check; empty: no check
    optional: bool = False  # runs only when named


# Order: hand-held IMU steps first, then steps with the car on the floor.
STEPS = (
    Step(
        'imu',
        'LSM9DS1 accel bias and scale, gyro bias',
        'calibrate_imu.py',
        'Place the car on a table.',
        'lsm9ds1_cal',
        ('accelerometer.bias', 'accelerometer.scale', 'gyroscope.bias'),
        check='Place the car on a level surface.',
    ),
    Step(
        'mag',
        'LSM9DS1 magnetometer',
        'calibrate_mag.py',
        'Hold the car in your hands, away from large metal structures.',
        'lsm9ds1_mag_cal',
        ('magnetometer.hard_iron_bias',),
        check='Place the car down flat on the floor and away from large metal structures.',
    ),
    Step(
        'realsense',
        'RealSense accel bias and scale, gyro bias',
        'calibrate_realsense_imu.py',
        'Place the car on a table.',
        'realsense_cal',
        ('realsense_accel_bias', 'realsense_accel_scale', 'realsense_gyro_bias'),
        check='Place the car on a level surface.',
    ),
    Step(
        'lidar',
        'Lidar yaw',
        'calibrate_lidar.py',
        LIDAR_SETUP,
        'frames',
        ('laser_yaw_deg',),
        check=LIDAR_SETUP,
    ),
    Step(
        'camera',
        'RealSense mount pitch, roll and height',
        'calibrate_camera.py',
        CAMERA_SETUP,
        'frames',
        ('camera_pitch_deg', 'camera_roll_deg', 'camera_bottom_z_mm'),
        check=CAMERA_SETUP,
    ),
    Step(
        'odom',
        'Odometry yaw and speed scale',
        'calibrate_odom.py',
        ODOM_SETUP,
        'odom',
        ('odometry.yaw_rate_scale', 'odometry.speed_scale', 'odometry.turn_gain'),
        check=ODOM_SETUP,
    ),
    Step(
        'steering',
        'Steering trim and command-to-curvature table',
        'calibrate_steering.py',
        STEERING_SETUP,
        'throttle',
        ('steering_trim',),
        check=STEERING_SETUP,
    ),
    # Measured for the simulator; nothing reads it back, so there is no check.
    Step(
        'dynamics',
        'Vehicle dynamics for the simulator',
        'calibrate_dynamics.py',
        DYNAMICS_SETUP,
        'dynamics',
        DYNAMICS_KEYS,
        optional=True,
    ),
)
STEP_KEYS = [s.key for s in STEPS]
OPTIONAL_KEYS = [s.key for s in STEPS if s.optional]


def select_steps(names: list[str]) -> list[Step]:
    """Return the named steps in table order; with no names, every step but the optional ones."""
    if names:
        return [s for s in STEPS if s.key in names]
    return [s for s in STEPS if not s.optional]


def setup_text(text: str) -> str:
    """Return a step's setup lines under a `Setup:` label, one instruction per line."""
    return 'Setup: ' + text.replace('\n', '\n       ')


def read_values(path: Path) -> dict[str, Any]:
    """Return a local YAML's values: a ROS parameter file's parameters, or a plain mapping."""
    try:
        data = yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}
    if not isinstance(data, dict):
        return {}
    if len(data) == 1:
        (inner,) = data.values()
        if isinstance(inner, dict) and 'ros__parameters' in inner:
            return dict(inner['ros__parameters'] or {})
    return data


def step_values(step: Step) -> dict[str, Any]:
    values = read_values(car_profile.param_path(step.local_name))
    return {k: values[k] for k in step.keys if k in values}


def status_verdict(step: Step, state: str) -> str:
    """Return the color class of a status row: PASS, WARN, or FAIL."""
    if state in ('calibrated', 'stock'):
        return 'PASS'
    # Uncalibrated sensors run on zero bias and unit scale; dynamics is optional.
    return 'FAIL' if step.check else 'WARN'


def status_lines(config_dir: Path, color: bool = False) -> list[str]:
    """Return `racecar calibrate status`: one block per step, blank lines between."""
    lines: list[str] = [f'Car profile: {car_profile.profile_dir()}']
    for step, (key, state, detail) in zip(STEPS, status_rows(config_dir), strict=True):
        if lines:
            lines.append('')
        header = f'{key}: {step.label}'
        lines.append(f'\033[1m{header}\033[0m' if color else header)
        verdict = status_verdict(step, state)
        lines.append(
            f'  {paint(state, verdict, color, bold=True)}  {paint(detail, verdict, color)}'
        )
        values = step_values(step)
        width = max((len(k) for k in values), default=0)
        lines += [f'  {k:<{width}}  {fmt(values[k], 7)}' for k in step.keys if k in values]
        if step.key == 'steering':
            lines.append(f'  {table_summary(steering.load())}')
    return lines


def table_summary(table: steering.SteeringTable | None) -> str:
    """Return the steering table's line in `racecar calibrate status`."""
    if table is None:
        return 'steering_table  not measured'
    right, left = table.max_curvature()
    return (
        f'steering_table  {len(table.command)} commands, full lock radius '
        f'{1 / left:.2f} m left, {-1 / right:.2f} m right'
        + (', own reverse table' if table.curvature_reverse else '')
        + (f', {table.measured}' if table.measured else '')
    )


def status_rows(config_dir: Path) -> list[tuple[str, str, str]]:
    """Return (step, state, detail) for each step; state is calibrated, stock, or default."""
    rows = []
    car = car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml')
    results = car.get(CAL_STATE_KEY) or {}
    for step in STEPS:
        local = car_profile.param_path(step.local_name)
        values = step_values(step)
        if values:
            stamp = datetime.fromtimestamp(local.stat().st_mtime).strftime('%Y-%m-%d %H:%M')
            state = 'stock' if uses_stock(step, results) else 'calibrated'
            rows.append((step.key, state, stamp))
        elif (config_dir / f'{step.local_name}.yaml').exists():
            rows.append((step.key, 'default', 'not calibrated on this car'))
        else:
            rows.append((step.key, 'default', 'not measured on this car'))
    return rows


def fmt(value: Any, digits: int = 4) -> str:
    if isinstance(value, list):
        return '[' + ', '.join(fmt(v, digits) for v in value) + ']'
    return f'{value:.{digits}g}' if isinstance(value, float) else str(value)


def systemctl() -> list[str]:
    return units.systemctl_argv()


def teleop_active() -> bool:
    result = subprocess.run(
        [*systemctl(), 'is-active', TELEOP_UNIT], capture_output=True, text=True, check=False
    )
    return result.stdout.strip() == 'active'


def ask(prompt: str) -> str:
    """Prompt for one line (calibrate_common.read_line); end of input reads as q."""
    try:
        return read_line(prompt).strip().lower()
    except (EOFError, OSError):
        return 'q'


def walk_steps(steps: list[Step], header: Any, run: Any) -> list[Any]:
    """
    Prompt for each step in order: Enter runs it, s skips, b goes back a step, q stops.

    `header(i)` prints the step's banner and `run(i)` returns its result entry.
    A skipped step gives (step, 'skipped') and the steps left by q give
    (step, 'not run'). Returns one entry per step reached, in order.
    """
    entries: dict[int, Any] = {}
    i = 0
    while i < len(steps):
        header(i)
        answer = ask(RUN_PROMPT_BACK if i > 0 else RUN_PROMPT)
        if answer == 'b':
            i = max(i - 1, 0)
            continue
        if answer == 'q':
            for k in range(i, len(steps)):
                entries[k] = (steps[k], 'not run')
            break
        entries[i] = (steps[i], 'skipped') if answer == 's' else run(i)
        i += 1
    return [entries[k] for k in sorted(entries)]


def run_steps(steps: list[Step]) -> int:
    """Run the steps in order; return 0 when every attempted step succeeded."""
    # A step run again keeps its values from before its first run, for the summary.
    first_before: dict[int, dict[str, Any]] = {}

    def header(i: int) -> None:
        print(f'\n=== {i + 1}/{len(steps)} {steps[i].label} ===')
        print(setup_text(steps[i].position))

    def run(i: int) -> tuple[Step, str, dict[str, Any], dict[str, Any]]:
        step = steps[i]
        before = first_before.setdefault(i, step_values(step))
        rc = subprocess.run(
            [sys.executable, str(HERE / step.tool)],
            check=False,
            env={**os.environ, SESSION_ENV: '1'},
        ).returncode
        return step, 'done' if rc == 0 else 'failed', before, step_values(step)

    results = [e if len(e) == 4 else (*e, {}, {}) for e in walk_steps(steps, header, run)]

    print('\n=== Summary ===')
    for step, outcome, before, after in results:
        print(f'{step.key:10s} {outcome}')
        for key in step.keys if outcome == 'done' else ():
            old = fmt(before[key]) if key in before else 'default'
            print(f'    {key}: {old} -> {fmt(after.get(key, "?"))}')

    if any(outcome == 'done' for _, outcome, *_ in results):
        # A polkit rule lets the racecar user restart teleop without a password.
        restart = [*systemctl(), 'restart', TELEOP_UNIT]
        if ask('Restart teleop now? [y/N] ') == 'y':
            subprocess.run(restart, check=False)
        else:
            print(f'Apply later: {shlex.join(restart)}')
        print('Then verify: racecar calibrate check')
    failed = [step.key for step, outcome, *_ in results if outcome == 'failed']
    return 1 if failed else 0


def read_report(path: Path) -> tuple[str, list[Criterion]] | None:
    """Return (overall, criteria) from a tool's --report file, or None if absent."""
    try:
        data = json.loads(path.read_text())
        return data['overall'], [Criterion(**c) for c in data['criteria']]
    except (OSError, ValueError, KeyError, TypeError):
        return None


def summary_lines(
    results: list[tuple[Step, str, list[Criterion]]], color: bool = False
) -> list[str]:
    """Render the end-of-run table: each step's verdict, then each criterion."""
    lines = ['', '=== Check summary ===']
    for step, verdict, criteria in results:
        mark = paint(SUMMARY_MARK.get(verdict, verdict), verdict, color, bold=True)
        lines.append(f'{step.key:10s} {mark} {step.label}')
        lines += criteria_lines(criteria, indent='    ', color=color)
    counts = {
        v: sum(1 for _, verdict, _ in results if verdict == v) for v in ('PASS', 'WARN', 'FAIL')
    }
    skipped = sum(1 for _, verdict, _ in results if verdict == 'skipped')
    not_run = sum(1 for _, verdict, _ in results if verdict == 'not run')
    tallies = '  '.join(
        paint(f'{counts[v]} {v.lower()}', v, color and counts[v] > 0)
        for v in ('PASS', 'WARN', 'FAIL')
    )
    worst = 'FAIL' if counts['FAIL'] else 'WARN' if counts['WARN'] else 'PASS'
    lines.append(
        f'RESULT {paint(worst, worst, color, bold=True)}  {tallies}  {skipped} skipped'
        + (f'  {not_run} not run' if not_run else '')
    )
    return lines


def run_checks(steps: list[Step]) -> int:
    """Run each step's --check; print a per-criterion summary; return 1 when any failed."""
    with tempfile.TemporaryDirectory() as tmp:

        def header(i: int) -> None:
            print(f'\n=== Check {i + 1}/{len(steps)}: {steps[i].label} ===')
            print(setup_text(steps[i].check))

        def run(i: int) -> tuple[Step, str, list[Criterion]]:
            step = steps[i]
            report = Path(tmp) / f'{step.key}.json'
            report.unlink(missing_ok=True)
            cmd = [sys.executable, str(HERE / step.tool), '--check', '--report', str(report)]
            rc = subprocess.run(cmd, check=False).returncode
            parsed = read_report(report)
            if parsed is None:
                criteria = [
                    Criterion('check', f'exit {rc}', 'a result', 'FAIL', 'see output above')
                ]
                return step, 'FAIL', criteria
            verdict, criteria = parsed
            record_result(step.key, verdict, 'checked', criteria=criteria)
            return step, verdict, criteria

        results = [e if len(e) == 3 else (*e, []) for e in walk_steps(steps, header, run)]
    print('\n'.join(summary_lines(results, use_color())))
    return 1 if any(verdict == 'FAIL' for _, verdict, _ in results) else 0


# Teleop is up again when active and its nodes have started.
RESTART_TIMEOUT_SEC = 60.0
RESTART_SETTLE_SEC = 10.0
# Profile files a step writes besides its own (calibrate_steering.py writes the table).
EXTRA_FILES = {'steering': ('steering_table',)}


def restart_teleop() -> bool:
    """Restart teleop so the nodes load the new values; wait until it runs again."""
    print('Restarting teleop.')
    subprocess.run([*systemctl(), 'restart', TELEOP_UNIT], check=False)
    deadline = time.monotonic() + RESTART_TIMEOUT_SEC
    while time.monotonic() < deadline:
        if teleop_active():
            time.sleep(RESTART_SETTLE_SEC)
            return True
        time.sleep(1.0)
    print(f'{TELEOP_UNIT} did not start again.')
    return False


def fingerprint(key: str) -> str:
    """Return a short hash of a step's stored values: a result applies while it is the same."""
    step = next(s for s in STEPS if s.key == key)
    values = [step_values(step)]
    values += [read_values(car_profile.param_path(n)) for n in EXTRA_FILES.get(key, ())]
    return hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()[:12]


def record_result(
    key: str, result: str, detail: str, source: str = '', criteria: Sequence[Criterion] = ()
) -> None:
    """
    Keep the step's last verified result in car.yaml under `calibration:`.

    `source` is measured or stock; without it the step's own stays. The
    criteria that warned or failed are kept with it.
    """
    path = car_profile.profile_dir() / 'car.yaml'
    data = car_profile.read_yaml(path)
    state = dict(data.get(CAL_STATE_KEY) or {})
    source = source or (state.get(key) or {}).get('source', '')
    reasons = [asdict(c) for c in criteria if c.status in ('WARN', 'FAIL')]
    state[key] = {
        'result': result,
        'time': datetime.now().strftime('%Y-%m-%d %H:%M'),
        'detail': detail,
        **({'source': source} if source else {}),
        **({'reasons': reasons} if reasons else {}),
        'values': fingerprint(key),
    }
    data[CAL_STATE_KEY] = state
    car_profile.write_text(path, yaml.safe_dump(data, sort_keys=False))


# Criteria that rate the check's own measurement, not the calibration.
MEASUREMENT = ('scan match', 'lidar vs odometry')


def failed_names(criteria: list[Criterion]) -> list[str]:
    return [c.name for c in criteria if c.status == 'FAIL']


def check_unmeasured(criteria: list[Criterion]) -> bool:
    """Return whether the check failed only because it could not measure."""
    return all(any(m in n for m in MEASUREMENT) for n in failed_names(criteria))


def redo_args(key: str, criteria: list[Criterion]) -> list[str]:
    """Return the tool arguments that repeat only what the check failed; [] for all of it."""
    names = [n for n in failed_names(criteria) if not any(m in n for m in MEASUREMENT)]
    if key == 'odom':
        parts = {'spin heading': 'spin', 'drive distance': 'drive'}
        only = {parts[n] for n in names if n in parts}
        return ['--only', *only] if len(only) == 1 else []
    if key == 'steering':
        commands = {float(n.split()[1]) for n in names if n.startswith('table ')}
        if 'straight drift' in names:
            commands |= {0.0, 0.125, -0.125}
        return ['--redo', *(f'{c:g}' for c in sorted(commands))] if commands else []
    return []


class Previous:
    """A step's files and values from before a calibration, to put back."""

    def __init__(self, step: Step) -> None:
        names = (step.local_name, *EXTRA_FILES.get(step.key, ()))
        self.targets = [car_profile.param_path(n) for n in names]
        self.files = self._read()
        self.values = step_values(step)

    def _read(self) -> dict[Path, bytes | None]:
        return {t: t.read_bytes() if t.exists() else None for t in self.targets}

    def changed(self) -> bool:
        return self._read() != self.files

    def restore(self) -> None:
        now = self._read()
        for target, old in self.files.items():
            if old is None:
                target.unlink(missing_ok=True)
            elif now[target] != old:
                car_profile.write_text(target, old.decode())


def run_tool(step: Step, args: list[str]) -> int:
    return subprocess.run(
        [sys.executable, str(HERE / step.tool), *args],
        check=False,
        env={**os.environ, SESSION_ENV: '1'},
    ).returncode


def run_check(step: Step) -> tuple[str, list[Criterion]]:
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / 'check.json'
        print(f'\n=== Check: {step.label} ===')
        print(setup_text(step.check))
        cmd = [sys.executable, str(HERE / step.tool), '--check', '--report', str(report)]
        subprocess.run(cmd, check=False)
        return read_report(report) or ('FAIL', [])


def choose(step: Step, previous: Previous, criteria: list[Criterion]) -> str:
    """Ask what to do after a failed check: r, c, p, s or u."""
    part = 'the failed runs' if redo_args(step.key, criteria) else 'the calibration'
    keep = ('p', 'keep the previous values')
    if not previous.values and stock.values(step.key):
        keep = ('s', 'use the stock values')
    options = [('r', f'repeat {part}'), ('c', 'check again'), keep, ('u', 'use the new values')]
    if check_unmeasured(criteria):
        options[:2] = options[1::-1]
    new = step_values(step)
    old = previous.values or stock.values(step.key)
    progress.emit(
        'choice',
        options=[{'answer': a, 'label': t[0].upper() + t[1:]} for a, t in options],
        values=[{'key': k, 'new': new[k], 'previous': old.get(k)} for k in step.keys if k in new],
        criteria=[c.__dict__ for c in criteria],
    )
    words = [f'{a} to {t}' for a, t in options]
    prompt = f'Press {", ".join(words[:-1])}, and {words[-1]}: '
    while (answer := ask(prompt)) not in {'q', *(a for a, _ in options)}:
        pass
    progress.emit('choice', options=[])
    return 'p' if answer == 'q' else answer


def verify_step(step: Step) -> int:
    """
    Calibrate one step, restart teleop, then run its check.

    After a failed check the user repeats what failed, checks again, or
    chooses the values to keep. Stopping before that choice puts the previous
    values back. A step without a check passes once it is written.
    """
    previous = Previous(step)

    def stop(*_: Any) -> None:
        raise SystemExit(143)

    before = signal.signal(signal.SIGTERM, stop)
    settled = False
    try:
        code = calibrate_and_check(step, previous)
        settled = True
        return code
    finally:
        signal.signal(signal.SIGTERM, before)
        if not settled and previous.changed():
            previous.restore()
            print('Stopped. The previous values are back.')
            subprocess.Popen([*systemctl(), 'restart', TELEOP_UNIT], start_new_session=True)


def calibrate_and_check(step: Step, previous: Previous) -> int:
    def fail(reason: str, criteria: list[Criterion] | None = None) -> int:
        rows = [c.__dict__ for c in criteria or []]
        progress.emit('outcome', result='FAIL', reason=reason, criteria=rows)
        return 1

    print(f'=== {step.label} ===')
    print(setup_text(step.position))
    code = run_tool(step, [])
    if code != 0 or not previous.changed():
        previous.restore()
        reason = 'the calibration did not finish' if code != 0 else 'nothing was written'
        print(f'Calibration failed: {reason}.')
        return fail(reason)
    written = True
    while True:
        if written and not restart_teleop():
            previous.restore()
            return fail('teleop did not start again')
        if not step.check:
            progress.emit('outcome', result='PASS', reason='written')
            record_result(step.key, 'PASS', 'written', 'measured')
            return 0
        verdict, criteria = run_check(step)
        if verdict != 'FAIL':
            print(f'Check {verdict}.')
            rows = [c.__dict__ for c in criteria]
            progress.emit('outcome', result=verdict, reason='checked', criteria=rows)
            record_result(step.key, verdict, 'checked', 'measured', criteria)
            return 0
        print('The check failed.')
        answer = choose(step, previous, criteria)
        while answer == 'r' and run_tool(step, redo_args(step.key, criteria)) != 0:
            answer = choose(step, previous, criteria)
        written = answer == 'r'
        if answer == 'u':
            detail = 'the check failed, new values in use'
            record_result(step.key, 'FAIL', detail, 'measured', criteria)
            return fail('new values in use', criteria)
        if answer in ('p', 's'):
            previous.restore()
            if answer == 's':
                use_stock([step])
            else:
                print('The previous values are back.')
            restart_teleop()
            source = 'stock' if answer == 's' else 'previous'
            return fail(f'{source} values in use', criteria)


def use_stock(steps: list[Step]) -> None:
    """Write the steps' stock values into the car profile."""
    for step in steps:
        for path in stock.apply(step.key):
            print(f'Wrote {path}')
        record_result(step.key, 'STOCK', 'stock values', 'stock')


def uses_stock(step: Step, results: dict[str, Any]) -> bool:
    """Return whether the step was set to its stock values and still has them."""
    if (results.get(step.key) or {}).get('source') != 'stock':
        return False
    now, given = step_values(step), stock.values(step.key)
    return all(now[k] == given[k] for k in now if k in given)


def stock_steps(names: list[str], yes: bool) -> int:
    """Use the stock values of the named steps, or of every step that has them."""
    chosen = [s for s in STEPS if s.key in names or (not names and stock.values(s.key))]
    without = [s.key for s in chosen if not stock.values(s.key)]
    if without:
        print(f'No stock values: {", ".join(without)}. Calibrate each on this car.')
        return 2
    keys = ', '.join(s.key for s in chosen)
    if not yes and ask(f'Use the stock values for {keys}? [y/N] ') != 'y':
        return 1
    use_stock(chosen)
    return 0 if not teleop_active() or restart_teleop() else 1


def save_values(target: list[str]) -> int:
    """Write every calibration value of this car to one file."""
    try:
        print(f'Wrote {values_file.save(Path(target[0]).expanduser() if target else None)}')
    except OSError as exc:
        print(f'Not saved: {exc}')
        return 1
    return 0


def problem_text(problem: dict[str, Any]) -> str:
    limits = problem.get('limits')
    return problem['key'] + (
        f' outside {limits[0]:g} to {limits[1]:g}' if limits else f': {problem["why"]}'
    )


def load_values(path: Path, names: list[str], yes: bool) -> int:
    """Load the named steps, or every changed step, from a calibration file."""
    try:
        loaded = values_file.read(path.read_text())
    except (OSError, ValueError) as exc:
        print(f'Not loaded: {exc}')
        return 1
    missing = [n for n in names if n not in loaded.steps]
    if missing:
        print(f'Not in the file: {", ".join(missing)}.')
        return 2
    for step, problems in loaded.problems.items():
        if not names or step in names:
            print(f'{step} cannot be loaded: {"; ".join(map(problem_text, problems))}')
    if any(n in loaded.problems for n in names):
        return 1
    chosen = [
        s
        for s in values_file.changed(loaded)
        if s not in loaded.problems and (not names or s in names)
    ]
    if not chosen:
        print('No values to change.')
        return 1 if loaded.problems else 0
    for step in chosen:
        for warning in loaded.warnings.get(step, []):
            print(f'WARN  {step}: {problem_text(warning)}')
    if not yes and ask(f'Load {", ".join(chosen)} from {path.name}? [y/N] ') != 'y':
        return 1
    for written in values_file.write(loaded, chosen):
        print(f'Wrote {written}')
    by_key = {s.key: s for s in STEPS}
    for step in chosen:
        # A step without a check has nothing left to verify.
        result = 'LOADED' if by_key[step].check else 'PASS'
        record_result(step, result, f'loaded from {path.name}', 'file')
    return 0 if not teleop_active() or restart_teleop() else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar calibrate',
        description='Calibrate the car: IMUs, magnetometer, lidar yaw, odometry, steering, '
        'dynamics. '
        '`status` lists what is calibrated.',
    )
    parser.add_argument(
        'steps',
        nargs='*',
        metavar='step',
        help='status; check [steps]; stock [steps]; save [file]; load file [steps]; '
        f'or steps to run in order ({", ".join(STEP_KEYS)}); '
        f'default: all but {", ".join(OPTIONAL_KEYS)}',
    )
    parser.add_argument(
        '--verify',
        action='store_true',
        help='one step: calibrate, restart teleop, check',
    )
    parser.add_argument('--yes', action='store_true', help='stock, load: do not ask first')
    args = parser.parse_args(argv)

    config_dir = source_config_dir(Path(__file__))
    if config_dir is None:
        print('No package config directory found.', file=sys.stderr)
        return 1

    if args.steps == ['status']:
        print('\n'.join(status_lines(config_dir, color=use_color())))
        return 0

    if args.steps[:1] == ['save']:
        return save_values(args.steps[1:2])
    source = None
    if args.steps[:1] == ['load']:
        if len(args.steps) < 2:
            parser.error('load needs a file')
        source = Path(args.steps[1]).expanduser()
        args.steps = args.steps[2:]
    checking = bool(args.steps) and args.steps[0] == 'check'
    stocking = bool(args.steps) and args.steps[0] == 'stock'
    if checking or stocking:
        args.steps = args.steps[1:]
    unknown = [s for s in args.steps if s not in STEP_KEYS]
    if unknown:
        parser.print_usage(sys.stderr)
        print(f'unknown step: {", ".join(unknown)}', file=sys.stderr)
        return 2
    if source is not None:
        return load_values(source, args.steps, args.yes)
    if stocking:
        return stock_steps(args.steps, args.yes)
    chosen = select_steps(args.steps)
    if checking:
        chosen = [s for s in chosen if s.check]
        if not chosen:
            return 2
    if not teleop_active():
        print(
            f'{TELEOP_UNIT} is not running. Start it: racecar service start teleop. '
            'Then run racecar calibrate again.'
        )
        return 1
    if args.verify:
        if checking or len(chosen) != 1:
            print('--verify takes exactly one step.', file=sys.stderr)
            return 2
        return verify_step(chosen[0])
    return run_checks(chosen) if checking else run_steps(chosen)


if __name__ == '__main__':
    sys.exit(main())
