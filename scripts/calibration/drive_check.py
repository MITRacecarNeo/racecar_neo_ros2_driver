#!/usr/bin/env python3
"""
Drive check: do the odometry and steering values in use fit this car.

Drives the steering check's three runs (straight, left, right; each forward,
then back) while the operator holds RB, and compares each with the lidar.
One drive rates the odometry's distance and heading, the straight drift and
the steering table, and names the calibration to repeat. A run the lidar
cannot measure gives no verdict on what it was for.

`racecar check drive` runs it. With --bags it rates recorded runs instead.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from calibrate import record_result, setup_text, STEERING_SETUP  # noqa: E402, I100
from calibrate_steering import (  # noqa: E402
    Arc,
    differs,
    DRIFT_PASS,
    DRIFT_WARN,
    DRIVE_SPEED,
    plan_order,
    SteeringCalibrator,
    TABLE_CHECK_COMMANDS,
    TABLE_TOLERANCE,
    TABLE_WARN,
)
from racecar_neo_ros2_driver import readiness, steering  # noqa: E402

Pair = tuple[Arc, Arc]
Results = dict[tuple[float, float], Pair]

# One 2 m run repeats within about 1.3% of the lidar on the reference car; no
# calibration at all reads about 8% long.
DISTANCE_OK, DISTANCE_FAIL = 0.03, 0.06
# The heading repeats within 0.5% over the four turning legs.
HEADING_OK, HEADING_FAIL = 0.02, 0.04
AGAIN = 'Repeat the check with walls or furniture around the car'
RESULT = {readiness.OK: 'PASS', readiness.WARN: 'WARN', readiness.FAIL: 'FAIL'}
SIDES = {'steering left': 0.5, 'steering right': -0.5}
# Rows that rate each calibration.
STEP_ROWS = {
    'odom': ('odometry distance', 'odometry heading'),
    'steering': ('straight drift', *SIDES),
}


def repair(step: str) -> dict[str, str]:
    page = readiness.CALIBRATION_PAGE
    return {'repair': f'Calibrate {step}', 'link': f'{page}?step={step}'}


def unmeasured(name: str) -> readiness.Row:
    return readiness.row(name, readiness.WARN, 'could not tell', AGAIN)


def measured(row: readiness.Row) -> bool:
    return row.repair != AGAIN


def distance_row(straight: Pair | None) -> readiness.Row:
    """Rate the odometry's distance on the straight forward leg; the wheels slip backing up."""
    name = 'odometry distance'
    if straight is None:
        return unmeasured(name)
    odom, lidar = straight[0].encoder_m, straight[0].lidar_arc_m
    error = odom / lidar - 1.0
    status = readiness.grade(abs(error), DISTANCE_OK, DISTANCE_FAIL)
    detail = f'{odom:.2f} m, lidar {lidar:.2f} m ({error:+.1%})'
    return readiness.row(name, status, detail, **repair('odom'))


def heading_row(turns: Sequence[Pair]) -> readiness.Row:
    """Rate the odometry's heading over every turning leg."""
    name = 'odometry heading'
    legs = [leg for pair in turns for leg in pair]
    if not legs:
        return unmeasured(name)
    odom = sum(abs(leg.odom_heading_deg) for leg in legs)
    lidar = sum(abs(leg.heading_deg) for leg in legs)
    error = odom / lidar - 1.0
    status = readiness.grade(abs(error), HEADING_OK, HEADING_FAIL)
    detail = f'{odom:.0f} deg, lidar {lidar:.0f} deg ({error:+.1%})'
    return readiness.row(name, status, detail, **repair('odom'))


def drift_row(straight: Pair | None) -> readiness.Row:
    name = 'straight drift'
    if straight is None:
        return unmeasured(name)
    drift = math.degrees(straight[0].curvature)
    status = readiness.grade(abs(drift), DRIFT_PASS, DRIFT_WARN)
    detail = f'{abs(drift):.1f} deg per meter to the {"left" if drift > 0 else "right"}'
    return readiness.row(name, status, detail, **repair('steering'))


def side_row(
    name: str, command: float, pair: Pair | None, table: steering.SteeringTable, trim: float
) -> readiness.Row:
    """Rate one side's forward turn against the steering table; the wheels slip backing up."""
    if pair is None:
        return unmeasured(name)
    # The stored commands are in the terms of the trim the table was written for.
    want = table.curvature_for(command + trim - table.trim)
    got = pair[0].curvature
    status = readiness.OK
    if differs(got, want, TABLE_TOLERANCE):
        status = readiness.FAIL if differs(got, want, TABLE_WARN) else readiness.WARN
    detail = f'turn radius {1 / abs(got):.2f} m, table {1 / abs(want):.2f} m'
    return readiness.row(name, status, detail, **repair('steering'))


def drive_rows(
    results: Results, table: steering.SteeringTable | None, trim: float
) -> list[readiness.Row]:
    """Rate the three runs of the drive; a run missing from `results` was not measured."""
    by_command = {command: pair for (command, _), pair in results.items()}
    straight = by_command.get(0.0)
    turns = [by_command[c] for c in SIDES.values() if c in by_command]
    rows = [distance_row(straight), heading_row(turns), drift_row(straight)]
    if table is None:
        rows += [
            readiness.row(name, readiness.FAIL, 'no steering table', **repair('steering'))
            for name in SIDES
        ]
    else:
        rows += [side_row(n, c, by_command.get(c), table, trim) for n, c in SIDES.items()]
    return rows


def record(rows: Sequence[readiness.Row]) -> None:
    """Keep the drive's verdict as each calibration's last check, when all of it was measured."""
    for step, names in STEP_ROWS.items():
        mine = [r for r in rows if r.name in names]
        if not all(measured(r) for r in mine):
            continue
        status = readiness.worst(mine)
        bad = '; '.join(f'{r.name} {r.detail}' for r in mine if r.status == status)
        detail = 'drive check' if status == readiness.OK else bad
        record_result(step, RESULT[status], detail)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--report', type=Path, help='write the rows as JSON to this file')
    parser.add_argument(
        '--bags', nargs='+', type=Path, metavar='BAG', help='rate these recorded runs instead'
    )
    args = parser.parse_args(argv)
    tool = SteeringCalibrator(check=True, report=None, bags=args.bags)
    try:
        if args.bags:
            results = tool.recorded_pairs()
        else:
            print(setup_text(STEERING_SETUP), flush=True)
            results = tool.run_pairs(plan_order(TABLE_CHECK_COMMANDS, DRIVE_SPEED))
    except EOFError:
        return 1
    finally:
        tool.driver.close()
    rows = drive_rows(results, steering.load(), tool.trim)
    if not args.bags:
        record(rows)
    if args.report:
        args.report.write_text(json.dumps([r.view() for r in rows]))
    else:
        for r in rows:
            print(f'{r.status:4}  {r.name:18}  {r.detail}  {r.repair}'.rstrip())
    return 0


if __name__ == '__main__':
    sys.exit(main())
