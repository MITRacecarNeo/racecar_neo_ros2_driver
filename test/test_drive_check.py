"""scripts/calibration/drive_check.py: the odometry and steering values against the lidar."""

import json
import math
from pathlib import Path
import sys

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
sys.path.insert(0, str(SCRIPTS / 'calibration'))

import drive_check as dc  # noqa: E402, I100
from racecar_neo_ros2_driver import readiness, steering  # noqa: E402
from scan_match import MatchResult  # noqa: E402

MATCH = MatchResult((0.0, 0.0, 0.0), 0.01, 0.9, 10)
TABLE = steering.SteeringTable((-1.0, -0.5, 0.0, 0.5, 1.0), (-2.4, -2.0, 0.0, 2.0, 2.4), None,
                               0.25, 0.0, 'test')  # fmt: skip


def leg(command, curvature, heading=50.0, scale=1.0, turn=1.0):
    """Return a leg whose odometry reads `scale` times the distance and `turn` times the turn."""
    return dc.Arc(command, curvature, heading, 1.8, MATCH, heading * turn, 1.8 * scale,
                  1.9 * scale, 1.9)  # fmt: skip


def drive(scale=1.0, turn=1.0, drift=0.0, left=2.0, right=-2.0):
    pairs = {
        0.0: leg(0.0, math.radians(drift), 0.0, scale, turn),
        0.5: leg(0.5, left, 50.0, scale, turn),
        -0.5: leg(-0.5, right, -50.0, scale, turn),
    }
    return {(c, dc.DRIVE_SPEED): (arc, arc) for c, arc in pairs.items()}


def rated(results, table=TABLE):
    return {r.name: r for r in dc.drive_rows(results, table, 0.0)}


def test_values_that_fit_pass():
    rows = rated(drive(scale=1.012, turn=1.003, drift=3.8, left=1.9))
    assert {r.status for r in rows.values()} == {readiness.OK}
    assert rows['odometry distance'].detail == '1.92 m, lidar 1.90 m (+1.2%)'
    assert rows['steering left'].detail == 'turn radius 0.53 m, table 0.50 m'
    assert not any(r.repair for r in rows.values())


@pytest.mark.parametrize(
    'values, name, status, step',
    [
        ({'scale': 1.077}, 'odometry distance', 'FAIL', 'odom'),
        ({'scale': 0.96}, 'odometry distance', 'WARN', 'odom'),
        ({'turn': 1.05}, 'odometry heading', 'FAIL', 'odom'),
        ({'drift': 7.0}, 'straight drift', 'WARN', 'steering'),
        ({'drift': -12.0}, 'straight drift', 'FAIL', 'steering'),
        ({'left': 1.7}, 'steering left', 'WARN', 'steering'),
        ({'right': -1.5}, 'steering right', 'FAIL', 'steering'),
    ],
)
def test_a_poor_value_names_its_calibration(values, name, status, step):
    rows = rated(drive(**values))
    assert rows[name].status == status
    assert rows[name].repair == f'Calibrate {step}'
    assert rows[name].link == f'calibration?step={step}'
    assert {r.status for n, r in rows.items() if n != name} == {readiness.OK}


def test_backing_up_does_not_rate_the_steering():
    results = drive()
    forward, _ = results[0.5, dc.DRIVE_SPEED]
    results[0.5, dc.DRIVE_SPEED] = (forward, leg(0.5, 1.2))
    assert rated(results)['steering left'].status == readiness.OK


def test_an_unmeasured_run_gives_no_verdict():
    results = drive()
    del results[0.0, dc.DRIVE_SPEED]
    rows = rated(results)
    for name in ('odometry distance', 'straight drift'):
        assert (rows[name].status, rows[name].detail) == (readiness.WARN, 'could not tell')
        assert rows[name].repair == dc.AGAIN and not rows[name].link
    assert rows['steering left'].status == readiness.OK
    assert {r.detail for r in rated({}).values()} == {'could not tell'}


def test_no_steering_table_fails():
    rows = rated(drive(), table=None)
    assert rows['steering left'].status == rows['steering right'].status == readiness.FAIL


def test_record_keeps_only_what_was_measured(monkeypatch):
    kept = {}
    monkeypatch.setattr(dc, 'record_result', lambda key, *result: kept.update({key: result}))
    dc.record(dc.drive_rows(drive(drift=12.0), TABLE, 0.0))
    assert kept['odom'] == ('PASS', 'drive check')
    assert kept['steering'][0] == 'FAIL' and 'straight drift' in kept['steering'][1]
    kept.clear()
    results = drive()
    del results[0.0, dc.DRIVE_SPEED]
    dc.record(dc.drive_rows(results, TABLE, 0.0))
    assert kept == {}


def test_report_file(monkeypatch, tmp_path):
    class Tool:
        trim = 0.0

        def __init__(self, **kw):
            self.driver = type('D', (), {'close': lambda self: None})()

        def run_pairs(self, plan):
            assert [c for c, _ in plan] == [0.0, 0.5, -0.5]
            return drive()

    monkeypatch.setattr(dc, 'SteeringCalibrator', Tool)
    monkeypatch.setattr(dc, 'record', lambda rows: None)
    monkeypatch.setattr(dc.steering, 'load', lambda: TABLE)
    report = tmp_path / 'rows.json'
    assert dc.main(['--report', str(report)]) == 0
    assert [r['name'] for r in json.loads(report.read_text())][0] == 'odometry distance'
