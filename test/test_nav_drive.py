"""Tests for nav_drive.py: waypoints for Modules, against the navigator's own Commander."""

import os

import pytest
from racecar_neo_ros2_driver import nav_drive
from racecar_neo_ros2_driver.drive_lease import DriveLease, holder
from racecar_neo_ros2_driver.nav_drive import Goal, NavDrive
from racecar_neo_ros2_driver.nav_link import IDLE
from racecar_neo_ros2_driver.nav_runner import Commander


def point(x, y=0.0, heading=None, radius=0.25):
    return {'x': x, 'y': y, 'heading': heading, 'radius': radius}


TWO = (point(2), point(4, 1, 90, 0.5))


class Car:
    """The navigator without ROS, the link to it, and a clock."""

    def __init__(self, folder):
        self.now = 100.0
        self.pose, self.localized, self.stalled, self.alive = (0.0, 0.0, 0.0), True, False, True
        self.sent = []  # (verb, fields)
        self.navigator = Commander(DriveLease('nav', 'Navigation', folder, self.clock), self.clock)
        self.lease = DriveLease('modules', 'Modules', folder, self.clock)
        self.lease.take()
        self.drive = NavDrive(self, self.lease, 'modules', 'Modules', self.clock)
        self.goal = None

    def clock(self):
        return self.now

    # -- the link --

    def view(self):
        found = {**IDLE, **self.navigator.view(self.now)}
        return found if self.alive else dict(IDLE)

    def command(self, verb, **fields):
        self.sent.append((verb, fields))
        raw = {'verb': verb, **fields}
        ok, message, _ = self.navigator.command(raw, self.pose, self.localized, self.stalled, True)
        return ok, message

    def notify(self, verb, **fields):
        self.command(verb, **fields)

    # -- time --

    def run(self, seconds=0.2, steps=True):
        for _ in range(round(seconds / 0.05)):
            self.now += 0.05
            self.drive.want(self.goal)
            self.lease.hold()
            if steps:
                self.drive.step()
            self.navigator.tick(self.now, self.pose, self.localized, self.stalled)

    @property
    def verbs(self):
        return [v for v, _ in self.sent if v != 'alive']

    @property
    def state(self):
        return self.drive.status.state


@pytest.fixture
def car(tmp_path):
    c = Car(tmp_path)
    c.folder = tmp_path
    return c


def test_it_drives_under_the_lease_of_modules(car):
    car.goal = Goal(1, TWO, 0.62)
    car.run()
    assert car.verbs == ['start'] and car.drive.driving
    first = car.sent[0][1]
    assert first['pid'] == os.getpid() and first['heartbeat']
    assert first['mission']['waypoints'][1] == {
        'x': 4.0, 'y': 1.0, 'heading_deg': 90.0, 'radius_m': 0.5, 'speed_mps': 0.62,
        'dwell_sec': 0.0,
    }  # fmt: skip
    found = holder(car.folder, car.now)
    assert found.owner == 'modules' and found.nav
    assert DriveLease('nav', 'Navigation', car.folder, car.clock).follows()


def test_it_reports_the_waypoint_and_the_arrival(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    assert car.drive.status.index == 0
    car.pose = (2.0, 0.0, 0.0)
    car.run()
    assert (car.state, car.drive.status.index) == ('driving', 1)
    car.pose = (4.0, 1.0, 1.57)
    car.run()
    assert (car.state, car.drive.status.index) == ('arrived', 1) and not car.drive.driving
    car.run(1)
    assert car.verbs == ['start']
    assert not holder(car.folder, car.now).nav


def test_it_stands_at_once_and_goes_on_at_the_same_waypoint(car):
    car.goal = Goal(1, TWO, 0.6)
    car.pose = (2.0, 0.0, 0.0)
    car.run()
    car.goal = Goal(1, TWO, 0.6, go=False)
    car.run(0.05, steps=False)
    # Before any answer of the navigator, its drive bridge may not drive any more.
    assert not DriveLease('nav', 'Navigation', car.folder, car.clock).follows()
    car.run(3)
    assert car.navigator.run.state == 'paused'
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    assert car.verbs == ['start', 'pause', 'resume'] and car.drive.driving
    assert car.drive.status.index == 1


def test_another_goal_stops_the_first(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    car.goal = Goal(2, (point(9),), 0.6)
    car.run()
    assert car.verbs == ['start', 'stop', 'start'] and car.drive.status.number == 2
    car.goal = None
    car.run()
    assert car.verbs[-1] == 'stop' and not car.navigator.run.underway()
    assert car.state == 'idle'


def test_it_waits_for_the_localization(car):
    car.localized = False
    car.goal = Goal(1, TWO, 0.6)
    car.run(2)
    assert 3 <= len(car.verbs) <= 5 and set(car.verbs) == {'start'}
    assert car.drive.status.message == 'Wait until the car is localized.'
    car.localized = True
    car.run(1)
    assert car.drive.driving and car.drive.status.message == ''
    car.localized = False
    car.run()
    assert car.state == 'lost' and not car.drive.driving
    car.localized = True
    car.run()
    assert car.drive.driving


@pytest.mark.parametrize('stalled', [False, True])
def test_a_waypoint_out_of_reach(car, stalled):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    if stalled:
        car.stalled = True
    else:
        car.navigator.run.result(car.navigator.run.number, 'failed', car.now, car.pose)
    car.run()
    assert car.state == 'failed'
    car.run(1)
    assert car.verbs == ['start'] and car.state == 'failed'


def test_stopped_by_someone_else_is_out_of_reach(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    car.navigator.run.stop()
    car.run()
    assert car.state == 'failed'


def test_a_map_that_is_gone_is_not_out_of_reach(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    car.localized = None
    car.run(0.5)
    assert car.state == 'starting'


def test_a_missed_heartbeat_goes_on_from_the_same_waypoint(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    car.pose = (2.0, 0.0, 0.0)
    car.run()
    car.run(0.8, steps=False)
    assert not car.navigator.run.underway()
    car.run()
    assert car.drive.driving and car.drive.status.index == 1
    assert len(car.sent[-1][1].get('mission', {}).get('waypoints', [1])) == 1


def test_the_speed_stays_in_the_cars_band(car):
    speeds = [Goal(1, TWO, v).mission(0)['waypoints'][0]['speed_mps'] for v in (0.1, 0.7, 2.0)]
    assert speeds == [0.5, 0.7, 1.0]


def test_a_mission_of_the_planner_is_not_touched(car):
    car.navigator.command(
        {'verb': 'start', 'owner': 'planner', 'name': 'Planner',
         'mission': Goal(1, TWO, 0.6).mission(0)}, car.pose, True, False, True)  # fmt: skip
    car.run(1)
    car.drive.close()
    assert car.sent == []


def test_close_stops_the_drive(car):
    car.goal = Goal(1, TWO, 0.6)
    car.run()
    car.drive.close()
    assert not car.navigator.run.underway() and not car.lease.nav
    assert nav_drive.STEP_SEC < nav_drive.ALIVE_SEC
