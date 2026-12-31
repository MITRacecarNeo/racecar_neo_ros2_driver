"""Drive step programs: the queue, the modblocks file and the ideal path."""

import json
import math

import pytest
from racecar_neo_ros2_driver import step_program as sp
from racecar_neo_ros2_driver.nav import SpeedMap
from racecar_neo_ros2_driver.steering import SteeringTable

# Straight at -0.1, as a real car's table, so a perfect car needs the correction.
TABLE = SteeringTable((-1.0, -0.1, 1.0), (-2.2, 0.0, 2.4))
SPEEDS = SpeedMap()


def step(time=1, speed=0.5, angle=0, **more):
    return {
        'block': 'steps.add',
        'inputs': {'time': time, 'speed': speed, 'angle': angle},
        **more,
    }


def repeat(count, *do):
    return {'block': 'logic.repeat', 'inputs': {'count': count}, 'bodies': {'do': list(do)}}


def run(name):
    return {'block': 'functions.run', 'inputs': {'name': name}}


def program(*steps, **functions):
    return {
        'steps': list(steps),
        'functions': [{'name': n, 'body': body} for n, body in functions.items()],
    }


class TestQueue:
    def test_repeats_and_functions_are_unrolled_in_order(self):
        p = program(step(1), repeat(2, run('turn'), step(3)), turn=[step(2, id='b')])
        found = sp.queue(p)
        assert [s.time for s in found] == [1, 2, 3, 2, 3]
        assert [s.function for s in found] == ['', 'turn', '', 'turn', '']
        assert found[1].block == 'b'

    def test_a_step_belongs_to_the_function_the_program_ran(self):
        p = program(run('outer'), outer=[run('inner')], inner=[step()])
        assert [s.function for s in sp.queue(p)] == ['outer']

    def test_a_step_without_time_is_left_out(self):
        assert sp.queue(program(step(0), repeat(0, step()))) == []

    @pytest.mark.parametrize(
        ('bad', 'message'),
        [
            (step(-1), 'Enter a time 0 or more.'),
            (step(speed=1.1), 'Enter a speed from -1 to 1.'),
            (step(angle=None), 'Enter an angle from -1 to 1.'),
            (step(time=float('nan')), 'Enter a time 0 or more.'),
            (step(speed=True), 'Enter a speed from -1 to 1.'),
            (repeat(1.5, step()), 'Enter a whole number from 0 to 1000.'),
            (run('gone'), 'Choose a function to run.'),
            ({'block': 'drive.stop'}, 'The program is damaged.'),
        ],
    )
    def test_refusals(self, bad, message):
        with pytest.raises(sp.ProgramError, match=message):
            sp.queue(program(bad))

    def test_the_block_at_fault_is_named(self):
        with pytest.raises(sp.ProgramError) as e:
            sp.queue(program(step(), step(speed=2, id='x')))
        assert e.value.block == 'x'

    def test_too_many_steps(self):
        with pytest.raises(sp.ProgramError, match='more than 500 steps'):
            sp.queue(program(repeat(1000, repeat(1000, step()))))

    def test_an_empty_repeat_ends_at_once(self):
        assert sp.queue(program(repeat(1000, repeat(1000, repeat(1000))))) == []

    def test_functions_that_run_each_other_many_times(self):
        names = [f'f{i}' for i in range(12)]
        calls = {a: [run(b)] * 10 for a, b in zip(names, names[1:], strict=False)}
        with pytest.raises(sp.ProgramError, match='too many repeats and functions'):
            sp.queue(program(run('f0'), **calls, f11=[]))

    def test_a_function_cannot_run_itself(self):
        for p in (
            program(run('a'), a=[run('b')], b=[run('a')]),
            program(step(), a=[repeat(2, run('a'))]),
        ):
            with pytest.raises(sp.ProgramError, match='runs itself'):
                sp.queue(p)

    @pytest.mark.parametrize('name', ['2nd', 'a b', '', 'for', 'queue', 'update', None])
    def test_names_python_cannot_use(self, name):
        with pytest.raises(sp.ProgramError):
            sp.queue({'steps': [], 'functions': [{'name': name, 'body': []}]})

    def test_two_functions_of_one_name(self):
        with pytest.raises(sp.ProgramError, match='Two functions'):
            sp.queue({'steps': [], 'functions': [{'name': 'a', 'body': []}] * 2})


class TestFile:
    P = program(step(1, 0.5, -0.2, id='1'), repeat(2, run('turn')), turn=[step(2)])

    def test_round_trip(self):
        data = json.loads(json.dumps(sp.to_file(self.P, 0.4)))
        found, speed = sp.from_file(data)
        assert speed == 0.4
        assert sp.to_file(found, speed) == data
        assert [(s.time, s.angle) for s in sp.queue(found)] == [(1, -0.2), (2, 0), (2, 0)]

    def test_the_file_has_only_fields_of_the_format(self):
        data = sp.to_file(self.P, 0.25)
        assert set(data) == {'format', 'version', 'library', 'variables', 'program'}
        assert '"id"' not in json.dumps(data)
        assert data['program']['update'][-1] == {'block': 'steps.follow'}

    def _changed(self, change):
        data = json.loads(json.dumps(sp.to_file(self.P, 0.25)))
        change(data)
        with pytest.raises(sp.ProgramError) as e:
            sp.from_file(data)
        return str(e.value)

    def test_other_files_are_refused(self):
        assert 'not a modblocks' in self._changed(lambda d: d.update(format='x'))
        assert 'another version' in self._changed(lambda d: d.update(version=2))

    @pytest.mark.parametrize(
        'change',
        [
            lambda d: d.update(python='import math'),
            lambda d: d.update(variables=[{'name': 'a', 'value': 1}]),
            lambda d: d['program'].update(update_slow=[{'block': 'drive.stop'}]),
            lambda d: d['program']['start'].append({'block': 'text.print'}),
            lambda d: d['program']['update'].insert(0, d['program']['update'][0]),
            lambda d: d['program']['update'][0]['bodies'].update({'else': [{'block': 'x'}]}),
            lambda d: d['program']['functions'][0]['body'].append({'block': 'python.comment'}),
            lambda d: d['program']['functions'][0]['body'].insert(0, {'block': 'steps.clear'}),
            lambda d: d['program']['functions'][0]['body'][0]['inputs'].update(
                time={'block': 'x'}
            ),
        ],
    )
    def test_a_part_the_page_would_lose_is_refused(self, change):
        assert self._changed(change) == sp.OTHER_BLOCKS


class TestIdealPath:
    def path(self, *steps, top=0.25):
        return sp.ideal_path(sp.queue(program(*steps)), top, SPEEDS, TABLE)

    def test_straight_is_straight_on_a_car_that_pulls(self):
        points, ends = self.path(step(2, 0.5, 0))
        assert ends == [[pytest.approx(2 * SPEEDS.speed_of(0.125), abs=1e-3), 0, 0]]
        assert points[-1][:2] == [pytest.approx(ends[0][0], abs=1e-3), 0]

    def test_right_is_right_and_both_sides_turn_the_same(self):
        right, left = self.path(step(1, 1, 1))[1][0], self.path(step(1, 1, -1))[1][0]
        assert right[1] < 0 and right[2] < 0
        assert left == [
            pytest.approx(right[0]),
            pytest.approx(-right[1]),
            pytest.approx(-right[2]),
        ]

    def test_back_the_way_it_came(self):
        end = self.path(step(1.3, 0.8, 0.6), step(1.3, -0.8, 0.6))[1][-1]
        assert end == pytest.approx([0, 0, 0], abs=1e-3)

    def test_a_full_circle_closes(self):
        k = abs(sp.ideal_curvature(TABLE, 1.0))
        end = self.path(step(math.tau / k / SPEEDS.speed_of(0.25), 1, 1))[1][0]
        assert end[:2] == pytest.approx([0, 0], abs=1e-3)

    def test_a_pause_stays_in_place(self):
        points, ends = self.path(step(1, 0.5), step(5, 0))
        assert ends[0] == ends[1] and len(points) == 2

    def test_the_gap_between_two_ends(self):
        assert sp.end_gap([1, 0, 0], [1.3, 0.4, math.radians(-10)]) == (
            pytest.approx(0.5),
            pytest.approx(-10),
        )
        assert sp.end_gap([0, 0, math.radians(350)], [0, 0, 0])[1] == pytest.approx(10)


class TestPython:
    # Written by the modblocks v0.3.0 converter from the file of this program.
    EXPECTED = """import racecar_core

rc = racecar_core.create_racecar()

# Drive steps to run, each [time remaining, speed, angle]
queue = []


def add_step(time, speed, angle):
    queue.append([time, speed, angle])


def follow_steps():
    speed = 0
    angle = 0
    if len(queue) > 0:
        speed = queue[0][1]
        angle = queue[0][2]
        queue[0][0] -= rc.get_delta_time()
        if queue[0][0] <= 0:
            queue.pop(0)
    rc.drive.set_speed_angle(speed, angle)


def left_turn():
    add_step(1, 1, -0.6)


def empty():
    pass


def start():
    rc.drive.stop()
    rc.drive.set_max_speed(0.25)


def update():
    if rc.controller.was_pressed(rc.controller.Button.A):
        queue.clear()
        add_step(1, 0.5, 0)
        for _ in range(2):
            left_turn()
            for _ in range(3):
                pass
        add_step(1.25, -0.5, 0)
    follow_steps()


if __name__ == "__main__":
    rc.set_start_update(start, update)
    rc.go()
"""

    @staticmethod
    def _repeat(count, body):
        return {'block': 'logic.repeat', 'inputs': {'count': count}, 'bodies': {'do': body}}

    def test_equals_the_modblocks_converter(self):
        run = {'block': 'functions.run', 'inputs': {'name': 'left_turn'}}
        found = sp.to_python(
            {
                'steps': [
                    step(1, 0.5, 0),
                    self._repeat(2, [run, self._repeat(3, [])]),
                    step(1.25, -0.5, 0),
                ],
                'functions': [
                    {'name': 'left_turn', 'body': [step(1.0, 1, -0.6)]},
                    {'name': 'empty', 'body': []},
                ],
            },
            0.25,
        )
        assert found == self.EXPECTED

    def test_an_empty_program_runs(self):
        found = sp.to_python({'steps': [], 'functions': []}, 1.0)
        assert 'def add_step' not in found and 'queue.clear()\n    follow_steps()' in found
        compile(found, 'program', 'exec')

    @pytest.mark.parametrize(
        ('value', 'text'),
        [
            (1.0, '1'),
            (-0.0, '0'),
            (0.00001, '0.00001'),
            (2.5e-7, '2.5e-7'),
            (0.1 + 0.2, '0.30000000000000004'),
        ],
    )
    def test_numbers_as_javascript_writes_them(self, value, text):
        assert f'add_step({text}, 0, 0)' in sp.to_python(
            {'steps': [step(value, 0, 0)], 'functions': []}, 0.25
        )

    def test_a_program_that_cannot_run(self):
        with pytest.raises(sp.ProgramError):
            sp.to_python({'steps': [step(1, 3, 0)], 'functions': []}, 0.25)
