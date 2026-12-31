"""Tests for module_program.py: what a Modules program may hold."""

import copy
import json
from pathlib import Path

import pytest
from racecar_neo_ros2_driver import module_program as mp
import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVE = {'steps': [{'block': 'steps.add', 'inputs': {'time': 1, 'speed': 1, 'angle': 0}}]}


def program(*states, **more):
    return {
        'format': mp.FORMAT,
        'version': 1,
        'start': states[0]['id'] if states else None,
        'states': list(states),
        **more,
    }


def state(number, module='stop', *rows, **more):
    return {'id': number, 'module': module, 'transitions': list(rows), **more}


def when(kind, to='b', **settings):
    return {'when': kind, 'to': to, 'settings': settings}


def wrong(bad):
    with pytest.raises(mp.ModuleError) as e:
        mp.checked(bad)
    return str(e.value), e.value.state, e.value.row


class TestComplete:
    def test_missing_settings_get_defaults(self):
        given = program(state('a', 'wall_follow', when('time')), state('b', 'end'))
        kept = copy.deepcopy(given)
        done = mp.checked(given)
        assert given == kept
        a = done['states'][0]
        assert a['name'] == 'Wall Follow' and a['speed'] == 100
        assert a['settings']['kp'] == 0.5 and a['transitions'][0]['settings'] == {'seconds': 3.0}
        assert done['max_speed'] == 0.25 and done['stop_distance'] == 0
        assert mp.checked(done) == done

    def test_other_keys_of_a_state_stay(self):
        done = mp.checked(program(state('a', 'end', at=[10, 20])))
        assert done['states'][0]['at'] == [10, 20]

    @pytest.mark.parametrize(
        'module', ['line_follow', 'wall_follow', 'marker_follow', 'car_follow']
    )
    def test_defaults_are_the_dashboards(self, module):
        name = module.replace('_', '')
        shipped = yaml.safe_load(
            (ROOT / 'scripts' / 'dashboards' / f'{name}_dashboard' / f'{name}.yaml').read_text()
        )
        for key, spec in mp.MODULES[module].items():
            assert spec.default == shipped[key], key
            assert spec.read(shipped[key]) == shipped[key], key

    def test_lost_watches_what_the_state_follows(self):
        done = mp.checked(
            program(
                state('a', 'marker_follow', when('lost')), state('b', 'stop', when('lost', 'a'))
            )
        )
        own, other = (s['transitions'][0]['settings'] for s in done['states'])
        assert own == {'what': 'marker', 'seconds': 1.0}
        assert other['what'] == 'line' and other['of']['crop_top'] == 0.6

    def test_the_shipped_programs_are_ready(self):
        files = list((ROOT / 'config' / 'modules').glob(f'*{mp.SUFFIX}'))
        assert files
        for f in files:
            mp.checked(json.loads(f.read_text()))


class TestRefused:
    def test_other_files(self):
        assert (
            wrong({'format': 'racecar-neo-modblocks'})[0] == 'The file is not a Modules program.'
        )
        assert wrong([])[0] == 'The file is not a Modules program.'
        assert 'another version' in wrong({'format': mp.FORMAT, 'version': 2})[0]

    def test_an_open_transition_is_named(self):
        bad = program(state('a', 'stop', when('time'), when('button', None)), state('b', 'end'))
        assert wrong(bad) == ('Connect On Button Press to a state.', 'a', 1)

    def test_start_must_be_connected(self):
        assert wrong(program(state('a')) | {'start': None})[0] == 'Connect Start to a state.'

    def test_finished_is_for_instruction_follow(self):
        bad = program(state('a', 'stop', when('finished')), state('b', 'end'))
        assert wrong(bad)[0] == 'Stop has no On Finish.'
        good = state('a', 'instruction_follow', when('finished'), settings={'program': DRIVE})
        mp.checked(program(good, state('b', 'end')))

    def test_a_way_out_is_required(self):
        steps = state('a', 'instruction_follow', settings={'program': DRIVE})
        assert wrong(program(steps))[:2] == ('Add the transition On Finish.', 'a')
        points = {'points': [{'x': 1, 'y': 2}]}
        only = state('a', 'waypoint_follow', when('finished', 'a'), settings=points)
        assert wrong(program(only, map='hall'))[0] == 'Add the transition On Waypoint Unreachable.'

    def test_waypoints(self):
        rows = when('finished', 'a'), when('unreachable', 'a')
        given = state('a', 'waypoint_follow', *rows, settings={'points': [{'x': 1, 'y': 2}]})
        assert wrong(program(given))[0] == 'The waypoints have no map.'
        done = mp.checked(program(given, map='hall'))
        assert done['states'][0]['settings']['points'] == [
            {'x': 1.0, 'y': 2.0, 'heading': None, 'radius': 0.25}
        ]
        assert mp.has_waypoints(done) and done['map'] == 'hall'
        assert wrong(program(state('a', 'waypoint_follow', *rows)))[0] == 'Add a waypoint.'
        for bad in ({'x': 1}, {'x': 1, 'y': 2, 'radius': 0.1}, {'x': 'a', 'y': 2}, 3):
            assert wrong(program(given | {'settings': {'points': [bad]}}, map='hall'))[1] == 'a'

    def test_waypoint_switch_is_placed(self):
        row = when('waypoint', 'a')
        assert (
            wrong(program(state('a', 'stop', row)))[0] == 'Place On Waypoint Reached on the map.'
        )
        placed = program(state('a', 'stop', when('waypoint', 'a', x=1, y=2)), map='hall')
        assert mp.has_waypoints(mp.checked(placed))
        assert not mp.has_waypoints(
            mp.checked(program(state('a', 'stop', when('localized', 'a'))))
        )

    def test_instruction_follow_needs_steps(self):
        assert wrong(program(state('a', 'instruction_follow')))[0] == 'Choose a drive program.'
        empty = state('a', 'instruction_follow', settings={'program': {'steps': []}})
        assert wrong(program(empty))[0] == 'The drive program has no steps.'

    @pytest.mark.parametrize(
        ('kind', 'settings', 'text'),
        [
            ('time', {'seconds': -1}, 'Time (s): enter a number from 0 to 3600.'),
            ('time', {'seconds': 'x'}, 'Time (s): enter a number'),
            ('time', {'seconds': float('nan')}, 'Time (s): enter a number'),
            ('time', {'minutes': 1}, 'Unknown setting: minutes.'),
            ('marker', {'target_marker': '250'}, 'enter an ID from 0 to 249'),
            ('marker', {'marker_type': '4x4'}, 'choose 5x5, 6x6'),
            ('button', {'button': 'RB'}, 'choose A, B, X, Y'),
            ('lost', {'what': 'wall'}, 'choose line, marker, object'),
        ],
    )
    def test_settings_out_of_range(self, kind, settings, text):
        message, at, row = wrong(program(state('a', 'stop', when(kind, 'a', **settings))))
        assert text in message and (at, row) == ('a', 0)

    @pytest.mark.parametrize(
        'change',
        [
            {'start': 'zz'},
            {'states': [{'id': 'a', 'module': 'fly'}]},
            {'states': [state('a'), state('a')]},
            {'states': [state('a', 'end', when('time', 'a'))]},
            {'states': [state('a', 'stop', when('time', 'zz'))]},
            {'states': [state('a', 'stop', when('fly', 'a'))]},
            {'states': [state('a', 'stop', 'time')]},
            {'states': ['a']},
        ],
    )
    def test_damaged(self, change):
        assert wrong(program(state('a')) | change)[0] == mp.DAMAGED

    @pytest.mark.parametrize('bad', [[], {}, 3])
    def test_names_of_the_wrong_kind(self, bad):
        for row in ({'module': bad}, {'transitions': [when('time') | {'when': bad}]}):
            assert wrong(program(state('a') | row))[0] == mp.DAMAGED
        assert wrong(program(state('a', 'stop', when('time') | {'to': bad})))

    def test_empty_and_too_large(self):
        assert wrong(program(state('a')) | {'states': []})[0] == 'Add a state to the program.'
        many = [state(f's{i}') for i in range(mp.MAX_STATES + 1)]
        assert 'more than 50 states' in wrong(program(*many))[0]

    def test_speeds(self):
        assert 'Speed (%)' in wrong(program(state('a', speed=101)))[0]
        assert 'Max speed' in wrong(program(state('a'), max_speed=2))[0]


class TestDraft:
    """What the page may store: a program that is not finished yet."""

    @pytest.mark.parametrize(
        'unfinished',
        [
            program(),
            program(state('a', 'stop', when('time', None))),
            program(state('a', 'instruction_follow')),
            program(state('a', 'stop'), start=None),
        ],
    )
    def test_unfinished_is_kept_but_does_not_run(self, unfinished):
        kept = mp.checked(unfinished, draft=True)
        assert mp.checked(json.loads(json.dumps(kept)), draft=True) == kept
        with pytest.raises(mp.ModuleError):
            mp.checked(unfinished)

    def test_places_on_the_graph(self):
        for given, kept in (([3, 4.5], [3, 4.5]), ([1e9, 0], None), ('x', None), ([1], None)):
            got = mp.checked(program(state('a', at=given), start_at=given))
            assert got['states'][0].get('at') == kept and got.get('start_at') == kept


def test_open_transition_is_named_as_on_the_page():
    lost = when('lost', None, what='marker')
    assert wrong(program(state('a', 'stop', lost)))[0] == 'Connect On AR Marker Loss to a state.'


def test_catalog_offers_everything_with_defaults_in_range():
    offered = mp.catalog()
    assert list(offered['modules'])[-2:] == ['stop', 'end']
    json.dumps(offered)
    groups = [m['settings'] for kind in ('modules', 'transitions') for m in offered[kind].values()]
    for settings in [*groups, *offered['finders'].values()]:
        for key, spec in settings.items():
            assert spec['label'], key
            if spec['kind'] == 'number' and spec['default'] is None:
                assert spec['optional'], key
            elif spec['kind'] == 'number':
                assert spec['low'] <= spec['default'] <= spec['high'], key
            if spec['kind'] == 'choice':
                assert spec['default'] in spec['choices'], key


class TestManualDrive:
    def test_each_control_has_one_use(self):
        twice = state('a', 'manual_drive', settings={'left': 'left_stick_up'})
        assert wrong(program(twice))[:2] == ('Left Stick Up is used twice.', 'a')
        assert mp.checked(program(twice), draft=True)

    def test_a_button_that_drives_does_not_end_the_state(self):
        s = state('a', 'manual_drive', when('button', 'a'), settings={'forward': 'A'})
        assert wrong(program(s)) == ('The A Button drives the car.', 'a', 0)
        s['transitions'][0]['settings'] = {'button': 'B'}
        assert mp.checked(program(s))

    def test_bumpers_are_not_offered(self):
        s = state('a', 'manual_drive', settings={'forward': 'RB'})
        assert wrong(program(s))[0].startswith('Forward: choose ')


def acts(*actions, **more):
    return {**program({**state('a', 'stop'), 'actions': list(actions)}), **more}


def test_actions_get_their_defaults():
    done = mp.checked(
        acts({'do': 'dot_matrix', 'settings': {'text': ' Hi '}}, {'do': 'led_strip'})
    )
    assert done['states'][0]['actions'] == [
        {'do': 'dot_matrix', 'settings': {'text': 'Hi'}},
        {'do': 'led_strip', 'settings': {'pattern': 'solid', 'color': '#00a0ff', 'rate': 1.0}},
    ]
    assert mp.checked(program(state('a', 'stop')))['states'][0]['actions'] == []
    assert mp.checked(program(state('a', 'stop')))['record'] is None


@pytest.mark.parametrize(
    ('action', 'says'),
    [
        ({'do': 'dot_matrix'}, 'Dot Matrix: enter a text.'),
        ({'do': 'dot_matrix', 'settings': {'text': 'x' * 81}}, 'up to 80 characters'),
        ({'do': 'led_strip', 'settings': {'color': 'red'}}, 'enter a color like'),
        ({'do': 'led_strip', 'settings': {'rate': 9}}, 'from 0.1 to 3'),
        ({'do': 'capture_image', 'settings': {'picture': 'map'}}, 'choose color, depth, lidar'),
        ({'do': 'fly'}, 'damaged'),
        ('fly', 'damaged'),
    ],
)
def test_a_wrong_action_names_its_state(action, says):
    with pytest.raises(mp.ModuleError, match=says) as e:
        mp.checked(acts(action))
    assert e.value.state == 'a'


def test_how_many_actions_a_state_takes():
    picture = {'do': 'capture_image'}
    mp.checked(acts(*[picture] * 4))
    with pytest.raises(mp.ModuleError, match='up to 4 Capture Image'):
        mp.checked(acts(*[picture] * 5))
    with pytest.raises(mp.ModuleError, match='up to 1 LED Strip'):
        mp.checked(acts(*[{'do': 'led_strip'}] * 2))


def test_end_takes_no_action():
    with pytest.raises(mp.ModuleError):
        mp.checked(
            program(state('a', 'stop'), {**state('z', 'end'), 'actions': [{'do': 'led_strip'}]})
        )


def test_the_recording_needs_a_preset():
    assert mp.checked(acts(record={'preset': 'state'}))['record'] == {'preset': 'state'}
    assert mp.checked(acts(record={}), draft=True)['record'] == {'preset': ''}
    with pytest.raises(mp.ModuleError, match='Record Data: choose a preset.'):
        mp.checked(acts(record={}))
