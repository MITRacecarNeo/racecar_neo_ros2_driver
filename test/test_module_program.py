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
        assert done['max_speed'] == 0.25 and done['stop_distance'] == 0.5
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
        assert wrong(bad) == ('Connect Controller Button to a state.', 'a', 1)

    def test_start_must_be_connected(self):
        assert wrong(program(state('a')) | {'start': None})[0] == 'Connect Start to a state.'

    def test_finished_is_for_instruction_follow(self):
        bad = program(state('a', 'stop', when('finished')), state('b', 'end'))
        assert wrong(bad)[0] == 'Finished is for Instruction Follow only.'
        good = state('a', 'instruction_follow', when('finished'), settings={'program': DRIVE})
        mp.checked(program(good, state('b', 'end')))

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
    assert wrong(program(state('a', 'stop', lost)))[0] == 'Connect Loss of Marker to a state.'


def test_catalog_offers_everything_with_defaults_in_range():
    offered = mp.catalog()
    assert list(offered['modules'])[-2:] == ['stop', 'end']
    json.dumps(offered)
    groups = [m['settings'] for kind in ('modules', 'transitions') for m in offered[kind].values()]
    for settings in [*groups, *offered['finders'].values()]:
        for key, spec in settings.items():
            assert spec['label'], key
            if spec['kind'] == 'number':
                assert spec['low'] <= spec['default'] <= spec['high'], key
            if spec['kind'] == 'choice':
                assert spec['default'] in spec['choices'], key
