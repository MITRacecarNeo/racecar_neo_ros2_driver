"""The clock that runs drive steps."""

from racecar_neo_ros2_driver.step_program import Step
from racecar_neo_ros2_driver.step_runner import StepRunner

STEPS = [Step(1.0, 0.5, 0.2), Step(0.5, -0.5, 0.0)]


def started(steps=STEPS):
    r = StepRunner()
    r.play(steps)
    r.tick(10.0, True)
    return r


def test_waits_for_the_car_then_runs_every_step():
    r = StepRunner()
    r.play(STEPS)
    assert r.tick(1.0, False) == (0.0, 0.2) and r.state == 'waiting'
    assert r.tick(9.0, True) == (0.5, 0.2) and r.state == 'running'
    assert r.tick(9.9, True) == (0.5, 0.2)
    assert r.tick(10.1, True) == (-0.5, 0.0) and r.index == 1
    assert r.tick(10.6, True) == (0.0, 0.0) and r.state == 'done'


def test_the_total_time_is_exact_at_any_tick_rate():
    r = started([Step(0.1, 1, 0)] * 10)
    t = 10.0
    while r.state == 'running':
        t += 0.03
        r.tick(t, True)
    assert 11.0 <= t < 11.031


def test_a_released_rb_pauses_and_holding_it_again_does_not_resume():
    r = started()
    r.tick(10.4, True)
    assert r.tick(10.42, False) == (0.0, 0.2)
    assert (r.state, r.reason) == ('paused', 'released')
    left = r.left
    r.tick(12.0, True)
    assert r.state == 'paused' and r.left == left
    r.resume()
    assert r.tick(15.0, True) == (0.5, 0.2) and r.left == left


def test_a_problem_stops_the_program_also_while_paused():
    r = started()
    assert r.tick(10.1, True, 'too_close') == (0.0, 0.0)
    assert (r.state, r.reason) == ('stopped', 'too_close')
    r.resume()
    assert r.state == 'stopped'
    r = started()
    r.pause()
    r.tick(10.2, True, 'page_closed')
    assert r.state == 'stopped'


def test_stop_and_reset():
    r = started()
    r.tick(11.1, True)
    r.stop()
    assert r.tick(11.2, True) == (0.0, 0.0) and r.index == 1
    r.reset()
    assert (r.state, r.index, r.left) == ('idle', 0, 1.0)


def test_stop_changes_nothing_when_nothing_runs():
    r = StepRunner()
    r.stop('too_close')
    r.pause()
    r.resume()
    assert r.state == 'idle' and r.tick(1.0, True) == (0.0, 0.0)
