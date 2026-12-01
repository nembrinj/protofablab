import math
from pathlib import Path

import pytest
from walk_simulation.walker import feet, Scenario

STEP = 0.25


def spread(x):
    left, right = feet(x, STEP)
    return abs(left - right)


def test_body_is_the_middle_between_the_feet():
    for x in (-1.3, -0.2, 0.0, 0.1, 0.37, 2.0):
        assert sum(feet(x, STEP)) / 2 == pytest.approx(x)


def test_feet_close_up_and_spread_out_once_per_step():
    assert spread(0.0) == pytest.approx(STEP)
    assert spread(STEP / 2) == pytest.approx(0.0)
    assert spread(STEP) == pytest.approx(STEP)


def test_one_foot_stands_while_the_other_swings():
    before, after = feet(0.02, STEP), feet(0.2, STEP)
    assert before[0] == pytest.approx(after[0])
    assert after[1] - before[1] == pytest.approx(2 * (0.2 - 0.02))


def test_the_feet_take_turns():
    before, after = feet(STEP + 0.02, STEP), feet(STEP + 0.2, STEP)
    assert before[1] == pytest.approx(after[1])


@pytest.mark.parametrize('boundary', [-STEP, 0.0, STEP, 2 * STEP])
def test_no_foot_jumps_between_two_steps(boundary):
    before, after = feet(boundary - 1e-6, STEP), feet(boundary + 1e-6, STEP)
    assert before == pytest.approx(after, abs=1e-4)


def scenario():
    return Scenario([0, 0], [{'name': 'there', 'to': [2, 0], 'speed_mps': 0.5},
                             {'name': 'stop', 'wait_s': 3},
                             {'name': 'back', 'to': [1, 0], 'speed_mps': 0.1}])


def test_walks_to_the_place_at_the_speed():
    state = scenario().at(2.0)
    assert (state.leg, state.x_m, state.vx_mps) == ('there', 1.0, 0.5)


def test_stands_while_waiting():
    state = scenario().at(5.0)
    assert (state.leg, state.x_m, state.vx_mps) == ('stop', 2.0, 0.0)


def test_walks_back():
    state = scenario().at(8.0)
    assert state.leg == 'back'
    assert state.x_m == pytest.approx(1.9)
    assert state.vx_mps == pytest.approx(-0.1)


def test_stands_at_the_last_place_when_done():
    state = scenario().at(1000.0)
    assert (state.x_m, state.vx_mps, state.done) == (1, 0.0, True)


def test_before_the_start_stands_at_the_first_place():
    assert scenario().at(-1.0).x_m == 0.0


def test_duration():
    assert scenario().duration_s == pytest.approx(4 + 3 + 10)


@pytest.mark.parametrize('leg', [
    {'to': [1, 0], 'speed_mps': 0.1},
    {'name': 'a'},
    {'name': 'a', 'to': [1, 0], 'wait_s': 1},
    {'name': 'a', 'to': [1, 0]},
    {'name': 'a', 'to': [1, 0], 'speed_mps': 0},
    {'name': 'a', 'to': [1, 0], 'speed_mps': math.inf},
    {'name': 'a', 'to': [0, 0], 'speed_mps': 0.1},
    {'name': 'a', 'to': [1], 'speed_mps': 0.1},
    {'name': 'a', 'to': ['x', 0], 'speed_mps': 0.1},
    {'name': 'a', 'wait_s': -1},
])
def test_wrong_legs_are_refused(leg):
    with pytest.raises(ValueError):
        Scenario([0, 0], [leg])


def test_empty_scenario_and_repeated_names_are_refused():
    with pytest.raises(ValueError):
        Scenario([0, 0], [])
    with pytest.raises(ValueError):
        Scenario([0, 0], [{'name': 'a', 'wait_s': 1}, {'name': 'a', 'wait_s': 1}])


def test_the_scenarios_in_config_are_usable():
    yaml = pytest.importorskip('yaml')
    files = sorted((Path(__file__).parents[1] / 'config' / 'scenarios').glob('*.yaml'))
    assert files
    for file in files:
        content = yaml.safe_load(file.read_text())
        assert Scenario(content['start'], content['legs']).duration_s > 0
