"""Both step rules take the same call, and their settings match the parameter file."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

pytest.importorskip('cv2')  # foot_motion measures the motion with OpenCV
from gait_monitor.step_rules import STEP_RULES  # noqa: E402, I100

PARAMS = Path(__file__).parents[1] / 'config' / 'params.yaml'
FRAME = np.zeros((480, 640, 3), np.uint8)


def legs(left_x, right_x, right_score=0.9):
    """Return a pose from the hips down, seen from the side."""
    points = [SimpleNamespace(x=0.0, y=0.0, visibility=0.0) for _ in range(33)]
    for side, (x, score) in enumerate(((left_x, 0.9), (right_x, right_score))):
        for joint, joint_x, y in ((23, 0.5, 0.3), (25, (0.5 + x) / 2, 0.55), (27, x, 0.8)):
            points[joint + side] = SimpleNamespace(x=joint_x, y=y, visibility=score)
    return points


@pytest.mark.parametrize('name', STEP_RULES)
def test_every_rule_takes_the_time_the_frame_and_the_points(name):
    rule = STEP_RULES[name][0]()
    nobody, _ = rule.update(0.0, FRAME, [])
    gait, events = rule.update(0.1, FRAME, legs(0.45, 0.55))
    assert (nobody.legs_visible, gait.legs_visible) == (False, True)
    assert gait.steps == 0 and events == []
    assert rule.algorithm.startswith(name)


def test_one_ankle_is_enough_for_foot_motion_only():
    seen = {name: rule().update(0.0, FRAME, legs(0.45, 0.55, right_score=0.1))[0].legs_visible
            for name, (rule, _) in STEP_RULES.items()}
    assert seen == {'foot_motion': True, 'ankle_spread': False}


def test_ankle_spread_counts_feet_that_open_and_close():
    rule = STEP_RULES['ankle_spread'][0]()
    spreads = [0, 0, 0.1, 0.2, 0.1, 0, 0, 0.1, 0.2, 0.1, 0]
    for index, spread in enumerate(spreads):
        gait, _ = rule.update(index / 5, FRAME, legs(0.5 - spread / 2, 0.5 + spread / 2))
    assert gait.steps == 2


@pytest.mark.parametrize('name', STEP_RULES)
def test_the_parameter_file_has_every_setting_at_its_default(name):
    params = yaml.safe_load(PARAMS.read_text())['gait_monitor']['ros__parameters']
    settings = STEP_RULES[name][1]
    assert settings(**params[name]) == settings()
    assert set(params[name]) == set(settings.__dataclass_fields__)
