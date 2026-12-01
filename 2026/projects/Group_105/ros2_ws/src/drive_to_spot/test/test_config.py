"""Checks that the settings of Nav2 fit drive_guard and the follower."""

from pathlib import Path

import pytest

yaml = pytest.importorskip('yaml')

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'nav2.yaml'
ROBOT_MAX_MPS = 0.22
GUARD_MAX_RPS = 1.0
GUARD_COMMAND_TIMEOUT_S = 0.5


@pytest.fixture
def nav2():
    content = yaml.safe_load(CONFIG.read_text())
    return {name: node['ros__parameters'] for name, node in content.items()
            if 'ros__parameters' in node}


def test_speeds_stay_below_the_limits_of_the_robot_and_the_guard(nav2):
    follow = nav2['controller_server']['FollowPath']
    smoother = nav2['velocity_smoother']
    assert follow['desired_linear_vel'] <= ROBOT_MAX_MPS
    assert follow['rotate_to_heading_angular_vel'] <= GUARD_MAX_RPS
    for limits in (smoother['max_velocity'], smoother['min_velocity']):
        assert abs(limits[0]) <= ROBOT_MAX_MPS
        assert abs(limits[2]) <= GUARD_MAX_RPS
    assert nav2['behavior_server']['max_rotational_vel'] <= GUARD_MAX_RPS


def test_stops_before_the_guard_has_to(nav2):
    assert nav2['velocity_smoother']['velocity_timeout'] < GUARD_COMMAND_TIMEOUT_S


def test_sends_the_message_type_the_guard_takes(nav2):
    for name in ('controller_server', 'behavior_server', 'velocity_smoother'):
        assert nav2[name]['enable_stamped_cmd_vel'] is True


def test_the_spot_is_reached_only_when_the_robot_stands(nav2):
    checker = nav2['controller_server']['goal_checker']
    assert checker['plugin'] == 'nav2_controller::StoppedGoalChecker'


def test_no_yaml_anchors():
    # The parameter parser of ROS does not support them.
    for token in yaml.scan(CONFIG.read_text()):
        assert not isinstance(token, (yaml.AnchorToken, yaml.AliasToken))
