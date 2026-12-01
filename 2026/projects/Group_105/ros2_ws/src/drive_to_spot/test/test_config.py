"""Checks that the settings of Nav2 fit drive_guard, and that its commands go through it."""

import importlib.util
from pathlib import Path

import pytest

yaml = pytest.importorskip('yaml')

guard = pytest.importorskip('drive_guard.guard')

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config' / 'nav2.yaml'
GUARD = guard.GuardConfig()


@pytest.fixture
def nav2():
    content = yaml.safe_load(CONFIG.read_text())
    return {name: node['ros__parameters'] for name, node in content.items()
            if 'ros__parameters' in node}


def test_speeds_stay_below_the_limits_of_the_robot_and_the_guard(nav2):
    follow = nav2['controller_server']['FollowPath']
    smoother = nav2['velocity_smoother']
    assert follow['desired_linear_vel'] <= GUARD.max_linear_mps
    assert follow['rotate_to_heading_angular_vel'] <= GUARD.max_angular_rps
    for limits in (smoother['max_velocity'], smoother['min_velocity']):
        assert abs(limits[0]) <= GUARD.max_linear_mps
        assert abs(limits[2]) <= GUARD.max_angular_rps
    assert nav2['behavior_server']['max_rotational_vel'] <= GUARD.max_angular_rps


def test_stops_before_the_guard_has_to(nav2):
    assert nav2['velocity_smoother']['velocity_timeout'] < GUARD.command_timeout_s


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


def test_every_node_that_sends_speeds_is_kept_off_cmd_vel():
    pytest.importorskip('launch_ros', reason='needs ROS')
    spec = importlib.util.spec_from_file_location(
        'navigation_launch', PACKAGE / 'launch' / 'navigation.launch.py')
    launch_file = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_file)
    for name in ('controller_server', 'behavior_server', 'velocity_smoother'):
        assert dict(launch_file.REMAPPINGS[name])['cmd_vel'] == 'cmd_vel_nav'
    assert dict(launch_file.REMAPPINGS['velocity_smoother'])['cmd_vel_smoothed'] \
        == '/drive_guard/cmd_vel'
