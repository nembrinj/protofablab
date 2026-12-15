"""Checks of the launch file itself; nothing is started."""

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch_ros', reason='needs ROS')

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'session.launch.py'


@pytest.fixture
def launch_file(monkeypatch, tmp_path):
    """Load the launch file, without the packages it starts; gait_monitor is not there."""
    spec = importlib.util.spec_from_file_location('session_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def share(package):
        if package == 'gait_monitor':
            raise LookupError('gait_monitor is not built')
        return str(tmp_path)

    monkeypatch.setattr(module, 'get_package_share_directory', share)
    return module


def test_launch_arguments_win_over_the_yaml_files(launch_file):
    # SetParameter reverses the order: a value in params.yaml then wins over
    # the launch argument, without an error (broker_host, mode, ...).
    entities = launch_file.generate_launch_description().entities
    names = {type(entity).__name__ for entity in entities}
    assert not names & {'SetParameter', 'SetParametersFromFile'}


def test_lidar_only_session_does_not_need_gait_monitor(launch_file):
    assert launch_file.generate_launch_description().entities


def included_launch_files(launch_file, tmp_path, **arguments):
    """Return the names of the launch files the session starts with these launch arguments."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch.utilities import perform_substitutions

    # The fixture finds every package in tmp_path: put empty launch files there.
    (tmp_path / 'launch').mkdir(exist_ok=True)
    for name in ('tracker.launch.py', 'follow.launch.py'):
        (tmp_path / 'launch' / name).write_text(
            'from launch import LaunchDescription\n\n\n'
            'def generate_launch_description():\n    return LaunchDescription()\n')
    context = LaunchContext()
    entities = launch_file.generate_launch_description().entities
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value:
            context.launch_configurations[entity.name] = perform_substitutions(
                context, entity.default_value)
    context.launch_configurations.update(arguments)
    started = []
    for entity in entities:
        if isinstance(entity, IncludeLaunchDescription) \
                and (entity.condition is None or entity.condition.evaluate(context)):
            source = entity.launch_description_source
            source.get_launch_description(context)  # expands the location
            started.append(Path(source.location).name)
    return started


@pytest.mark.parametrize('arguments, started', [
    ({}, ['tracker.launch.py']),
    ({'follow': 'true'}, ['follow.launch.py']),
    # The tracker and the follower run on the robot: neither starts here as well.
    ({'on_robot': 'true'}, []),
    ({'follow': 'true', 'on_robot': 'true'}, []),
])
def test_the_tracker_and_the_follower_start_once(launch_file, tmp_path, arguments, started):
    assert included_launch_files(launch_file, tmp_path, **arguments) == started
