"""Checks of the launch file itself; nothing is started."""

import importlib.util
from pathlib import Path
import shutil

import pytest
import yaml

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


def launch_context(entities, arguments):
    """Return a launch context with the default launch arguments and these."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions

    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value:
            context.launch_configurations[entity.name] = perform_substitutions(
                context, entity.default_value)
    context.launch_configurations.update(arguments)
    return context


def included_launch_files(launch_file, tmp_path, **arguments):
    """Return the names of the launch files the session starts with these launch arguments."""
    from launch.actions import IncludeLaunchDescription

    # The fixture finds every package in tmp_path: put empty launch files there.
    (tmp_path / 'launch').mkdir(exist_ok=True)
    for name in ('tracker.launch.py', 'follow.launch.py'):
        (tmp_path / 'launch' / name).write_text(
            'from launch import LaunchDescription\n\n\n'
            'def generate_launch_description():\n    return LaunchDescription()\n')
    entities = launch_file.generate_launch_description().entities
    context = launch_context(entities, arguments)
    started = []
    for entity in running(entities, context):
        if isinstance(entity, IncludeLaunchDescription):
            source = entity.launch_description_source
            source.get_launch_description(context)  # expands the location
            started.append(Path(source.location).name)
    return started


def running(entities, context):
    """Yield the entities that run with this context, those in groups included."""
    from launch.actions import GroupAction

    for entity in entities:
        if entity.condition is None or entity.condition.evaluate(context):
            yield entity
            if isinstance(entity, GroupAction):
                yield from running(entity.get_sub_entities(), context)


@pytest.mark.parametrize('arguments, started', [
    ({}, ['tracker.launch.py']),
    ({'follow': 'true'}, ['follow.launch.py']),
    # The tracker and the follower run on the robot: neither starts here as well.
    ({'on_robot': 'true'}, []),
    ({'follow': 'true', 'on_robot': 'true'}, []),
    # A replay without the robot's drawings: they run here too, only to draw.
    ({'on_robot': 'true', 'redraw': 'true'}, ['follow.launch.py']),
    ({'redraw': 'true'}, ['tracker.launch.py']),
])
def test_the_tracker_and_the_follower_start_once(launch_file, tmp_path, arguments, started):
    assert included_launch_files(launch_file, tmp_path, **arguments) == started


def test_the_redrawing_tracker_and_follower_send_to_nobody(launch_file):
    from launch.actions import GroupAction, IncludeLaunchDescription
    from launch.utilities import perform_substitutions
    from launch_ros.actions import SetRemap

    entities = launch_file.generate_launch_description().entities
    context = launch_context(entities, {'on_robot': 'true', 'redraw': 'true'})
    [group] = [entity for entity in running(entities, context) if isinstance(entity, GroupAction)]
    remaps = {}
    for action in group.get_sub_entities():
        if isinstance(action, SetRemap):
            remaps[perform_substitutions(context, action.src)] = \
                perform_substitutions(context, action.dst)
        if not isinstance(action, IncludeLaunchDescription):
            action.execute(context)
    # The session reads the robot's /person/state, and nothing takes the commands.
    assert remaps == {'/person/state': '/redraw/person/state',
                      '/drive_guard/cmd_vel': '/redraw/drive_guard/cmd_vel'}
    # Only for the group: the session's own nodes, after it, keep the topics.
    assert 'ros_remaps' not in context.launch_configurations


def rviz_views(launch_file, tmp_path, monkeypatch, **arguments):
    """Return the configuration files RViz opens with these launch arguments."""
    from launch.actions import OpaqueFunction

    # The fixture finds every package in tmp_path: put the views there.
    shutil.copytree(LAUNCH_FILE.parents[1] / 'rviz', tmp_path / 'rviz')
    monkeypatch.setattr(launch_file, 'Node', lambda **node: node)
    entities = launch_file.generate_launch_description().entities
    context = launch_context(entities, arguments)
    return [Path(node['arguments'][1])
            for entity in entities if isinstance(entity, OpaqueFunction)
            and entity.condition.evaluate(context)
            for node in entity.execute(context)]


@pytest.mark.parametrize('arguments, opened', [
    ({}, []),
    ({'rviz': 'true'}, ['full.rviz']),
    ({'rviz': 'true', 'view': 'demo'}, ['demo.rviz']),
    ({'rviz': 'true', 'view': 'demo', 'rviz_camera': 'true'}, ['demo.rviz']),
])
def test_rviz_opens_the_view_asked_for(launch_file, tmp_path, monkeypatch, arguments, opened):
    assert [path.name for path in rviz_views(launch_file, tmp_path, monkeypatch, **arguments)] \
        == opened


def test_rviz_camera_shows_the_camera_in_the_full_view(launch_file, tmp_path, monkeypatch):
    [config] = rviz_views(launch_file, tmp_path, monkeypatch, rviz='true', rviz_camera='true')
    try:
        assert config.parent != tmp_path / 'rviz'  # a copy: the camera is off in full.rviz
        displays = yaml.safe_load(config.read_text())['Visualization Manager']['Displays']
        assert [display['Enabled'] for display in displays if display['Name'] == 'Camera'] \
            == [True]
    finally:
        config.unlink()
