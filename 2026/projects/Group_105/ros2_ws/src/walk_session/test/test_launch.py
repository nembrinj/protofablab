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
