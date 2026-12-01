"""Checks of the launch file itself; nothing is started."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('launch_ros', reason='needs ROS')

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'simulation.launch.py'


@pytest.fixture
def launch_file():
    spec = importlib.util.spec_from_file_location('simulation_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('environment', [{}, {'ROS_DOMAIN_ID': '0'}, {'ROS_DOMAIN_ID': '105'}])
def test_refuses_the_domain_of_the_real_robot(launch_file, environment):
    # There, the follower's commands would drive the real robot too.
    with pytest.raises(RuntimeError):
        launch_file.check_domain(SimpleNamespace(environment=environment))


def test_runs_on_the_domain_of_the_simulation(launch_file):
    launch_file.check_domain(SimpleNamespace(environment={'ROS_DOMAIN_ID': '77'}))


def test_the_domain_is_checked_before_anything_starts(launch_file, monkeypatch, tmp_path):
    monkeypatch.setattr(launch_file, 'get_package_share_directory', lambda _: str(tmp_path))
    first = launch_file.generate_launch_description().entities[0]
    assert type(first).__name__ == 'OpaqueFunction'
