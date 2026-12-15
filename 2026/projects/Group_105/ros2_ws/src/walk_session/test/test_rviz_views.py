"""Checks of the RViz views: which file each opens, and the camera in it."""

from pathlib import Path

import pytest
from walk_session.rviz_views import rviz_config, VIEWS
import yaml

RVIZ_DIR = Path(__file__).resolve().parents[1] / 'rviz'


def displays(path):
    config = yaml.safe_load(Path(path).read_text())
    return {display['Name']: display for display in config['Visualization Manager']['Displays']}


@pytest.mark.parametrize('view', VIEWS)
def test_each_view_has_its_file(view):
    assert rviz_config(RVIZ_DIR, view) == RVIZ_DIR / f'{view}.rviz'


def test_an_unknown_view_is_refused():
    with pytest.raises(ValueError, match="No RViz view 'audience': full or demo"):
        rviz_config(RVIZ_DIR, 'audience')


def test_the_full_view_shows_the_camera_only_when_asked():
    assert not displays(rviz_config(RVIZ_DIR, 'full'))['Camera']['Enabled']
    copy = rviz_config(RVIZ_DIR, 'full', camera=True)
    try:
        shown = displays(copy)
        assert shown['Camera']['Enabled']
        # The rest of the view as it is, the window's layout included.
        full = displays(RVIZ_DIR / 'full.rviz')
        full['Camera']['Enabled'] = True
        assert shown == full
        assert 'QMainWindow State' in yaml.safe_load(copy.read_text())['Window Geometry']
    finally:
        copy.unlink()


def test_the_demo_view_always_shows_the_camera():
    assert rviz_config(RVIZ_DIR, 'demo', camera=True) == RVIZ_DIR / 'demo.rviz'
    assert displays(RVIZ_DIR / 'demo.rviz')['Camera']['Enabled']


def test_the_demo_view_leaves_out_what_only_runs_a_session():
    # The robot and the tracker's panel stay: where the robot is, the walker's speed.
    assert set(displays(RVIZ_DIR / 'full.rviz')) - set(displays(RVIZ_DIR / 'demo.rviz')) \
        == {'Grid (0.5 m)', 'Start zone', 'Follower panel'}
