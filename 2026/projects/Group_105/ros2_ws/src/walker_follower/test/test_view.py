"""Checks of what the follower shows in RViz, for each of its states."""

import pytest
from walker_follower import view
from walker_follower.follower import BESIDE, NOT_FOLLOWING, READY, UNSEEN, WAITING


def test_the_zone_lies_across_the_watched_strip_beside_the_robots_middle():
    middle, size = view.zone_box(1.0, path_distance_m=2.0, corridor_half_width_m=1.5)
    # walking_path: x along the path, y away from it, so the path is at negative y.
    assert middle == (0.0, -2.0)
    assert size == (2.0, 3.0)


def test_yellow_while_waiting_and_green_once_ready():
    waiting, ready = view.zone_rgb(WAITING), view.zone_rgb(READY)
    assert waiting[0] > waiting[2] and waiting[1] > waiting[2]  # yellow
    assert ready[1] > ready[0] and ready[1] > ready[2]  # green
    assert view.panel_lines(WAITING) == ['Stand here']
    assert view.panel_lines(READY) == ['Ready: walk']


@pytest.mark.parametrize('state', [BESIDE, NOT_FOLLOWING, UNSEEN, None])
def test_nothing_shown_while_it_follows_or_waits_for_anything_else(state):
    # UNSEEN also comes while it follows: "Stand here" would be wrong then.
    assert view.zone_rgb(state) is None
    assert view.panel_lines(state) == []


def test_the_panel_text_is_escaped_for_html():
    assert view.panel_text(['a < b', 'c']) == 'a &lt; b\nc'
    assert view.panel_height_px(['one']) == view.PANEL_LINE_PX + view.PANEL_LINE_PX // 2
