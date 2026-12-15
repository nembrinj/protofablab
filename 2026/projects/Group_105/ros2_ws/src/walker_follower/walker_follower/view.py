"""
What the follower shows in RViz: where the walker stands to start it, and when it is ready.

The start zone is a box on the floor, in the tracker's walking_path frame (x
along the path, the same way as position_m; y away from the path): across
the strip the tracker watches, and start_zone_m to either side of the
robot's middle along the path. Yellow while the follower waits for the
walker to stand still in it, green once it is ready; gone while it follows,
or when it waits for anything else. A panel at the top of the RViz view, in
the middle, says the same in words: the tracker's panel is in the top right
corner, the session's in the top left.

This module has no ROS imports, so it can be tested without ROS.
"""

import html

from walker_follower.follower import READY, WAITING

FRAME = 'walking_path'  # placed on the LiDAR's frame by lidar_person_tracker

ZONE_RGB = {WAITING: (1.0, 0.8, 0.1), READY: (0.2, 0.9, 0.3)}  # yellow, green
ZONE_ALPHA = 0.35  # the scan's points stay visible through it
ZONE_HEIGHT_M = 0.01

PANEL_LINES = {WAITING: ['Stand here'], READY: ['Ready: walk']}

# The panel, in pixels of the RViz view.
PANEL_WIDTH_PX = 120
PANEL_MARGIN_PX = 10  # from the top of the view
PANEL_LINE_PX = 20
PANEL_TEXT_PT = 11


def zone_box(start_zone_m, path_distance_m, corridor_half_width_m):
    """Return the start zone in walking_path: its middle (x, y) and its size (along, across)."""
    return (0.0, -path_distance_m), (2 * start_zone_m, 2 * corridor_half_width_m)


def zone_rgb(state):
    """Return the zone's colour in this state of the follower, or None when it is not shown."""
    return ZONE_RGB.get(state)


def panel_lines(state):
    """Return the panel's lines in this state of the follower; none when it is not shown."""
    return PANEL_LINES.get(state, [])


def panel_text(lines):
    """Join the lines for the panel, which reads its text as HTML."""
    return '\n'.join(html.escape(line, quote=False) for line in lines)


def panel_height_px(lines):
    return len(lines) * PANEL_LINE_PX + PANEL_LINE_PX // 2
