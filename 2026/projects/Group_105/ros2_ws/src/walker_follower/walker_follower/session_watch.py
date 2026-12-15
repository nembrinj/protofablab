"""
Whether the laptop's session runs, from what it says on /session/running.

The session (walk_session) says that it runs five times a second while it
does, and that it no longer runs when it ends. The follower drives only
while it runs: the last message said so, and is no older than timeout_s.

When no message has said that it runs for end_after_s, counted from the
start too, the follower ends itself. It was then left on the robot by a
demo that could no longer reach the robot at its end (the laptop or its
Wi-Fi gone), and would otherwise follow the walker in any later session on
the same ROS domain.

This module has no ROS imports, so it can be tested without ROS.
"""

import math


class SessionWatch:
    """What the session last said, and when it last said that it runs; times in seconds."""

    def __init__(self, timeout_s, end_after_s, now_s):
        for name, value in (('session_timeout_s', timeout_s),
                            ('end_without_session_s', end_after_s)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        if end_after_s <= timeout_s:
            raise ValueError(f'end_without_session_s ({end_after_s}) must be longer than '
                             f'session_timeout_s ({timeout_s})')
        self.timeout_s = timeout_s
        self.end_after_s = end_after_s
        self._running = False
        self._last_running_s = now_s  # the start counts as the last time it ran

    def heard(self, running, now_s):
        """Take a message from the session: whether it runs."""
        self._running = running
        if running:
            self._last_running_s = now_s

    def runs(self, now_s):
        """Whether the session runs: its last message said so, no more than timeout_s ago."""
        return self._running and self.silent_s(now_s) <= self.timeout_s

    def silent_s(self, now_s):
        """How long ago the session last said that it runs, or the watch started."""
        return now_s - self._last_running_s

    def gone(self, now_s):
        """Whether the follower should end: no word that the session runs for end_after_s."""
        return self.silent_s(now_s) > self.end_after_s
