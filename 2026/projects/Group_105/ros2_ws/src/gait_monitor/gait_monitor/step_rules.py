"""The rules that count steps, behind one call: update(stamp_s, frame, points)."""

from walk_analysis.foot_motion import FootMotionConfig, FootMotionGait
from walk_analysis.streaming import StreamConfig, StreamingGait


class AnkleSpreadGait(StreamingGait):
    """The distance between the ankles; of the frame, it needs only the shape."""

    def update(self, stamp_s, frame, points):
        """Return (frame measurement, newly confirmed events)."""
        height, width = frame.shape[:2]
        return super().update(stamp_s, points, width / height)


# The name in the parameters: the rule and its settings.
STEP_RULES = {
    'foot_motion': (FootMotionGait, FootMotionConfig),
    'ankle_spread': (AnkleSpreadGait, StreamConfig),
}
