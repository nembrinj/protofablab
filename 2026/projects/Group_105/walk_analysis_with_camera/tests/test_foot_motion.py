"""Steps from foot motion relative to the floor: camera motion and planted feet count nothing."""

import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from walk_analysis.foot_motion import FootMotionConfig, FootMotionGait

W, H, FPS = 640, 480, 25  # a webcam; per-frame motion small enough for the flow
SHANK = 120  # knee to ankle, pixels
# Smooth random texture, like real floor tiles and shoes, for the optical flow to follow.
FLOOR = cv2.GaussianBlur(np.random.default_rng(0).integers(0, 255, (H, 3 * W)).astype(np.float32),
                         (0, 0), 4)
FLOOR = cv2.normalize(FLOOR, None, 40, 220, cv2.NORM_MINMAX).astype(np.uint8)
SHOE = cv2.GaussianBlur(np.random.default_rng(1).integers(0, 255, (40, 110)).astype(np.float32),
                        (0, 0), 3)
SHOE = np.dstack([cv2.normalize(SHOE, None, 0, 120, cv2.NORM_MINMAX).astype(np.uint8)] * 3)
SHOE[-6:] = 255  # white sole


def frame(feet, pan=0.0):
    """Textured floor seen by a camera panned by `pan` px; each foot a bright shoe."""
    image = np.ascontiguousarray(FLOOR[:, int(W + pan):int(W + pan) + W])
    image = np.dstack([image] * 3)
    for x, lift in feet:
        x0, y0 = int(x - pan), int(400 - lift)
        image[y0 - 40:y0, x0 - 55:x0 + 55] = SHOE
    return image


def pose(feet, pan=0.0):
    points = [SimpleNamespace(x=0.0, y=0.0, visibility=0.0) for _ in range(33)]
    for side, (x, lift) in enumerate(feet):
        ankle_x, ankle_y = (x - pan) / W, (400 - lift - 30) / H
        points[27 + side] = SimpleNamespace(x=ankle_x, y=ankle_y, visibility=0.9)
        points[25 + side] = SimpleNamespace(x=ankle_x, y=ankle_y - SHANK / H, visibility=0.9)
    return points


def run(clip, **settings):
    counter = FootMotionGait(FootMotionConfig(**settings))
    events, gait = [], None
    for index, (feet, pan) in enumerate(clip):
        gait, new = counter.update(index / FPS, frame(feet, pan), pose(feet, pan))
        events.extend(new)
    return counter, gait, events


def stand(seconds, left=260, right=380, pan=lambda i: 0.0):
    return [([(left, 0), (right, 0)], pan(i)) for i in range(int(seconds * FPS))]


def step(start_x, end_x, other_x, seconds=0.6, height=25):
    """One foot lifts, swings from start_x to end_x and lands; the other stays."""
    n = int(seconds * FPS)
    clip = []
    for i in range(1, n + 1):
        f = i / n
        clip.append(([(start_x + (end_x - start_x) * f, height * math.sin(math.pi * f)),
                      (other_x, 0)], 0.0))
    return clip


def test_standing_still_counts_nothing():
    _, gait, events = run(stand(4))
    assert events == [] and gait.steps == 0


def test_camera_pan_over_planted_feet_counts_nothing():
    # The robot turns: the whole picture slides by up to 15 px a frame.
    clip = stand(6, pan=lambda i: 60 * math.sin(i / 6))
    _, gait, events = run(clip)
    assert events == [] and gait.steps == 0


def test_one_foot_movement_is_one_step():
    clip = stand(1) + step(260, 420, 380) + stand(2, left=420)
    counter, gait, events = run(clip)
    assert gait.steps == 1 and len(events) == 1
    assert events[0].event_id == 1 and events[0].run_id == counter.run_id
    # Timed at landing, at the end of the swing (1.0 s + 0.6 s).
    assert events[0].stamp_s == pytest.approx(1.6, abs=0.25)


def test_slow_walk_counts_every_step_and_reports_cadence():
    clip, back, front = stand(1, left=120, right=200), 120, 200
    for _ in range(4):           # 4 small steps, 2.5 s apart, like a slow patient
        clip += step(back, front + 80, front) + stand(1.9, left=front, right=front + 80)
        back, front = front, front + 80
    _, gait, events = run(clip)
    assert gait.steps == 4 and len(events) == 4
    # Landings at the end of each swing. Where the swinging foot passes behind the
    # planted one the motion dips, which may time that step up to half a swing early.
    landed = [1.6 + 2.5 * k for k in range(4)]
    assert [e.stamp_s for e in events] == pytest.approx(landed, abs=0.5)
    assert all(e.foot == 'L' for e in events)   # the first foot is the one that moves
    assert gait.cadence_spm == pytest.approx(24, abs=3)


def test_lost_legs_give_no_motion_and_no_step():
    counter = FootMotionGait()
    gait, events = counter.update(0.0, frame([(260, 0), (380, 0)]), [])
    assert not gait.pose_detected and not gait.legs_visible and events == []
    assert math.isnan(counter.motion)


def test_timestamps_must_increase():
    counter = FootMotionGait()
    counter.update(1.0, frame([(260, 0), (380, 0)]), [])
    with pytest.raises(ValueError):
        counter.update(1.0, frame([(260, 0), (380, 0)]), [])


@pytest.mark.parametrize('settings', [dict(motion_on=0.5, motion_off=0.6), dict(dip_ratio=1.0),
                                      dict(settle_s=0), dict(percentile=101)])
def test_invalid_config_is_rejected(settings):
    with pytest.raises(ValueError):
        FootMotionConfig(**settings)
