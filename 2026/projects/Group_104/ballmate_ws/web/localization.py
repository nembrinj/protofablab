"""Small, ROS-independent localization checks for the mission controller."""
import math
from demo_math import wrap


def pose_delta(a, b):
    return math.dist(a[:2], b[:2]), abs(wrap(a[2]-b[2]))


def odom_jump(previous, current, dt):
    """Conservative physical limits; not a filter hiding encoder faults."""
    if dt <= 0:
        distance, angle = pose_delta(previous, current)
        return dt < -.005 or distance > .035 or angle > .12
    distance, angle = pose_delta(previous, current)
    return distance > .035 + .45*dt or angle > .12 + 2.0*dt


class CorrectionGuard:
    """Pause for map corrections; latch a large jump until a new mission."""
    def __init__(self):
        self.reference = None
        self.pause_since = None
        self.stable_since = None
        self.fault = None

    def check(self, correction_pose, now):
        # correction_pose is map->odom evaluated at the current robot position;
        # caller compares transforms using a common odometry pose.
        if self.fault:
            raise ValueError(self.fault)
        if self.reference is None:
            self.reference = correction_pose
            return True
        distance, angle = pose_delta(self.reference, correction_pose)
        if distance > .35 or angle > math.radians(25):
            self.fault = f'Large SLAM correction: {distance:.2f} m / {math.degrees(angle):.1f} deg; inspect diagnostics and restart mission'
            raise ValueError(self.fault)
        if distance > .07 or angle > math.radians(6):
            self.reference = correction_pose
            if self.pause_since is None:
                self.pause_since = now
            self.stable_since = now
        if self.pause_since is not None:
            if now-self.pause_since > 8:
                self.fault = 'SLAM did not stabilize for 8 seconds; restart mission after diagnostics'
                raise ValueError(self.fault)
            if now-self.stable_since < 1.2:
                return False
            self.pause_since = self.stable_since = None
        return True


class SensorPause:
    """Hold zero velocity on a short sensor outage; require stable fresh data."""
    MAX_PAUSE_S = 5.0
    STABLE_S = .6

    def __init__(self):
        self.reset()

    def reset(self):
        self.since = self.stable_since = None

    def check(self, now, healthy, resume_fresh, hard_fault=False):
        if hard_fault:
            return 'stop'
        if self.since is None:
            if healthy:
                return 'ready'
            self.since = now
        if now - self.since >= self.MAX_PAUSE_S:
            return 'stop'
        if not healthy or not resume_fresh:
            self.stable_since = None
            return 'pause'
        if self.stable_since is None:
            self.stable_since = now
        if now - self.stable_since < self.STABLE_S:
            return 'pause'
        self.reset()
        return 'resumed'


def sensor_sample(receipt, stamps, has_ranges, odom_fault=None):
    """One snapshot for safety and diagnostics; thresholds remain unchanged."""
    labels = ('LiDAR', 'odometry')
    reason = odom_fault
    if not reason:
        for label, age in zip(labels, stamps):
            if age is None or not math.isfinite(age):
                reason = f'{label}: missing or invalid timestamp'
            elif age < -.25:
                reason = f'{label}: timestamp {-age:.3f}s in future; check clock'
            elif age > 1.5:
                reason = f'{label}: timestamp {age:.3f}s old; check clock and Wi-Fi'
            if reason:
                break
    if not reason:
        for label, age in zip(labels, receipt):
            if age is None or not math.isfinite(age) or age >= 1.5:
                reason = f'{label}: no fresh messages'
                break
    if not reason and not has_ranges:
        reason = 'LiDAR: missing valid front/rear ranges'
    return not bool(reason), reason
