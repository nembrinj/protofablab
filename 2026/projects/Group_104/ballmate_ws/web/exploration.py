"""Keep exploration inside a fixed odometry circle."""
import math


def projected_radius(x, y, yaw, cx, cy, direction, step):
    return math.hypot(x + direction * step * math.cos(yaw) - cx,
                      y + direction * step * math.sin(yaw) - cy)


def inward_command(x, y, yaw, cx, cy, front, rear, nearest,
                   turn_safe, front_clear, rear_clear):
    """Return (linear, angular) for a short, safe move toward the centre."""
    desired = math.atan2(cy - y, cx - x)
    error = math.atan2(math.sin(desired - yaw), math.cos(desired - yaw))
    if abs(error) <= .15 and front > front_clear:
        return .08, 0.0
    if nearest >= turn_safe:
        return 0.0, math.copysign(min(.35, max(.12, abs(error))), error) if abs(error) > .15 else 0.0
    # If turning is unsafe, retreat only in a direction that reduces radius.
    radius = math.hypot(x-cx, y-cy)
    for direction, clearance, threshold in ((1, front, front_clear), (-1, rear, rear_clear)):
        if clearance > threshold and projected_radius(x,y,yaw,cx,cy,direction,.12) < radius-.025:
            return direction*.06, 0.0
    return 0.0, 0.0
