"""Small geometry helpers for local (odometry-based) robot motion."""
import math


def wrap(angle):
    """Angle in [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def marker_target(x, y, yaw, right_m, forward_m, normal_right, normal_forward,
                  left_m=0.20, stand_off_m=0.65, orientation='parallel'):
    """Goal: stand left of a visible marker, facing its front surface.

    Camera is assumed near robot center, pointing straight ahead. Positive
    camera-right is robot-right. Normal points from marker toward the camera.
    """
    if not all(math.isfinite(v) for v in
               (x, y, yaw, right_m, forward_m, normal_right, normal_forward)):
        raise ValueError('Invalid marker pose')
    if not 0.25 <= forward_m <= 3.5 or abs(right_m) > 2.0:
        raise ValueError('Marker too close, too distant, or outside usable view')
    # Project camera coordinates onto the robot's odometry x/y plane.
    forward = (math.cos(yaw), math.sin(yaw))
    right = (math.sin(yaw), -math.cos(yaw))
    marker_x = x + forward_m * forward[0] + right_m * right[0]
    marker_y = y + forward_m * forward[1] + right_m * right[1]

    front_normal_x = normal_forward * forward[0] + normal_right * right[0]
    front_normal_y = normal_forward * forward[1] + normal_right * right[1]
    size = math.hypot(front_normal_x, front_normal_y)
    if size < 0.4:
        raise ValueError('Unreliable marker orientation')
    nx, ny = front_normal_x / size, front_normal_y / size
    facing = math.atan2(-ny, -nx)
    robot_left = (-math.sin(facing), math.cos(facing))
    goal_x = marker_x + stand_off_m * nx + left_m * robot_left[0]
    goal_y = marker_y + stand_off_m * ny + left_m * robot_left[1]
    if orientation == 'parallel':
        final_yaw = wrap(facing + math.pi / 2)
    elif orientation == 'face':
        final_yaw = facing
    else:
        raise ValueError('Orientation must be parallel or face')
    return goal_x, goal_y, final_yaw


def user_location(x, y, yaw, behind_m=0.8):
    """Assume the user stands behind the robot at the memorized start pose."""
    return x - behind_m * math.cos(yaw), y - behind_m * math.sin(yaw)


def point_error(x, y, yaw, target_x, target_y):
    dx, dy = target_x - x, target_y - y
    return math.hypot(dx, dy), wrap(math.atan2(dy, dx) - yaw)
