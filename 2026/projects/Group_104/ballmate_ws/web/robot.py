"""Simple TurtleBot3 control: LiDAR, manual driving and exploration."""

import math
import json
import time
from pathlib import Path
from threading import RLock

from demo_math import wrap, marker_target, user_location, point_error
from mission import Mission
from localization import odom_jump, SensorPause, sensor_sample
from exploration import projected_radius, inward_command

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

try:
    from turtlebot3_msgs.srv import Sound
except ImportError:
    Sound = None  # The robot still drives if the optional sound package is absent.

SOUND_FILE = Path(__file__).with_name('sound_settings.json')

# Driving settings (m/s). These affect our Python controller, not Nav2.
MAX_SECONDS = 300
MAX_RADIUS = 1.60  # Fixed local exploration area
RADIUS_MARGIN = 0.15
RADIUS_RETURN = 0.40

DRIVE_SPEED = 0.16            # Max explore speed on clear floor
TURN_SPEED = 0.35
FRONT_CLEAR = 0.20           # Exploration turns before getting too close
FRONT_CLOSE = 0.14           # Optional short reverse when crowded
REAR_CLEAR = 0.18
TURN_SAFE = 0.18             # Clearance required to rotate in place
ESCAPE_FORWARD_CLEAR = 0.30  # Prefer moving forward when a side wall is close
ESCAPE_REAR_CLEAR = 0.32     # Reverse only when forward is blocked
ESCAPE_FORWARD_STEP = 0.20  # Short recovery moves, checked continuously
ESCAPE_REVERSE_STEP = 0.15
ESCAPE_SPEED = 0.08
ESCAPE_TIMEOUT = 5.0

# Adaptive linear speed: faster when the entire front sector is clear.
REQUESTED_STOP_M = 0.10      # Desired LiDAR stop distance (from sensor!)
LIDAR_MIN_MARGIN_M = 0.02    # Respect minimum measurable distance
SLOWDOWN_START_M = 0.75
MAX_LINEAR_SPEED = 0.16
ACCELERATION = 0.22           # m/s^2; deceleration may be immediate

# Search from up to three positions; finish within the demo schedule.
SEARCH_TIMEOUT = 110            # Overall deadline, including approach and relocations
SEARCH_RADIUS = 1.70
SEARCH_POSITIONS = 3            # Look from three viewpoints if needed
SCAN_STEP_RAD = 0.35          # Stop roughly every 20 degrees
SCAN_PAUSE = 0.26             # A couple of camera frames at 8 FPS
SEARCH_TURN_SPEED = 0.56      # Fast scanning if no ball is suspected
SEARCH_DRIVE_SPEED = 0.16
SEARCH_RELOCATE_M = 0.60

BALL_TARGET_CM = 45.0
BALL_DRIVE_SPEED = 0.15
BALL_TURN_SPEED = 0.36

MARKER_LEFT_M = 0.20
MARKER_STANDOFF_M = 0.65
GOAL_SPEED = 0.16


def adaptive_speed(requested, clearance, stop_distance):
    """Limit forward/backward speed using LiDAR distance (metres)."""
    if clearance is None or clearance <= stop_distance:
        return 0.0
    factor = min(1.0, (clearance - stop_distance) /
                 (SLOWDOWN_START_M - stop_distance))
    return min(abs(requested), MAX_LINEAR_SPEED * factor)


ACTIVE = ('explore', 'search_ball', 'search_marker', 'align_marker', 'return_user', 'mission_place')


class Robot(Node):
    def __init__(self):
        super().__init__("ballmate_robot")
        self.lock = RLock()
        self.publisher = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_timer(0.1, self.tick)

        self.mode = "idle"
        self.message = "Ready"
        self.scan_time = self.odom_time = self.map_time = 0.0
        self.scan_stamp = self.odom_stamp = None
        self.odom_fault = None
        self.odom_previous = None
        self.sensor_warning = None
        self.last_sensor_issue = None
        self.map_received = self.map_rejected = 0
        self.sensor_pause = SensorPause()
        self.front = self.rear = self.nearest = None
        self.left = self.right = 0.0
        self.x = self.y = self.yaw = 0.0
        self.start_x = self.start_y = 0.0
        self.start_time = self.last_heartbeat = 0.0
        self.phase = "turn"
        self.phase_end = 0.0
        self.turn_sign = 1
        self.manual_speed = (0.0, 0.0)
        self.stop_until = 0.0
        self.block_manual_until = 0.0
        self.camera = None
        self.last_ball_seen = 0.0
        self.target_marker_id = 0
        self.marker_orientation = 'parallel' 
        self.scan_position = 1
        self.scan_angle = 0.0
        self.scan_step_angle = 0.0
        self.scan_last_yaw = 0.0
        self.search_phase = 'rotate'
        self.search_phase_end = 0.0
        self.search_direction = 1
        self.travel_heading = 0.0
        self.travel_start = (0.0, 0.0)
        self.goal = None
        self.user_pose = None  # odometry pose where robot was placed in front of user
        self.user_estimate = None
        self.marker_accuracy = None
        self.lidar_min_range = 0.0
        self.clear_front_scans = 0
        self.clear_rear_scans = 0
        self.last_linear = 0.0
        self.last_command_time = time.monotonic()
        self.sounds_enabled = True
        if SOUND_FILE.exists():
            try:
                self.sounds_enabled = bool(json.loads(SOUND_FILE.read_text())['enabled'])
            except (OSError, ValueError, KeyError, TypeError):
                pass
        self.sound_client = self.create_client(Sound, '/sound') if Sound else None
        self.confirm_cooldown = 0.0
        self.travel_distance = SEARCH_RELOCATE_M
        self.camera_gap_since = 0.0
        self.escape_start = (0.0, 0.0)
        self.escape_until = 0.0
        self.escape_direction = 0
        self.radius_returning = False
        self.explore_map_transform = None
        self.odom_frame = "odom"
        self.mission = Mission(self)

    def sound(self, kind):
        """Use TurtleBot3's built-in OpenCR buzzer (ROS 2 /sound service)."""
        if not self.sounds_enabled or not self.sound_client or not self.sound_client.service_is_ready():
            return
        # BUTTON1 (4) may be silent on some OpenCR firmware revisions.
        sounds = {'start': 1, 'found': 5, 'success': 1, 'failure': 3}
        request = Sound.Request()
        request.value = sounds[kind]
        future = self.sound_client.call_async(request)
        future.add_done_callback(self.on_sound_response)

    def on_sound_response(self, future):
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warning('OpenCR sound command rejected: ' + response.message)
        except Exception as exc:
            self.get_logger().warning(f'OpenCR sound request failed: {exc}')

    def set_sounds(self, enabled):
        with self.lock:
            self.sounds_enabled = bool(enabled)
            SOUND_FILE.write_text(json.dumps({'enabled': self.sounds_enabled}, indent=2))
        return 'Robot sounds ' + ('enabled' if enabled else 'disabled')

    def test_sound(self):
        if not self.sound_client:
            raise ValueError('turtlebot3_msgs is not installed on the laptop')
        if not self.sound_client.service_is_ready():
            raise ValueError('Robot /sound service not available; check robot bringup')
        self.sound('start')
        return 'ON beep (code 1) requested' if self.sounds_enabled else 'Enable robot sounds first'

    def stop_distance(self):
        # 10 cm is a request, not a guarantee: some LDS models cannot see that near.
        return max(REQUESTED_STOP_M, self.lidar_min_range + LIDAR_MIN_MARGIN_M)

    def stamp_age(self, stamp):
        return self.get_clock().now().nanoseconds/1e9-stamp

    @staticmethod
    def stamp(header):
        return header.stamp.sec+header.stamp.nanosec/1e9

    def on_scan(self, msg):
        front, rear, left, right, nearby = [], [], [], [], []
        for i, value in enumerate(msg.ranges):
            if math.isinf(value) and value > 0:
                value = msg.range_max
            # Positive returns below the specified range are NOT free space.
            if math.isfinite(value) and 0 < value < msg.range_min:
                value = msg.range_min
            if not math.isfinite(value) or not msg.range_min <= value <= msg.range_max:
                continue
            angle = (math.degrees(msg.angle_min + i * msg.angle_increment) + 180) % 360 - 180
            nearby.append(value)
            if abs(angle) < 30:
                front.append(value)
            elif abs(angle) > 135:
                rear.append(value)
            elif 40 < angle < 130:
                left.append(value)
            elif -130 < angle < -40:
                right.append(value)

        with self.lock:
            self.front = min(front) if front else None
            self.rear = min(rear) if rear else None
            self.lidar_min_range = msg.range_min
            self.clear_front_scans = (min(3, self.clear_front_scans + 1)
                                      if self.front is not None and self.front > SLOWDOWN_START_M else 0)
            self.clear_rear_scans = (min(3, self.clear_rear_scans + 1)
                                     if self.rear is not None and self.rear > SLOWDOWN_START_M else 0)
            self.nearest = min(nearby) if nearby else None
            self.left = min(left) if left else 0.0
            self.right = min(right) if right else 0.0
            self.scan_stamp = self.stamp(msg.header)
            self.scan_time = time.monotonic()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        with self.lock:
            stamp = self.stamp(msg.header)
            pose = (p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            if not all(math.isfinite(v) for v in pose) or not msg.header.frame_id:
                self.odom_fault = 'Invalid odometry pose or frame'
                return
            if self.odom_previous is not None:
                previous,previous_stamp = self.odom_previous
                if odom_jump(previous,pose,stamp-previous_stamp) or self.odom_frame!=msg.header.frame_id:
                    self.odom_fault = 'Raw /odom jumped or changed timestamp/frame; inspect encoder/TF diagnostics and restart dashboard'
            self.odom_previous = (pose,stamp)
            self.odom_frame = msg.header.frame_id
            self.x,self.y,self.yaw = pose
            self.odom_stamp = stamp
            self.odom_time = time.monotonic()

    def on_map(self, msg):
        with self.lock:
            if msg.header.frame_id and msg.info.width > 0 and msg.info.height > 0:
                self.map_time = time.monotonic()
                self.mission.map_msg = msg
                self.map_received += 1
            else:
                self.map_rejected += 1

    def sensor_snapshot(self):
        with self.lock:
            now = time.monotonic()
            wall = self.get_clock().now().nanoseconds / 1e9
            receipts = tuple(now - t if t else None for t in (self.scan_time, self.odom_time))
            stamps = tuple(wall - t if t is not None else None for t in (self.scan_stamp, self.odom_stamp))
            ready, warning = sensor_sample(receipts, stamps,
                all(v is not None for v in (self.front, self.rear, self.nearest)), self.odom_fault)
            if warning and self.sensor_warning is None:
                self.last_sensor_issue = {'reason': warning, 'receipt_s': receipts,
                    'stamp_age_s': stamps, 'time': wall}
            self.sensor_warning = warning
            return {'ready': ready, 'sensor_warning': warning,
                    'scan_age_s': receipts[0], 'odom_age_s': receipts[1],
                    'scan_stamp_age_s': stamps[0], 'odom_stamp_age_s': stamps[1],
                    'map_age_s': now-self.map_time if self.map_time else None,
                    'map_received': self.map_received, 'map_rejected': self.map_rejected,
                    'last_sensor_issue': self.last_sensor_issue}

    def sensors_ok(self):
        return self.sensor_snapshot()['ready']

    def distance(self):
        return math.hypot(self.x - self.start_x, self.y - self.start_y)

    def publish(self, linear=0.0, angular=0.0):
        """Send velocity; one shared speed governor for all local driving modes."""
        now = time.monotonic()
        if linear != 0:
            forward = linear > 0
            clearance = self.front if forward else self.rear
            confirmed = self.clear_front_scans if forward else self.clear_rear_scans
            # A single wide-open scan is not enough to accelerate fully.
            if clearance is not None and clearance > SLOWDOWN_START_M and confirmed < 2:
                clearance = 0.52
            if now - self.scan_time > 1.5:
                linear, angular = 0.0, 0.0
            else:
                target = adaptive_speed(linear, clearance, self.stop_distance())
                if linear * self.last_linear < 0:
                    target = 0.0  # Pause briefly before changing direction.
                elif target > abs(self.last_linear):
                    dt = min(0.2, max(0.0, now - self.last_command_time))
                    target = min(target, abs(self.last_linear) + ACCELERATION * dt)
                linear = math.copysign(target, linear)
        # Also constrain short recovery moves and the final commanded speed.
        if self.mode == "explore" and linear:
            direction = 1 if linear > 0 else -1
            predicted = projected_radius(self.x, self.y, self.yaw, self.start_x, self.start_y, direction, .08)
            radius = self.distance()
            if predicted >= MAX_RADIUS and predicted >= radius:
                linear = 0.0
        self.last_linear = linear
        self.last_command_time = now
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def stop(self, message="Stopped"):
        with self.lock:
            if self.mode == "mission_place":
                self.mission.stopped(message)
            elif self.mode == "explore" and self.mission.state == "exploring":
                self.mission.state = "mapped"
                self.mission.message = "Exploration stopped. Review RViz and select a goal site."
            self.sensor_pause.reset()
            self.mode = "idle"
            self.message = message
            if message.startswith(("Stopped:", "Mission:")):
                self.get_logger().warning(message)
            self.stop_until = time.monotonic() + 0.6
            self.block_manual_until = time.monotonic() + 0.3
            self.publish()
            if message.startswith(('Ball reached', 'ArUco alignment finished', 'At user starting')):
                self.sound('success')
            elif message.startswith(('Target not found', 'Target not found;', 'Not found',
                                      'Search stopped', 'Goal not reached', 'Cannot approach')):
                self.sound('failure')

    def start_explore(self):
        with self.lock:
            if self.mode != "idle" or not self.sensors_ok():
                raise ValueError("Robot sensors unavailable or already moving")
            now = time.monotonic()
            if self.mission.state == "exploring" and self.mission.initial is not None:
                self.start_x, self.start_y = self.mission.initial[:2]
            else:
                self.start_x, self.start_y = self.x, self.y
            self.radius_returning = False
            self.explore_map_transform = None
            self.start_time = self.last_heartbeat = now
            self.phase = "turn"
            self.phase_end = now + 0.6
            self.escape_direction = 0
            self.turn_sign = 1 if self.left >= self.right else -1
            self.mode = "explore"
            self.message = "Exploring"

    def set_camera(self, camera):
        self.camera = camera

    def remember_user(self):
        """User is assumed 0.8 m BEHIND robot at its initial placement."""
        with self.lock:
            if self.mode != 'idle' or not self.sensors_ok():
                raise ValueError('Stop moving and check sensors before Remember User')
            self.user_pose = (self.x, self.y, self.yaw)
            self.user_estimate = user_location(self.x, self.y, self.yaw)
            self.message = 'User location saved behind the robot (odometry estimate)'
            return self.message

    def start_return_user(self):
        """Return to remembered ROBOT placement, then face the user."""
        with self.lock:
            if self.mode != 'idle' or not self.sensors_ok():
                raise ValueError('Robot must be idle with fresh LiDAR and odometry')
            if self.user_pose is None:
                raise ValueError('Press Remember User at the starting position first')
            x0, y0, yaw0 = self.user_pose
            if math.hypot(self.x - x0, self.y - y0) > 2.0:
                raise ValueError('Too far for safe local return (2 m limit)')
            self.goal = (x0, y0, wrap(yaw0 + math.pi))
            self.mode = 'return_user'
            self.start_x, self.start_y = self.x, self.y
            self.start_time = self.last_heartbeat = time.monotonic()
            self.message = 'Returning to user staging point'
            return self.message

    def start_search(self, kind='ball', marker_id=0, orientation='parallel'):
        with self.lock:
            if self.mode != 'idle':
                raise ValueError('Stop current movement before searching')
            if not self.sensors_ok():
                raise ValueError('LiDAR or odometry not ready')
            if self.camera is None:
                raise ValueError('Camera not connected')
            vision = self.camera.status()
            if not vision['connected'] or not vision['calibrated']:
                raise ValueError('Fresh camera + 40 cm distance calibration required')
            if kind == 'marker' and not vision['aruco']:
                raise ValueError('OpenCV ArUco support is not installed')
            if kind not in ('ball', 'marker') or not 0 <= marker_id <= 49:
                raise ValueError('Invalid search target')
            if orientation not in ('parallel', 'face'):
                raise ValueError('Invalid marker orientation')
            self.start_x, self.start_y = self.x, self.y
            self.start_time = self.last_heartbeat = time.monotonic()
            self.mode = 'search_ball' if kind == 'ball' else 'search_marker'
            self.target_marker_id = marker_id
            self.marker_orientation = orientation
            self.scan_position = 1
            self.search_direction = 1 if self.left >= self.right else -1
            self.begin_scan()
            self.confirm_cooldown = 0.0
            self.last_ball_seen = 0.0
            self.camera_gap_since = 0.0
            self.sound('start')
            self.marker_accuracy = None
            self.message = 'Searching for orange ball' if kind == 'ball' else f'Searching for ArUco {marker_id}'
            return self.message

    def start_ball_search(self):
        return self.start_search('ball')

    def start_marker_search(self, marker_id=0, orientation='parallel'):
        return self.start_search('marker', marker_id, orientation)

    def begin_scan(self):
        self.search_phase = 'rotate'
        self.scan_angle = 0.0
        self.scan_step_angle = 0.0
        self.scan_last_yaw = self.yaw
        self.search_phase_end = 0.0
        self.confirm_cooldown = 0.0

    def choose_relocation(self):
        """Choose a heading with plenty of free space, not reverse blindly."""
        # The LiDAR sees left and right side sectors; rotate before driving.
        options = [(self.front or 0, 0.0), (self.left, math.pi / 2),
                   (self.right, -math.pi / 2), (self.rear or 0, math.pi)]
        distance, delta = max(options, key=lambda item: item[0])
        # A short move is better than spinning forever when 60 cm is unavailable.
        if distance < max(.38, self.stop_distance() + .22):
            return False
        self.travel_distance = max(.16, min(SEARCH_RELOCATE_M,
                                            distance - self.stop_distance() - .20))
        self.travel_heading = wrap(self.yaw + delta)
        self.search_phase = 'travel_turn'
        self.message = 'Full scan done; moving toward free space'
        return True

    def manual(self, direction):
        speeds = {"forward": (0.06, 0.0), "backward": (-0.05, 0.0),
                  "left": (0.0, 0.3), "right": (0.0, -0.3)}
        if direction not in speeds:
            raise ValueError("Unknown direction")
        with self.lock:
            if self.mode in ACTIVE or not self.sensors_ok():
                raise ValueError("Stop Explore or check robot sensors first")
            if time.monotonic() < self.block_manual_until:
                return
            self.mode = "manual"
            self.manual_speed = speeds[direction]
            self.last_heartbeat = time.monotonic()

    def heartbeat(self):
        with self.lock:
            if self.mode in ACTIVE:
                self.last_heartbeat = time.monotonic()

    def ros_health(self, sample=None):
        """Use the existing long-lived ROS node, not short-lived CLI discovery."""
        with self.lock:
            sample = self.sensor_snapshot() if sample is None else sample
            frame = self.odom_frame
            return {**sample,
                'publishers': {name: self.count_publishers(name) for name in
                               ('/scan', '/odom', '/tf', '/tf_static', '/map', '/submap_list','/cmd_vel')},
                'publisher_nodes': {name: [p.node_namespace.rstrip('/') + '/' + p.node_name
                                           for p in self.get_publishers_info_by_topic(name)]
                                    for name in ('/scan', '/odom', '/map', '/tf', '/tf_static','/cmd_vel')},
                'laser_tf': self.mission.tf_buffer.can_transform(frame, 'base_scan', self.mission.time_type()),
                'imu_tf': self.mission.tf_buffer.can_transform(frame, 'imu_link', self.mission.time_type()),
                'odom_frame': frame,
                'odom_fault': self.odom_fault,
                'sensor_paused': self.sensor_pause.since is not None,
            }

    def status(self, include_health=False):
        with self.lock:
            now = time.monotonic()
            sample = self.sensor_snapshot()
            state = {'mode': self.mode, 'message': self.message,
                    'distance': round(self.distance(), 2) if self.mode in ACTIVE else 0,
                    'elapsed': int(now - self.start_time) if self.mode in ACTIVE else 0,
                    'robot': sample['ready'],
                    'lidar': now - self.scan_time < 1.5,
                    'map_time': self.map_time,
                    'mission': self.mission.status(),
                    'user_saved': self.user_pose is not None,
                    'user_estimate': {'x': round(self.user_estimate[0], 2),
                                      'y': round(self.user_estimate[1], 2)} if self.user_estimate else None,
                    'scan_position': self.scan_position,
                    'search_timeout_s': SEARCH_TIMEOUT,
                    'marker_accuracy': self.marker_accuracy,
                    'front_m': round(self.front, 3) if self.front is not None else None,
                    'stop_m': round(self.stop_distance(), 3),
                    'speed_m_s': round(self.last_linear, 3),
                    'sounds_enabled': self.sounds_enabled,
                    'sound_available': bool(self.sound_client and self.sound_client.service_is_ready())}
            if include_health:
                state['ros_health'] = self.ros_health(sample)
            return state

    def choose_turn(self, now, seconds=1.5):
        """Rotate toward the side with more free space."""
        self.phase = "turn"
        self.phase_end = now + seconds
        self.turn_sign = 1 if self.left >= self.right else -1
        self.message = "Turning around obstacle"

    def can_move_within_radius(self, direction, distance):
        """Avoid leaving the local exploration area during recovery."""
        x = self.x + direction * distance * math.cos(self.yaw)
        y = self.y + direction * distance * math.sin(self.yaw)
        return math.hypot(x - self.start_x, y - self.start_y) < MAX_RADIUS

    def recover_exploration(self, now):
        """Move out of a tight spot before trying to rotate again."""
        front_limit = max(ESCAPE_FORWARD_CLEAR, self.stop_distance() + 0.12)
        rear_limit = max(ESCAPE_REAR_CLEAR, self.stop_distance() + 0.12)

        front_open = (self.front > front_limit
                      and self.can_move_within_radius(1, ESCAPE_FORWARD_STEP))
        rear_open = (self.rear > rear_limit
                     and self.can_move_within_radius(-1, ESCAPE_REVERSE_STEP))

        # Keep moving in the escape direction; do not oscillate back and forth.
        if self.escape_direction == -1 and rear_open:
            direction = -1
        elif self.escape_direction == 1 and front_open:
            direction = 1
        elif front_open:
            direction = 1
        elif rear_open:
            direction = -1
        elif self.nearest >= TURN_SAFE:
            self.choose_turn(now, 0.8)
            return
        else:
            # Never invent free space. Remain in Explore and retry on new scans.
            self.phase = 'escape_wait'
            self.message = 'Waiting for a safe escape route'
            return

        self.escape_direction = direction
        self.escape_start = (self.x, self.y)
        self.escape_until = now + ESCAPE_TIMEOUT
        self.phase = 'escape_move'
        self.message = ('Moving forward to clear side obstacle' if direction > 0
                        else 'Backing away briefly from front obstacle')

    def search_tick(self, now):
        """Scan, confirm candidates, then relocate if the target is missing."""
        vision = self.camera.status()
        # Pause immediately on stale frames; resume automatically after brief Wi-Fi gaps.
        if not vision['connected'] or vision.get('frame_age_s', 99) > 0.9:
            if not self.camera_gap_since:
                self.camera_gap_since = now
            self.publish()
            if now - self.camera_gap_since >= 7.0:
                self.stop('Stopped: camera unavailable for 7 seconds')
            else:
                self.message = 'Camera delayed: stopped and waiting for a fresh frame'
            return
        if self.camera_gap_since:
            self.start_time += min(now - self.camera_gap_since, 7.0)
            self.camera_gap_since = 0.0
        if now - self.start_time > SEARCH_TIMEOUT:
            self.stop('Target not found/reached: search time limit')
            return
        if self.distance() > SEARCH_RADIUS:
            self.stop('Search stopped: radius limit')
            return
        if self.mode == 'search_ball':
            # Two detections out of the recent frames are enough; not necessarily consecutive.
            ball = vision.get('tracked_ball') if vision['stable_ball'] else None
            if ball:
                if self.last_ball_seen == 0:
                    self.sound('found')
                self.last_ball_seen = now
                self.search_phase = 'track'
                self.track_ball(ball, vision)
                return
            # A temporary missed frame must not cause an abrupt new sweep.
            if self.search_phase == 'track':
                if now - self.last_ball_seen < 0.85:
                    self.message = 'Ball briefly lost: checking again'
                    self.publish()
                    return
                self.search_phase = 'pause'
                self.search_phase_end = now + 0.45
                self.scan_last_yaw = self.yaw
                self.scan_step_angle = 0.0
                self.message = 'Ball lost: resuming search'
                self.publish()
                return
            # Do not rotate past a candidate, but never wait indefinitely either.
            if (vision['ball'] or vision.get('ball_candidate')) and self.search_phase in ('rotate', 'pause', 'travel_drive') \
                    and now >= self.confirm_cooldown:
                self.confirm_return_phase = self.search_phase
                self.search_phase = 'confirm'
                self.search_phase_end = now + .50
                self.confirm_cooldown = now + 1.4
                self.message = 'Ball candidate: checking while stopped'
                self.publish()
                return
            if self.search_phase == 'confirm':
                self.publish()
                self.message = 'Confirming ball'
                if now >= self.search_phase_end:
                    self.search_phase = ('travel_drive' if self.confirm_return_phase == 'travel_drive'
                                         else 'rotate')
                    self.scan_step_angle = 0.0
                    self.scan_last_yaw = self.yaw
                return
        else:
            marker = next((m for m in vision.get('markers', [])
                           if m['id'] == self.target_marker_id
                           and m['id'] in vision['stable_marker_ids']
                           and m.get('pose') is not None), None)
            if marker:
                try:
                    m = marker['pose']
                    self.goal = marker_target(
                        self.x, self.y, self.yaw, m['right_m'], m['forward_m'],
                        m['normal_right'], m['normal_forward'],
                        MARKER_LEFT_M, MARKER_STANDOFF_M, self.marker_orientation)
                except ValueError:
                    self.stop('Marker detected, but pose is unreliable')
                    self.sound('failure')
                    return
                self.sound('found')
                self.mode = 'align_marker'
                self.message = f'ArUco {self.target_marker_id} found: aligning left'
                self.publish()
                return
            if any(m['id'] == self.target_marker_id for m in vision.get('markers', [])) \
                    and self.search_phase in ('rotate', 'pause', 'travel_drive') \
                    and now >= self.confirm_cooldown:
                self.confirm_return_phase = self.search_phase
                self.search_phase = 'confirm'
                self.search_phase_end = now + .6
                self.confirm_cooldown = now + 1.6
                self.message = 'Confirming ArUco marker'
                self.publish()
                return
            if self.search_phase == 'confirm':
                self.message = 'Checking ArUco marker while stopped'
                self.publish()
                if now >= self.search_phase_end:
                    self.search_phase = ('travel_drive' if self.confirm_return_phase == 'travel_drive'
                                         else 'rotate')
                    self.scan_step_angle = 0.0
                    self.scan_last_yaw = self.yaw
                return

        if self.nearest is None or self.nearest < TURN_SAFE:
            self.message = 'Search paused: too close to an obstacle'
            self.publish()
            return

        if self.search_phase == 'rotate':
            # Measure rotation via odometry so two full sweeps are meaningful.
            increment = abs(wrap(self.yaw - self.scan_last_yaw))
            self.scan_last_yaw = self.yaw
            self.scan_angle += increment
            self.scan_step_angle += increment
            if self.scan_angle >= 2 * math.pi - 0.08:
                self.publish()
                if self.scan_position >= SEARCH_POSITIONS:
                    self.stop(f'Target not found after {SEARCH_POSITIONS} complete scans')
                elif not self.choose_relocation():
                    self.stop('Target not found; insufficient space to relocate')
                return
            if self.scan_step_angle >= SCAN_STEP_RAD:
                self.search_phase = 'pause'
                self.search_phase_end = now + SCAN_PAUSE
                self.publish()
            else:
                self.message = f'Scanning {self.scan_position}/{SEARCH_POSITIONS}'
                self.publish(0, self.search_direction * SEARCH_TURN_SPEED)
            return

        if self.search_phase == 'pause':
            self.publish()
            self.message = 'Checking camera while stopped'
            if now >= self.search_phase_end:
                self.search_phase = 'rotate'
                self.scan_step_angle = 0.0
                self.scan_last_yaw = self.yaw
            return

        if self.search_phase == 'travel_turn':
            error = wrap(self.travel_heading - self.yaw)
            if abs(error) > 0.20:
                self.message = 'Turning toward free area'
                self.publish(0, SEARCH_TURN_SPEED if error > 0 else -SEARCH_TURN_SPEED)
            else:
                self.travel_start = (self.x, self.y)
                self.search_phase = 'travel_drive'
                self.publish()
            return

        if self.search_phase == 'travel_drive':
            traveled = math.hypot(self.x - self.travel_start[0],
                                  self.y - self.travel_start[1])
            if traveled >= self.travel_distance or self.front <= max(.30, self.stop_distance() + 0.16):
                self.scan_position += 1
                self.search_direction = 1 if self.left >= self.right else -1
                self.begin_scan()
                self.message = 'New viewpoint: scanning again'
                self.publish()
            else:
                self.message = 'Moving to a clearer search position'
                self.publish(SEARCH_DRIVE_SPEED, 0)

    def track_ball(self, ball, vision):
        distance = ball['distance_cm']
        if distance is not None and distance <= BALL_TARGET_CM:
            self.stop(f'Ball reached: about {distance:.0f} cm')
            return
        if self.nearest < TURN_SAFE:
            self.message = 'Paused: object too close for turning'
            self.publish()
            return
        offset = (ball['x'] - vision['width'] / 2) / (vision['width'] / 2)
        if abs(offset) > 0.16:
            self.message = 'Centering the orange ball'
            self.publish(0, -BALL_TURN_SPEED if offset > 0 else BALL_TURN_SPEED)
        elif distance is None:
            self.message = 'Waiting for ball distance'
            self.publish()
        elif self.front <= self.stop_distance():
            self.stop('Cannot approach ball safely: LiDAR obstacle')
        else:
            speed = 0.065 if distance < 75 else BALL_DRIVE_SPEED
            self.message = f'Approaching ball ({distance:.0f} cm)'
            self.publish(speed, 0)

    def drive_to_goal(self, now):
        """Small local odometry waypoint controller, NOT global Nav2."""
        if now - self.start_time > SEARCH_TIMEOUT:
            self.stop('Goal not reached within time limit')
            return
        gx, gy, final_yaw = self.goal
        distance, angle_error = point_error(self.x, self.y, self.yaw, gx, gy)
        if distance < 0.09:
            error = wrap(final_yaw - self.yaw)
            if abs(error) < 0.13:
                if self.mode == 'align_marker':
                    self.compute_marker_accuracy()
                    self.stop('ArUco alignment finished (estimated)')
                else:
                    self.stop('At user starting position, facing estimated user')
                return
            if self.nearest < TURN_SAFE:
                self.stop('Cannot finish orientation: obstacle too close')
            else:
                self.message = 'Final orientation toward marker/user'
                self.publish(0, 0.35 if error > 0 else -0.35)
            return
        if self.nearest < TURN_SAFE:
            self.stop('Local goal blocked: object too close')
        elif abs(angle_error) > 0.24:
            self.message = 'Turning toward local goal'
            self.publish(0, 0.43 if angle_error > 0 else -0.43)
        elif self.front <= self.stop_distance():
            self.stop('Local goal blocked by LiDAR; no clear direct path')
        else:
            self.message = f'Moving toward local goal ({distance:.2f} m)'
            self.publish(GOAL_SPEED if distance > 0.30 else 0.065,
                         max(-0.20, min(0.20, 0.8 * angle_error)))

    def compute_marker_accuracy(self):
        """Measured image-based estimate, if the marker is still visible."""
        if self.marker_orientation == 'parallel':
            self.marker_accuracy = {'available': False,
                                    'reason': 'Camera faces sideways; measure parallel alignment with ruler'}
            return
        vision = self.camera.status()
        marker = next((m for m in vision.get('markers', [])
                       if m['id'] == self.target_marker_id and m.get('pose')), None)
        if marker is None:
            self.marker_accuracy = {'available': False, 'reason': 'Marker not visible at end'}
            return
        pose = marker['pose']
        self.marker_accuracy = {
            'available': True,
            'lateral_error_cm': round((pose['right_m'] - MARKER_LEFT_M) * 100, 1),
            'standoff_error_cm': round((pose['forward_m'] - MARKER_STANDOFF_M) * 100, 1),
            'angle_error_deg': round(math.degrees(math.atan2(
                pose['normal_right'], -pose['normal_forward'])), 1),
            'note': 'Approximate camera estimate, not ground-truth measurement'
        }

    def check_sensor_pause(self, now, healthy):
        ages = [self.stamp_age(t) if t is not None else None
                for t in (self.scan_stamp, self.odom_stamp)]
        receipt = [now-self.scan_time, now-self.odom_time]
        # Large clock errors and raw odometry faults must never auto-resume.
        hard_fault = bool(self.odom_fault) or any(
            a is not None and (not math.isfinite(a) or a < -1.0 or (a > 10.0 and gap < 1.5))
            for a, gap in zip(ages, receipt))
        resume_fresh = (all(a is not None and -.25 <= a <= 1.0 for a in ages)
                        and all(gap < .5 for gap in receipt))
        was_paused = self.sensor_pause.since is not None
        decision = self.sensor_pause.check(now, healthy, resume_fresh, hard_fault)
        details = ', '.join(f'{name}={age:.3f}s' if age is not None else f'{name}=missing'
                            for name, age in zip(('scan','odom'),ages))
        if decision == 'stop':
            reason = self.odom_fault or ('Clock/timestamp fault; check synchronization' if hard_fault
                                          else 'Sensors did not recover within 5s')
            self.stop(f'Stopped: {reason} ({details})')
            return False
        if decision == 'pause':
            self.publish()  # Both velocities zero, every tick.
            self.message = f'Paused: waiting for fresh sensors ({details})'
            if self.mode == 'mission_place':
                self.mission.message = self.message
                self.mission.was_paused = True  # Re-check map/route and local target.
                self.mission.settle_since = None
            if not was_paused:
                self.get_logger().warning(self.message)
            return False
        if decision == 'resumed':
            self.get_logger().info('Sensor stream recovered; re-checking motion')
        return True

    def tick(self):
        with self.lock:
            now = time.monotonic()
            if self.mode == "idle":
                if now < self.stop_until:
                    self.publish()
                return

            # Heartbeat remains mandatory, including during a sensor pause.
            timeout = 0.8 if self.mode == "manual" else 5.0
            if now - self.last_heartbeat > timeout:
                self.stop("Stopped: browser connection lost")
                return
            healthy = self.sensors_ok()
            if self.mode in ('mission_place', 'explore'):
                if not self.check_sensor_pause(now, healthy):
                    return
            elif not healthy:
                self.stop("Stopped: " + (self.sensor_warning or "missing LiDAR or odometry"))
                return

            if self.mode == "manual":
                linear, angular = self.manual_speed
                # Block only the unsafe movement direction, not every direction.
                if linear > 0 and self.front <= self.stop_distance():
                    self.message = "Forward blocked; reverse or turn"
                    self.publish()
                elif linear < 0 and self.rear <= self.stop_distance():
                    self.message = "Backward blocked; turn if clear"
                    self.publish()
                elif angular != 0 and self.nearest < TURN_SAFE:
                    self.message = "Too close to rotate; move away first"
                    self.publish()
                else:
                    self.message = "Manual control"
                    self.publish(linear, angular)
                return

            if self.mode == 'mission_place':
                try:
                    self.mission.tick(now)
                except Exception as exc:
                    self.stop('Mission stopped: controller error')
                    self.get_logger().error(f'Mission controller: {exc}')
                return
            if self.mode in ('search_ball', 'search_marker'):
                self.search_tick(now)
                return
            if self.mode in ('align_marker', 'return_user'):
                # Goal is already estimated: local positioning uses LiDAR + odometry.
                self.drive_to_goal(now)
                return

            if now - self.start_time >= MAX_SECONDS:
                self.stop("Exploration finished: 5 minutes")
                return
            # Mission exploration needs a stable SLAM transform, not just odometry.
            if self.mission.state == 'exploring':
                try:
                    if not self.mission.localization_ready(now):
                        self.publish()
                        self.message = 'SLAM correction: paused until stable'
                        return
                except ValueError as exc:
                    self.stop('Stopped: ' + str(exc))
                    self.mission.state = 'localization_error'
                    self.mission.message = str(exc)
                    return

            radius = self.distance()
            if radius >= MAX_RADIUS - RADIUS_MARGIN:
                self.radius_returning = True
            if self.radius_returning:
                if radius <= MAX_RADIUS - RADIUS_RETURN:
                    self.radius_returning = False
                    self.choose_turn(now, .8)
                    self.publish()
                else:
                    linear, angular = inward_command(
                        self.x, self.y, self.yaw, self.start_x, self.start_y,
                        self.front, self.rear, self.nearest, TURN_SAFE,
                        max(FRONT_CLEAR, self.stop_distance()+.10),
                        max(ESCAPE_REAR_CLEAR, self.stop_distance()+.10))
                    self.message = ('Returning inside exploration circle' if linear or angular
                                    else 'Boundary: waiting for safe inward route')
                    self.publish(linear, angular)
                return

            # Recover automatically instead of asking someone to move the robot.
            if self.phase == 'escape_move':
                moved = math.hypot(self.x - self.escape_start[0],
                                   self.y - self.escape_start[1])
                direction = self.escape_direction
                clearance = self.front if direction > 0 else self.rear
                step = ESCAPE_FORWARD_STEP if direction > 0 else ESCAPE_REVERSE_STEP
                minimum = self.stop_distance() + 0.05
                if (moved >= step or now >= self.escape_until
                        or clearance <= minimum
                        or not self.can_move_within_radius(direction, 0.06)):
                    self.phase = 'escape_wait'
                    self.publish()
                else:
                    self.publish(direction * ESCAPE_SPEED, 0)
                return

            # Once there is room to rotate, leave recovery and keep exploring.
            if self.phase == 'escape_wait' and self.nearest >= TURN_SAFE:
                self.escape_direction = 0
                self.choose_turn(now, 0.8)
                self.publish()
                return

            # A close side obstacle may prevent turning but allow straight travel.
            if self.nearest < TURN_SAFE or self.phase == 'escape_wait':
                self.recover_exploration(now)
                self.publish()
                return

            if self.phase == 'drive' and self.front < FRONT_CLEAR:
                self.choose_turn(now)

            if self.phase == 'turn':
                if now < self.phase_end or self.front < FRONT_CLEAR:
                    if now >= self.phase_end:
                        self.phase_end = now + 0.5
                    self.message = 'Turning toward open space'
                    self.publish(0, self.turn_sign * TURN_SPEED)
                    return
                self.phase = 'drive'
                self.phase_end = now + 3.5

            if self.phase == 'drive':
                if now >= self.phase_end:
                    self.choose_turn(now, 0.8)
                    self.publish(0, self.turn_sign * TURN_SPEED)
                else:
                    self.message = 'Exploring'
                    self.publish(DRIVE_SPEED, 0)
