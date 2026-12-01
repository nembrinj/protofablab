"""
ROS 2 node: walks the simulated person through a scenario.

The scenario starts once the tracker has learned the empty room, which its
first message shows, and can be started again with ~/start. The node moves
the walker in Gazebo, and publishes where the walker really is.
"""

from pathlib import Path

from gait_interfaces.msg import PersonState
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from walk_simulation.walker import feet, Scenario
import yaml

PERIOD_S = 0.04
LEFT_LEG, RIGHT_LEG, BODY = 'walker_left_leg', 'walker_right_leg', 'walker_body'


def seconds(time):
    return time.nanoseconds * 1e-9


class WalkerNode(Node):

    def __init__(self):
        super().__init__('walker')
        path = Path(self.declare_parameter('scenario_file', '').value)
        self._step_length_m = self.declare_parameter('step_length_m', 0.25).value
        self._half_stance_m = self.declare_parameter('stance_width_m', 0.16).value / 2
        self._leg_height_m = self.declare_parameter('leg_height_m', 0.5).value
        if self._step_length_m <= 0:
            raise ValueError('step_length_m must be positive')
        # A wrong scenario raises here and stops the node at start-up.
        content = yaml.safe_load(path.read_text())
        self._scenario = Scenario(content['start'], content['legs'])
        self._started_s = None
        self._leg = None
        self._done = False
        self._waiting = {}  # model -> the pose request that Gazebo has not answered

        self._move = self.create_client(SetEntityPose, '/world/walking_path/set_pose')
        self._truth = self.create_publisher(Odometry, '/simulation/walker', 10)
        self._leg_names = self.create_publisher(String, '/simulation/leg', 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        self.create_service(Trigger, '~/start', self._on_start)
        self.create_timer(PERIOD_S, self._step)
        self.get_logger().info(
            f'Scenario {path.stem}, {self._scenario.duration_s:.0f} s; '
            'it starts when the tracker has learned the empty room')

    def _on_state(self, _):
        if self._started_s is None:
            self._start()

    def _on_start(self, request, response):
        self._start()
        response.success = True
        response.message = 'The scenario starts'
        return response

    def _start(self):
        self._started_s = seconds(self.get_clock().now())
        self._leg = None
        self._done = False

    def _step(self):
        now = self.get_clock().now()
        if not self._move.service_is_ready():
            self.get_logger().warn('Waiting for Gazebo', throttle_duration_sec=5.0)
            return
        time_s = -1.0 if self._started_s is None else seconds(now) - self._started_s
        state = self._scenario.at(time_s)
        left_x, right_x = feet(state.x_m, self._step_length_m)
        leg_z = self._leg_height_m / 2
        self._move_model(LEFT_LEG, left_x, state.y_m + self._half_stance_m, leg_z)
        self._move_model(RIGHT_LEG, right_x, state.y_m - self._half_stance_m, leg_z)
        self._move_model(BODY, state.x_m, state.y_m, 0.0)
        self._publish_truth(now, state)
        if self._started_s is None:
            return
        if state.leg != self._leg:
            self._leg = state.leg
            self.get_logger().info(f'Walker: {state.leg}')
        self._leg_names.publish(String(data='done' if state.done else state.leg))
        if state.done and not self._done:
            self._done = True
            self.get_logger().info('Scenario done; start it again with ~/start')

    def _move_model(self, name, x_m, y_m, z_m):
        # One request at a time: a slow simulator is not sent more than it can do.
        waiting = self._waiting.get(name)
        if waiting is not None and not waiting.done():
            return
        if waiting is not None and not (waiting.result() and waiting.result().success):
            self.get_logger().error(f'Gazebo did not move {name}', throttle_duration_sec=5.0)
        pose = Pose()
        pose.position.x, pose.position.y = float(x_m), float(y_m)
        pose.position.z = float(z_m)
        pose.orientation.w = 1.0
        self._waiting[name] = self._move.call_async(SetEntityPose.Request(
            entity=Entity(name=name, type=Entity.MODEL), pose=pose))

    def _publish_truth(self, now, state):
        message = Odometry()
        message.header.stamp = now.to_msg()
        message.header.frame_id = 'world'
        message.child_frame_id = 'walker'
        message.pose.pose.position.x = state.x_m
        message.pose.pose.position.y = state.y_m
        message.pose.pose.orientation.w = 1.0
        message.twist.twist.linear.x = state.vx_mps
        message.twist.twist.linear.y = state.vy_mps
        self._truth.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = WalkerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # stopped with Ctrl+C, or by the launch file
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
