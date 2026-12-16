"""
ROS 2 node: the walker's state in, walk summaries and spoken cues out.

Also shows a panel of the session in RViz (see view.py), and says that it
runs on /session/running: walker_follower drives the robot only while it does.
"""

from dataclasses import fields
import math
import signal
import time

from gait_interfaces.msg import GaitState, PersonState, StepEvent, WalkSummary
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rviz_2d_overlay_msgs.msg import OverlayText
from std_msgs.msg import Bool, ColorRGBA, String
from walk_session import view
from walk_session.camera import CameraFrame, CameraHistory, CameraStep
from walk_session.session import Seen, SessionConfig, WalkSession

RUNNING_PERIOD_S = 0.2
ENDED_REPEATS = 3  # the end is said this often, 0.05 s apart, in case one is lost over Wi-Fi
SENT_WAIT_S = 1.0  # at the end, how long the last walks may take to reach the reporter
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


class SessionNode(Node):

    def __init__(self):
        super().__init__('walk_session')
        # A wrong parameter raises here and stops the node at start-up.
        config = SessionConfig(**{
            field.name: self.declare_parameter(field.name, field.default).value
            for field in fields(SessionConfig)
        })
        self._stop_cue = self.declare_parameter(
            'stop_cue', 'Take your time, start again when ready').value
        self._state_timeout_s = self.declare_parameter('state_timeout_s', 2.0).value
        self._session = WalkSession(config)
        self._camera_enabled = self.declare_parameter('camera_enabled', False).value
        self._require_camera = self.declare_parameter('require_camera', False).value
        if self._require_camera and not self._camera_enabled:
            raise ValueError('require_camera needs camera_enabled')
        self._camera_wait_s = self.declare_parameter('camera_wait_s', 1.0).value
        self._camera_timeout_s = self.declare_parameter('camera_timeout_s', 2.0).value
        if not all(math.isfinite(value) and value > 0 for value in
                   (self._camera_wait_s, self._camera_timeout_s)):
            raise ValueError('camera wait and timeout must be finite and positive')
        self._camera = CameraHistory(
            stop_speed_mps=config.stop_speed_mps,
            following_stop_speed_mps=config.following_stop_speed_mps,
            max_context_gap_s=config.lost_s,
            min_coverage=self.declare_parameter('camera_min_coverage', 0.5).value)
        self._last_person_stamp = None
        self._last_header = None  # of the last walker state
        self._camera_received = None
        self._camera_usable = False
        self._paused = False
        self._pending = []
        # The laptop's clock: the robot's clock may be wrong.
        self._session_id = time.strftime('%Y%m%d-%H%M%S')
        self._last_state = self.get_clock().now()

        self._summaries = self.create_publisher(WalkSummary, '/session/walk_summary', 10)
        self._cues = self.create_publisher(String, '/session/cue', 10)
        self._panel = self.create_publisher(OverlayText, '~/panel', 10)
        self._running = self.create_publisher(Bool, '/session/running', 10)
        # Steady, so that it also runs while a replay's clock stands still.
        self.create_timer(RUNNING_PERIOD_S, lambda: self.say_running(True),
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        if self._camera_enabled:
            self.create_subscription(GaitState, '/gait/state', self._on_camera, 10)
            self.create_subscription(StepEvent, '/gait/steps', self._on_step, 100)
            self.create_timer(0.1, self._finish_pending)
        self.create_timer(1.0, self._check_states)
        self.get_logger().info(f'Session {self._session_id} started, waiting for the walker')

    def _on_state(self, state):
        self._last_state = self.get_clock().now()
        stamp_s = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        if self._last_person_stamp is not None and stamp_s < self._last_person_stamp:
            self.get_logger().error('Walk in progress dropped: the time went back')
            self._session.forget_walk()
            self._camera.reset()
            self._pending.clear()
        self._last_person_stamp = stamp_s
        self._last_header = state.header
        seen = Seen(stamp_s, state.people_count, state.position_m, state.speed_mps, state.steps,
                    state.following)
        if self._require_camera and not self._camera_ready():
            self._pause_camera()
            return
        if self._paused:
            self._paused = False
            self.get_logger().info('Camera usable again; waiting for a new walk')
        try:
            update = self._session.update(seen)
        except ValueError as error:
            self._session.forget_walk()
            self._camera.reset()
            self._pending.clear()
            self.get_logger().error(f'Walk in progress dropped: {error}')
            return
        if self._camera_enabled:
            self._camera.add_person(seen)
        if update.ended:
            if self._camera_enabled:
                self._pending.append((update.ended, state.header,
                                      time.monotonic() + self._camera_wait_s))
            else:
                self._publish_walk(update.ended, state.header)
        if update.started:
            self.get_logger().info(f'Walk {update.started} started')
        if update.stopped:
            self.get_logger().info(f'Walk {self._session.walks}: the walker stopped')
            self._cues.publish(String(data=self._stop_cue))
        if self._panel.get_subscription_count() > 0:
            self._panel.publish(self._draw())

    def _draw(self):
        """Return the panel with the walk in progress, in the top left."""
        lines = view.panel_lines(self._session.progress, self._session.walks)
        return OverlayText(
            action=OverlayText.ADD,
            width=view.PANEL_WIDTH_PX, height=view.panel_height_px(lines),
            horizontal_alignment=OverlayText.LEFT, vertical_alignment=OverlayText.TOP,
            horizontal_distance=view.PANEL_MARGIN_PX, vertical_distance=view.PANEL_MARGIN_PX,
            bg_color=ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.7),
            fg_color=ColorRGBA(r=1.0, g=0.9, b=0.6, a=1.0),
            text_size=float(view.PANEL_TEXT_PT), text=view.panel_text(lines))

    def _publish_walk(self, walk, header):
        summary = WalkSummary()
        summary.header = header
        summary.session_id = self._session_id
        summary.walk = walk.number
        summary.measured = walk.measured
        summary.duration_s = walk.duration_s
        summary.steps = walk.steps
        summary.cadence_spm = walk.cadence_spm
        summary.speed_mps = walk.speed_mps
        summary.stops = walk.stops
        summary.start_time_s = walk.start_time_s
        summary.end_time_s = walk.end_time_s
        camera = self._camera.summarize(walk.start_time_s, walk.end_time_s, walk.moving_s)
        summary.camera_valid = camera.valid and walk.measured
        summary.camera_steps = camera.steps
        summary.camera_cadence_spm = camera.cadence_spm if summary.camera_valid else math.nan
        summary.camera_coverage = camera.coverage
        summary.camera_model = camera.model
        summary.camera_algorithm = camera.algorithm
        self._summaries.publish(summary)
        self.get_logger().info(
            f'Walk {walk.number} ended: {"measured" if walk.measured else "not measured"}, '
            f'{walk.duration_s:.1f} s, {walk.steps} steps, {walk.cadence_spm:.0f} steps/min, '
            f'{walk.speed_mps:.2f} m/s, {walk.stops} stops')

    def say_running(self, running):
        self._running.publish(Bool(data=running))

    def destroy_node(self):
        if self.context.ok():
            # The follower stops at once, not only once it no longer hears the session.
            for _ in range(ENDED_REPEATS):
                self.say_running(False)
                time.sleep(0.05)
            for walk, header, _ in self._pending:
                self._publish_walk(walk, header)
            self._send_walk_in_progress()
            # The reporter ends a little after this node, and takes them then.
            if not self._summaries.wait_for_all_acked(Duration(seconds=SENT_WAIT_S)):
                self.get_logger().warn('The last walks may not have reached the reporter')
        elif self._pending or self._session.walk_in_progress:
            self.get_logger().warn('ROS stopped before the last walks could be sent')
        self._pending.clear()
        super().destroy_node()

    def _send_walk_in_progress(self):
        number = self._session.walk_in_progress
        walk = self._session.finish()
        if walk:
            self.get_logger().info(f'Walk {number}: the session ended')
            self._publish_walk(walk, self._last_header)
        elif number:
            self.get_logger().warn(f'Walk {number} had only just started; it is not sent')

    def _check_states(self):
        if self._require_camera and not self._camera_ready():
            self._pause_camera()
        silent_s = (self.get_clock().now() - self._last_state).nanoseconds * 1e-9
        if silent_s > self._state_timeout_s:
            self.get_logger().warn(
                f'No walker state for {silent_s:.0f} s; is lidar_person_tracker running?',
                throttle_duration_sec=5.0)

    def _camera_ready(self):
        return self._camera_received is not None and self._camera_usable \
            and time.monotonic() - self._camera_received <= self._camera_timeout_s

    def _pause_camera(self):
        if not self._paused:
            self._session.forget_walk()
            self._paused = True
            self._cues.publish(String(data='Pausing, please wait'))
            self.get_logger().warn('Camera unavailable; current walk dropped, session paused')

    def _on_camera(self, state):
        stamp = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        if not math.isfinite(stamp):
            return
        self._camera_received = time.monotonic()
        age_s = self.get_clock().now().nanoseconds * 1e-9 - stamp
        self._camera_usable = state.legs_visible and abs(age_s) <= self._camera_timeout_s
        if abs(age_s) > self._camera_timeout_s:
            return  # do not let a previous bag epoch pollute the current history
        self._camera.add_frame(CameraFrame(
            stamp, state.run_id, state.legs_visible, state.model, state.algorithm, state.steps))

    def _on_step(self, event):
        stamp = event.header.stamp.sec + event.header.stamp.nanosec * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if math.isfinite(stamp) and stamp <= now_s + self._camera_timeout_s:
            self._camera.add_step(CameraStep(stamp, event.run_id, event.event_id))

    def _finish_pending(self):
        while self._pending and time.monotonic() >= self._pending[0][2]:
            walk, header, _ = self._pending.pop(0)
            self._publish_walk(walk, header)


def _raise_interrupt(*_):
    # Only the first signal may interrupt: the next must not cancel the
    # messages that the first one leads to.
    for number in STOP_SIGNALS:
        signal.signal(number, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # The node handles the signals itself, so that ROS still runs when it
    # says that the session ends and sends the walks still pending.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in STOP_SIGNALS:
        signal.signal(number, _raise_interrupt)
    node = SessionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # stopped with Ctrl+C, or by the launch file
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
