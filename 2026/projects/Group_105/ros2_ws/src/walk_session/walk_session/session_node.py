"""
ROS 2 node: the walker's state in, walk summaries and spoken cues out.

Also shows a panel of the session in RViz (see view.py).
"""

from dataclasses import fields
import math
import time

from gait_interfaces.msg import GaitState, PersonState, StepEvent, WalkSummary
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rviz_2d_overlay_msgs.msg import OverlayText
from std_msgs.msg import ColorRGBA, String
from walk_session import view
from walk_session.camera import CameraFrame, CameraHistory, CameraStep
from walk_session.dashboard_control import CONTROL_PORT, DashboardControl
from walk_session.session import Seen, SessionConfig, WalkSession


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
            max_context_gap_s=config.lost_s,
            min_coverage=self.declare_parameter('camera_min_coverage', 0.9).value)
        self._last_person_stamp = None
        self._camera_received = None
        self._camera_usable = False
        # For the live dashboard row: camera steps since Start measurement and
        # the camera's own rolling cadence, also when no LiDAR walk is open.
        self._camera_ids = set()
        self._camera_cadence = math.nan
        self._paused = False
        self._pending = []
        self._session_id = None
        self._last_state = self.get_clock().now()
        self._dashboard = None

        self._summaries = self.create_publisher(WalkSummary, '/session/walk_summary', 10)
        self._cues = self.create_publisher(String, '/session/cue', 10)
        self._panel = self.create_publisher(OverlayText, '~/panel', 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        if self._camera_enabled:
            self.create_subscription(GaitState, '/gait/state', self._on_camera, 10)
            self.create_subscription(StepEvent, '/gait/steps', self._on_step, 100)
            self.create_timer(0.1, self._finish_pending)
        self.create_timer(1.0, self._check_states)
        if self.declare_parameter('dashboard_start', False).value:
            self._live = self.create_publisher(WalkSummary, '/session/live_walk', 10)
            start = self.create_guard_condition(self._start_session)
            self._dashboard = DashboardControl(start.trigger)
            self.create_timer(1.0, self._publish_live)
            self.get_logger().info(f'Waiting for Start measurement in Grafana (port {CONTROL_PORT})')
        else:
            self._start_session()

    def _start_session(self):
        if self._session_id is not None:
            return
        # Use the processing computer's clock for the dashboard's session ID.
        self._session_id = time.strftime('%Y%m%d-%H%M%S')
        self.get_logger().info(f'Session {self._session_id} started, waiting for the walker')

    def _on_state(self, state):
        self._last_state = self.get_clock().now()
        if self._session_id is None:
            return
        stamp_s = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        if self._last_person_stamp is not None and stamp_s < self._last_person_stamp:
            self.get_logger().error('Walk in progress dropped: the time went back')
            self._session.forget_walk()
            self._camera.reset()
            self._pending.clear()
        self._last_person_stamp = stamp_s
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

    def _measure_walk(self, walk):
        summary = WalkSummary()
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
        camera = self._camera.summarize(
            walk.start_time_s, walk.end_time_s, walk.moving_s, walk.count_from_s)
        summary.camera_valid = camera.valid and walk.measured
        summary.camera_steps = camera.steps
        summary.camera_cadence_spm = camera.cadence_spm if summary.camera_valid else math.nan
        summary.camera_coverage = camera.coverage
        summary.camera_model = camera.model
        summary.camera_algorithm = camera.algorithm
        return summary

    def _publish_live(self):
        walk = self._session.current_walk
        age_s = (self.get_clock().now() - self._last_state).nanoseconds * 1e-9
        if walk is not None and age_s <= self._state_timeout_s:
            summary = self._measure_walk(walk)
        else:
            summary = WalkSummary(session_id=self._session_id or '', cadence_spm=math.nan,
                                  speed_mps=math.nan, camera_cadence_spm=math.nan)
        if self._camera_enabled and self._session_id is not None:
            # The live row shows what the camera counts, with or without a LiDAR walk.
            summary.camera_steps = len(self._camera_ids)
            summary.camera_cadence_spm = self._camera_cadence if self._camera_ready() \
                else math.nan
        self._live.publish(summary)

    def _publish_walk(self, walk, header):
        summary = self._measure_walk(walk)
        summary.header = header
        self._summaries.publish(summary)
        self.get_logger().info(
            f'Walk {walk.number} ended: {"measured" if walk.measured else "not measured"}, '
            f'{walk.duration_s:.1f} s, {walk.steps} steps, {walk.cadence_spm:.0f} steps/min, '
            f'{walk.speed_mps:.2f} m/s, {walk.stops} stops')

    def destroy_node(self):
        if self._dashboard is not None:
            self._dashboard.close()
        if self.context.ok():
            for walk, header, _ in self._pending:
                self._publish_walk(walk, header)
        elif self._pending:
            self.get_logger().warn('ROS stopped before pending camera summaries could be sent')
        self._pending.clear()
        if self._session.walk_in_progress:
            self.get_logger().warn(
                f'Walk {self._session.walk_in_progress} had not ended; it is not sent')
        super().destroy_node()

    def _check_states(self):
        if self._session_id is not None and self._require_camera and not self._camera_ready():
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
        self._camera_cadence = state.cadence_spm if abs(age_s) <= self._camera_timeout_s \
            else math.nan
        if self._session_id is None or abs(age_s) > self._camera_timeout_s:
            return  # do not let a previous bag epoch pollute the current history
        self._camera.add_frame(CameraFrame(
            stamp, state.run_id, state.legs_visible, state.model, state.algorithm, state.steps))

    def _on_step(self, event):
        if self._session_id is None:
            return
        stamp = event.header.stamp.sec + event.header.stamp.nanosec * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if math.isfinite(stamp) and stamp <= now_s + self._camera_timeout_s:
            self._camera.add_step(CameraStep(stamp, event.run_id, event.event_id))
            self._camera_ids.add((event.run_id, event.event_id))

    def _finish_pending(self):
        while self._pending and time.monotonic() >= self._pending[0][2]:
            walk, header, _ = self._pending.pop(0)
            self._publish_walk(walk, header)


def main(args=None):
    rclpy.init(args=args)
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
