# Sensor status diagnostic update

Apply on top of Full Cycle + Sensor Pause Fix. Stop dashboard and mapping first. Keep Bringup running if clocks are synchronized. No changes to run_robot.sh, calibration or ROS transport.

Start first with `BALLMATE_CAMERA_DISABLED=1 bash start.sh` to compare the connection without the BallMate video subscriptions. Use a stationary robot, start mapping and inspect its status for 30–60 seconds. Do not move if map or sensor data are stale. Next, stop dashboard/SLAM and repeat with `bash start.sh` to restore camera. Camera is required for ball/recording tests.

`/api/status` returns a consistent sensor readiness snapshot, including last_sensor_issue, map_age_s, map_received, and map_rejected. The old sensor safety and pause limits are unchanged. No hardware verification in this environment.
