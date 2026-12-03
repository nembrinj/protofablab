# Native ROS camera update

The robot was measured at about 14.96 FPS. A standalone `ros2 topic hz /image_raw/compressed` on the WSL laptop received 15.1–15.6 FPS with the dashboard stopped. This establishes that native ROS can support the target in that configuration, not that the network is always stable under simultaneous SLAM/navigation load.

Changes:
- Keep ROS 2 Jazzy, DDS, `/image_raw/compressed`, 640x480, 15 FPS source, no SSH video transport.
- Use ROS `qos_profile_sensor_data` (BEST_EFFORT, depth 5) for the camera subscription.
- Keep only the latest pending frame in the worker. Process immediately when available, without a second FPS limiter.
- Use a dedicated SingleThreadedExecutor for camera reception and keep the robot's existing MultiThreadedExecutor. Both are in the same application process, so Python CPU/GIL contention can still occur.
- Reject pending frames delayed more than 0.5 s in the worker, and stamped images older than 1.5 s or more than 0.25 s in the future. Detections are timed from capture when a valid nonzero stamp exists, otherwise from reception (legacy fallback). Keep clocks synchronized. The `stale` count tracks rejections; `skipped` tracks replacements of pending frames. Neither is a measure of network packet loss.
- Keep ball, ArUco, calibration, exercise recording, browser preview and all navigation functions. No changes to motor control, mission geometry, safety limits or ROS service on the robot.

## Installation / test
Stop robot movement and use STOP ALL, then Ctrl+C on the dashboard. Back up the existing project. Extract this full archive over the current web folder, retaining local calibration, settings, maps and logs. Do not run another dashboard. If the robot bringup is already working with synchronized clocks, leave it running.

```bash
cd ~/ballmate_ws/web
bash start.sh
```

Refresh the page using Ctrl+F5. Start with the robot stationary and SLAM off. Compare received and processed FPS and capture age in Camera & Vision for 20–30 s. The initial target is 12–15 FPS. Then start mapping and repeat the measurement. Test movement only after stationary tests succeed, with supervision and STOP accessible. If the frame age becomes too high, the camera must not be used for navigation. If standalone ROS is fast but the dashboard remains slow, the next controlled test is to isolate the camera into a separate process or compare `ros2 topic hz` with and without SLAM. No such hardware test has been performed in this environment.

Automated tests: 61 Python tests (ROS mocked for camera tests), JS dashboard regression checks, Python/JS/Bash syntax checks. This is not a real ROS integration or robot test.
