# BallMate — full virtual cycle

This is a supervised physical robot test with **virtual gates**. No servo command is sent and no ball is physically captured. Use a floor mark instead of the user, no person in the motion area, and keep STOP accessible. The camera must be connected and calibrated at 40 cm before ball search. The existing robot camera service and ROS installation are not included or modified.

## Start (same as before)

If clocks are suspect, stop Bringup and laptop SLAM first, then on laptop run `python3 sync_robot_time.py 192.168.1.104` and enter the robot password. No internet needed. Do not adjust a running ROS clock.

On robot SSH: `ros2 launch turtlebot3_bringup robot.launch.py` (with the existing Jazzy setup, Domain 104 and burger model). On laptop WSL: `cd ~/ballmate_ws/web && bash start.sh`. Standard DDS is used; no forced UDP-only transport. Open localhost:8000, Ctrl+F5.

## One button at a time

1. Start Mission & Mapping: mark user 30 cm behind robot center; wait for live map and stationary stable TF.
2. Auto Explore: map the room; stop robot when enough floor is mapped. Keep Mapping on. At the exploration radius it should return inward.
3. Select Goal Site: check map preview and target. It also checks the virtual departure segment.
4. Drive to Goal: mark reached center and heading with tape. Observe whether the robot faces the user.
5. Deploy Goal: virtual open/unlock, reverse 45 cm away from front-mounted virtual gate (configuration assumption), store dock pose, entry pose and path samples in map and odom. If interrupted, retry the same virtual departure only after checking clearance.
6. Observe User: move sideways and face the user mark.
7. Start Exercise Recording: existing two-color sock patch monitor writes CSV; use props, not a person in the robot test area. The existing User & Exercises tab can download the CSV after recording stops.
8. Finish Exercise / Find Ball: saves recording, rotates slowly, checks distinct fresh camera frames while stationary, estimates ball coordinates. Up to three viewpoints in known space; no contact with ball. If camera or map is unreliable, stop.
9. Return to Goal: go to stored entry, align, then slowly move forward along the recorded straight departure segment. Compare physical tape marks. Virtual lock/fold; no real gate verification.
10. Collect Ball (virtual): navigate to a 55 cm stand-off near the ball estimate, re-detect, approach a verified stand-off, then simulate capture. No physical contact or servo movement.
11. Return to User: approach 65 cm from assumed user position and face it. No exact return-to-start button.

After individual tests, use Auto Setup after mapping/exploration to place, deploy and observe automatically. Start Exercise Recording (optional); after the throw, Finish Exercise / Auto Retrieve finds ball, retrieves gate, re-detects and virtually collects ball, returns to user. A new round can start with Select Goal Site / Auto Setup after delivery, assuming the virtual ball has been removed. Low FPS makes automatic throw recognition unreliable; the button is the explicit trigger.

## Localization and connection

- Map frame is for planning. Each motion leg is controlled in odom; final orientation has hysteresis and a settling period. Moderate map correction pauses movement, re-expresses the target and verifies the route. Large corrections (over 35 cm or 25 degrees at the current robot position), repeated unstable corrections, stale maps/TF, invalid raw odom or unexpected publisher counts stop the mission. A serious localization fault requires a new mission; a raw odom fault requires diagnostics and restart of the dashboard after correction. No fabricated transforms, no smoothing of bad sensor data. Local estimated nominal tolerance 3 cm/3 degrees; final map error must be <=5 cm/5 degrees after at most two additional adjustments. Measure physical error separately.
- Browser heartbeat is independent of status polling. One missed HTTP call does not immediately cancel the run; five seconds without successful heartbeat stops autonomous motion. Manual timeout stays 0.8 s. Keep dashboard visible, particularly for long runs. No automatic motion restart after browser loss or STOP.
- If map jumps or raw odometry is suspicious, STOP Robot (keep Mapping running) and run `bash diagnose_localization.sh` on the laptop. Keep robot stationary for the 20-second read-only measurement. It writes `logs/localization_diagnostic.txt`. Compare raw odom displacement, map->odom displacement, timestamps, receive gaps and publisher GIDs. Multiple TF publishers are normal; duplicate publisher ownership of the same edge is suspicious. The script cannot establish who changed the robot firmware or configuration.
- Known-free path planning first checks a straight line; for normal transport it can use a bounded grid A* detour. It rejects unknown/occupied cells and the user exclusion zone. Reverse departure and final forward docking remain straight. The detached virtual gate is an obstacle for mission routes, except the checked axial docking corridor. It does not guarantee all dynamic/low obstacles are visible. Clearance is for the bare TurtleBot; measure the attached gate and adjust before real transport.

## Integration

Main additions: `mission.py` (state machine), `mission_map.py` (grid geometry and routes), `localization.py` (continuity checks), `goal_control.py` (virtual hardware adapter). `robot.py` uses the existing sole TwistStamped publisher; no extra velocity node. `app.py` and `static/` expose the endpoints and buttons. `camera.py` exposes focal length, frame sequence and video transport diagnostics; JPEG-only is now the default. Keep teammate's camera/servo code and adapt these small interfaces; merge with Git rather than overwriting their unreviewed version. When actual hardware is ready, replace GateControl methods with confirmed servo operations, calibrate camera-to-base transform and physical gate/footprint geometry, add ArUco precision docking. Do not enable real hardware on the basis of this simulation.

Offline verification: `python3 -m unittest discover -s tests -v` and `node tests/test_dashboard.js`. These test synthetic maps, correction checks, fake robot commands, full virtual kinematics, and JS heartbeat regression; they do not run ROS, RViz, physical TurtleBot or camera hardware.

Shutdown: STOP Robot, optionally Save Map, STOP ALL, Ctrl+C laptop dashboard, Ctrl+C robot Bringup, `sudo shutdown -h now` on robot, then turn off power after Linux halts. A Raspberry Pi without an RTC and unavailable NTP may lose time even after a clean shutdown.
