# BallMate

University TurtleBot3 Burger project, ROS 2 Jazzy. The dashboard runs in Ubuntu 24.04 (WSL) and the robot-side code runs on the Raspberry Pi via the existing SSH session. No previous team code is used.

## Start

1. Stop the previous BallMate with Ctrl+C. Stop other teleoperation, Nav2, or other velocity publishers. Do not run two copies of BallMate.
2. Extract the archive to `~/ballmate_ws/BallMate`. Keep a backup of the previous directory if needed. The archive has one top-level `BallMate` directory. Do not extract it inside another BallMate directory.
3. Open Ubuntu 24.04 and run:

```bash
cd ~/ballmate_ws/BallMate
bash start.sh
```

4. Enter the robot IP (default `10.35.189.176`) and SSH password when prompted. Verify the SSH host key if required. The password is not stored. Open `http://localhost:8000`.

If `python3-venv` is missing, install it with `sudo apt install python3-venv`. The launcher uses a local Python virtual environment and the existing Paramiko dependency. On the robot, `rclpy`, `tf2_ros`, `sensor_msgs`, `nav_msgs`, and `geometry_msgs` must already be available in the ROS Jazzy environment. No software or firmware is installed on the robot automatically.

## Dashboard

- **Connection**: the existing SSH, bringup, clock, LiDAR, odometry and log diagnostics, plus the HS-81 initial angle control.
- **Steps**: Explore & find space and Deploy & calibrate gates, with editable motion settings and Stop buttons.
- **Full mission**: integrated one-exercise workflow with automatic stage transitions (supervised prototype); see the final section.

## HS-81 initialization

Before starting BallMate, leave the gates and linkage detached and the robot stationary. Startup initialization is automatic; to recover or adjust manually, in **Connection → HS-81 initialization**, enter the desired initial command angle (default +22°, selectable −25° to +25° in 0.5° increments), confirm the clear setup, then select **Set initial angle**. The existing short-lived GPIO worker commands the angle, waits 1 second, and detaches PWM. The servo has no reported physical angle; verify the actual position before fitting gates. Never force the linkage or put hands in the mechanism during powered motion. PWM detachment is not a power cut. Fit gates only after the command is complete and power is made safe; if the shaft moves while fitting, verify and repeat the setup with the linkage detached. The user can adjust the angle and repeat without restarting BallMate. No wheel or camera commands are issued during initialization.

The selected value is saved in `config.toml` as `servo_closed`. Deployment uses the last successfully commanded initial angle in the current connection, not merely an edited or saved number. The absolute opening target defaults to `servo_open = -40.0`, within the existing command limits. Verify the target with the linkage detached before fitting gates; this is not a measured mechanical endpoint. Deployment rejects out-of-range targets before moving and is disabled if the two angles are equal. After gate motion starts, or after a disconnect, manual initialization is required before another placement. A stop before gate motion retains the initial command. At program startup only, the saved angle is commanded automatically after readiness and stationary checks; no automatic rearming on reconnect. Initializing clears the previous live map/calibration display to avoid using a map from before manual repositioning. Saved calibration files on disk are not deleted. Standalone exploration does not require servo initialization.

## Exploration

Before any floor test, verify that the physical power-off control is accessible, that the closed gates are firmly mounted, and that the robot is alone in the test area with a supervisor. Verify velocity and stopping behavior with the wheels clear of the floor first; this is a short motion/stop check, not a valid mapping trial. Do not catch or restrain a moving robot by hand.

On the Steps tab (for initial tests use an inanimate stand-in, not a person):

- Put the stationary user position or test stand-in directly behind the robot. Measure the distance from the center of the robot's turning axis to the user's fixed ground position. Enter **User distance behind robot**.
- Measure the front and rear extents and maximum half-width from the turning axis, with the gates closed. The initial estimates are 0.20 m front, 0.10 m rear and 0.09 m half-width, using the reported 0.30 m total closed-gate length and the standard Burger 0.178 m width rounded up. The front/rear split is an estimate. Verify actual measurements. The open gate geometry is not used. The initial user distance is 0.25 m.
- **Exploration radius** defaults to 1.7 m. The virtual wall limits the full swept footprint relative to the saved user position.
- **Exploration travel** defaults to 0.35 m total search travel; a shorter valid movement is allowed when the boundary or obstacles restrict it. **Forward speed** defaults to 0.12 m/s, **Turning speed** to 0.30 rad/s, and **Obstacle clearance** to 0.04 m (experimental, previously 0.12 m). These are proposed initial test settings, not validated braking distances.
- A close start requires at least rear extent + the initial physical gap (0.05 m by default) from the center to the saved user point, and is also subject to the measured geometry and LiDAR checks. During straight forward departure the extra rear padding is omitted and the side clearance is capped by the smaller of the global clearance and 0.05 m (departure_side_clearance; currently 0.04 m). The physical footprint, full front clearance and reduced side envelope must still be clear. Straight departure uses exact cell-square intersection rather than extra rounding/heading inflation; contact with the physical footprint still blocks. A continuous swept rectangle checks the full straight segment. Rear hits remain on the map. No reversing or turning is allowed during this exception. The additional 0.30 m person buffer is required for ordinary arcs and the full swept circle of the final turn; the combined person clearance has a separate 0.42 m minimum, preserving the previous combined separation. If necessary the straight departure can exceed the requested search travel, but never the radius with its 0.05 m boundary allowance. These geometric checks are not person detection and cannot establish safety near an actual person.
- Confirm the measured geometry and clear starting envelope. Only the physical starting footprint (intersecting grid cells) is seeded from that manual confirmation, not the full clearance region. A LiDAR hit is never overwritten by the seed. Select Start exploration only after the connection and sensors are ready.
- Settings entered in the dashboard are saved in `config.toml` when Start is accepted locally.

The user's fixed position is estimated from the initial odometry pose and the entered distance; no person detection or tracking is performed. The user must stay at the saved location. The robot accumulates an in-memory 2D occupancy grid from valid LaserScan returns transformed at the scan timestamp into the odometry frame. Invalid/no-return beams are not treated as free. It explores using forward arcs, selects the highest-clearance position among a bounded search of reachable trajectories, drives toward it, and turns counterclockwise to face the user. It prefers left arcs when otherwise equivalent, does not reverse during exploration, and does not perform a right in-place turn. No servo or gate command is sent. The gates must already be closed.

This is short-range odometry-based mapping, not Cartographer/SLAM or a globally optimal planner. Odometry drift, LiDAR blind spots, moving people, glass, low or overhanging objects, self-returns from gates, and unverified physical braking can affect the result. If the map or geometry does not permit a known-free route, the operation stops rather than assuming unknown space is clear. Each accepted Start creates a new map and captures a new odometry reference and user position; the ROS odometry publisher is not reset. Only newer, post-start scan/odometry samples may update the map, and each scan is integrated at most once, with TF at its own timestamp. Duplicate or out-of-order samples do not refresh motion freshness. Coordinate-frame changes or large backwards timestamp jumps stop motion. Stop/failure discards the partial planning map and route, retaining only an immutable diagnostic snapshot. A successful map is kept in memory until the next run or disconnect. A previous velocity guard must exit before another run may start.

## Local map and robustness

The Steps panel shows the existing local occupancy grid around the working area. No additional ROS map server, Cartographer, Nav2 or dependency is launched. The robot sends a compact snapshot every `map_report_interval` seconds (default 5) and on a terminal state. This is only visualization; the control loop, LiDAR and map updates continue independently. White is observed free, gray is unknown, red is occupied, dark red/amber mark occupied/unknown cells in the most recently rejected motion where those cells were identified. Blue is the robot, gold is the estimated user point, green is the goal. The snapshot is explicitly marked historical on a terminal state or disconnection. It is not a live collision monitor. Every new Start clears the previous snapshot and planning state; reports from old mission IDs are rejected.

Scan quality checks require a minimum valid-ray fraction, count and angular coverage (not a fixed 360 rays). Forward and rotation coverage are checked separately; invalid returns are not treated as free. A hit is occupied immediately; three consecutive valid free observations are needed to clear it. TF lookup remains non-blocking and uses the scan header timestamp; individual-ray motion compensation is not implemented because the installed driver's timestamp convention has not been verified on hardware. Planning is bounded by a time budget and may stop if no route is found in that budget. Actual arc curvature is limited by the configured maximum angular velocity.

Initial SSH monitor startup has a separate 35 s timeout. Heartbeats run every 0.25 s, sensor status reports every 0.5 s. The motion link permission is limited to 0.9 s and local velocity commands to 0.35 s. The ordinary diagnostic timeout remains 10 s. The clock correction shares the monitor/guard file lock and refuses to step the clock if the known TurtleBot3/LDS drivers are running. LDS-02 is explicitly configured based on the existing robot log, allowing non-interactive bash. The existing SSH approach, model, domain, and ROS topics are unchanged. Timing values are initial engineering estimates, not hardware-verified guarantees; the map publication interval is independent of stopping.

Stop requests have unique IDs and stale reports cannot acknowledge them. A new run cannot start while the previous guard is still shutting down. A guard crash is handled by the surviving monitor sending zero commands; if both processes or the driver fail, software alone cannot guarantee stopping.

## Stopping and limitations

The existing diagnostics connection uses the same SSH settings. While motion is active, a separate robot-local velocity publisher receives short-lived commands through a local pipe. If the planner stops sending commands or its pipe closes, the publisher repeatedly sends zero. Motion also requires fresh LiDAR/odometry, transformed scans, a current bidirectional SSH permission and no competing velocity publisher. No operation is automatically restarted after reconnecting. The dashboard Stop button cancels the operation; Ctrl+C closes the session. These are software safeguards, not a certified emergency stop. A failure of both local processes, the ROS driver, firmware, motors, or power system can defeat software stopping; keep physical power-off access and validate the actual stopping distance on the installed robot before use. In particular, do not assume all TurtleBot3 Jazzy firmware versions stop when the last velocity publisher disappears.

## Tests

```bash
python3 -m unittest -v
```

The local suite includes connection tests, local geometry, simulated odometry, API controls, guard behavior using a fake ROS publisher, close rear obstacles, degraded scans, clearing confirmation, trajectory limits, stale stop acknowledgments and snapshot session isolation. It does not test real ROS DDS delivery, TF availability on the physical robot, actual LiDAR returns, braking, or gate stability. Verify those on the robot before relying on autonomous motion.

## References

- TurtleBot3 bringup and TwistStamped: https://emanual.robotis.com/docs/en/platform/turtlebot3/bringup/
- TurtleBot3 specifications: https://emanual.robotis.com/docs/en/platform/turtlebot3/features/
- Nav2 Collision Monitor (safety-zone principle, not used as a dependency): https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/
- ROS 2 LaserScan: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/LaserScan.html
- Reported Jazzy command-timeout issue: https://github.com/ROBOTIS-GIT/turtlebot3/issues/1154

- ROS REP-105: https://www.ros.org/reps/rep-0105.html
- Cartographer ROS map publishing: https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html

### Velocity conflicts, directional departure and sensor recovery

- Before starting movement, the controller waits for the `/cmd_vel` graph to
  have no publishers, then creates a uniquely named guard for the current run.
  It waits for exclusive discovery of that guard. The startup timeout still
  applies. A foreign publisher is never ignored or killed automatically.
  The status detail includes the discovered publisher names. If ownership
  changes during movement, the mission stops rather than resuming on its own.
- Straight departure from the saved user position uses a directional footprint:
  full front clearance, 0.05 m extra side clearance (configurable), and the physical rear extent. Exact rectangle/cell intersection is used for departure and ordinary arcs. Forward arcs keep the front margin and use a 0.05 m side/rear margin, plus the bounded sweep between samples. The physical footprint includes touching cells; cells touching only the outer boundary of the added clearance do not consume the clearance. A rear hit outside this envelope is not a departure blocker but
  remains occupied on the map. Rotation retains the full configured clearance, using an exact cell-square versus swept-disc check.
- At startup, the robot waits stationary within the existing 25 s startup timeout for an incomplete or blocked initial map to become clear. The status shows occupied/unknown cell counts and the closest blocking cell relative to the robot (positive forward and positive left). If it remains blocked, the mission ends without motion.
- A bounded buffer of fresh scans allows exact-time TF lookup for an earlier
  scan when the newest scan has no transform yet. Old/duplicate scans are not
  integrated. A temporary sensor outage pauses motion with zero commands for up
  to `sensor_recovery_timeout` (15 seconds), preserving the current map and
  route. A new transformed scan, valid sensor coverage and the existing path
  checks are required to resume. A manual Stop, SSH permission loss, ownership
  conflict or odometry discontinuity still ends the mission. The overall mission
  deadline continues to apply. A new Start creates a new map as before.
- The ROS CLI may hang in WSL or return a stale graph. With the robot stationary
  and BallMate connected, run this read-only diagnostic on the Raspberry Pi:

  ```bash
  ssh ubuntu@10.35.189.176
  source /opt/ros/jazzy/setup.bash
  if [ -f ~/turtlebot3_ws/install/setup.bash ]; then source ~/turtlebot3_ws/install/setup.bash; fi
  export ROS_DOMAIN_ID=104
  timeout -k 2s 12s ros2 topic info /cmd_vel --verbose --no-daemon --spin-time 3
  ```

  Use the configured robot address if it changes. A timeout is not evidence that
  there are no publishers. Do not kill unknown nodes or publish test velocities
  to resolve a discovery issue.

The local unit tests use simulated sensors/ROS objects, not physical hardware.
Measure the actual closed-gate footprint and test with an inert obstacle in place
of the user; physical braking, blind zones and actual DDS discovery remain to be
validated on the robot. The software is not a certified safety controller.

### Compact navigation

The total closed-gate length defaults to 0.30 m. Verify actual front/rear extents from the turning axis and width including wheels. Ordinary forward arcs use a 0.05 m lateral/rear margin (`arc_side_clearance`) and the configured 0.04 m front margin (previously 0.12 m); the effective arc side/rear margin is capped by this global value. Final rotation uses the configured 0.04 m obstacle margin and the original combined person exclusion. Shorter segments and lower speeds are considered when the full-speed stopping corridor is unavailable. The planner also checks the minimum-speed corridor before selecting a short segment. Unknown space and physical obstacles still block motion. Actual braking and safe separation have not been verified on hardware.

### Slower turns
The default angular speed is now 0.30 rad/s. Tight forward arcs reduce linear speed to preserve the planned curvature, while straight motion retains the configured speed. No gate deployment, camera, or servo logic is enabled in this archive.

## Deploy & calibrate gates

The deployment block can also run without exploration when the servo has been initialized, the robot is ready and previous processes have stopped. If a completed exploration and pose are still valid, the existing map and saved user separation are used. Otherwise, standalone testing builds a new local map anchored at the current robot pose, without inventing a user position. Standalone tests require an empty test area with no people and manual placement. All LiDAR corridor, servo envelope and motion checks remain enabled. It does not automatically start a full mission. Confirm actual closed gates, a clear opening and reverse corridor, and physical power-off access. Test with nobody in the movement area.

### Before the first deployment

On the Pi, the old `ballmate-camera.service` must be inactive because this project owns a short-lived `usb_cam` process only during deployment. Stop the previous service if necessary (does not disable it on future boot):

```bash
ssh ubuntu@10.35.189.176
sudo systemctl stop ballmate-camera.service
systemctl is-active ballmate-camera.service
pgrep -af '[b]allmate_servo_controller.py'
```

If the old standalone servo node is still active, stop that existing node using its own terminal or service. The new step refuses to start if a second servo controller or camera publisher is detected. It does not kill unknown processes, automatically install software, alter system services, or modify the old GPIO script. Required on the Pi: existing ROS Jazzy `usb_cam` and `compressed_image_transport`, Python `cv2`, `numpy`, `gpiozero`, `lgpio`, and `/dev/video0`. If a dependency is missing, the step rejects deployment before moving. Existing `requirements.txt` on WSL is unchanged.

### Operation

1. Push the **attached, closed** gates forward slowly by 0.05 m at up to 0.03 m/s. Verify forward swept space and the opening envelope from a fresh transformed LiDAR map. Measure travel using odometry.
2. Stop wheels. Ramp HS-81 in the reversed direction, from the initialized absolute angle to the configured target (default −40°) (verify actual closed angle with the linkage detached before testing; 0.8° per 80 ms), hold briefly, then detach PWM and release GPIO18. The old controller's physical PWM limits are used, but the operation is a new short-lived GPIO worker. No second motor/hook operation is implemented. PWM detachment is NOT an electrical power cut and servo angle is commanded, not measured. The initialized position must be physically confirmed. Changing endpoint order does not measure the physical closed position; an incorrect initial angle can cause a jump.
3. Estimate the deployed gate pose, 0.30 m wide × 0.10 m deep, from the measured robot pose and closed-front extent. Gate front and bare robot front (initial estimate 0.10 m from the turning axis) must be measured. The violet map outline is an estimate, not a LiDAR recognition; observed obstacles are not erased.
4. Start the existing ROS camera driver with `/dev/video0`, `mjpeg2rgb`, 640 × 480, 15 FPS. Subscribe to `/image_raw/compressed` using Best Effort and depth 1 in a separate process. CameraInfo is recorded if received. The local detector operates on the latest frame at up to 5 FPS. Preview uses a separate SFTP channel carrying the latest ROS JPEG to the existing localhost dashboard (no alternative camera capture, no video bytes on the control message channel). Display rate depends on Wi-Fi/CPU.
   If the first camera startup fails or produces no fresh frame for 10 s, retry once
   while stopped, after the old worker and its ROS publishers have exited; the total
   30 s startup timeout remains. If the second worker stays alive but still reports
   header-age rejection after 7 s, and at least 8 s remain, make one final launch
   at 10 FPS (only for this deployment). Do not accept stale frames; the header
   limit remains 1 s. During a straight gate movement, a drift violation
   within the first 2 cm permits one stationary recheck for at most 2 s, without
   resetting the original path. Persistent drift stops and reports measured travel,
   lateral offset and yaw. Check both wheels before further tests.
5. Back straight away by 0.40 m at up to 0.06 m/s, with a confirmed rear LiDAR corridor and fresh camera frames. Only the deployment guard permits reverse, with zero yaw rate. Keep the real gate and all other obstacles on the map. Stop temporarily on stale sensor/TF/camera data and wait up to the existing recovery limit. Stop completely on unsafe geometry, a publisher conflict, loss of motion permission, or an interrupted servo action (actual angle unknown). Never resume automatically after a lost SSH session.
6. When stationary, select a consistent saturated red/orange circular candidate centered in the top 55% of the image across 15 consistent detections in a rolling window of 30 distinct fresh frames. Record center, radius, diameter, contour area, pixel count, circularity, ellipse axes/angle if available, HSV 5th/50th/95th percentiles (hue wraps at 180; a low hue larger than the high hue means the interval crosses zero), odometry reference pose, actual travel, gate pose and the same reference JPEG. Ambiguous/no stable candidate fails instead of memorizing a guessed funnel. The green overlay shows the detected candidate, not a docking controller.
7. Stop the camera and retain the calibration. Saved on the Pi: `~/.cache/ballmate/deployment/<id>/calibration.json` and `reference.jpg`. These are local-session odometry coordinates, not valid global positions after an odometry reset. The old image target (176, 269, radius 90) is stored for comparison only. Camera-to-adapter physical extrinsics are not calibrated; the placement routine itself does not perform pixel-centering, docking or hook control.

All new parameters are in `[deployment]` in `config.toml`. The four main motion settings are editable in the dashboard. The camera uses a fixed known device/topic from the supplied configuration. If gates remain attached after servo opening, do not reverse: the present step assumes successful mechanical release (no sensor confirms it). Stop and inspect the hardware before another attempt. A new exploration requires closed gates and a new map. The second motor remains unused. The full-mission tab is unchanged.

### Testing

Run `python3 -m unittest discover -v` on a development computer. The original connection/exploration tests and new deployment simulations run without hardware; the synthetic image test uses OpenCV if installed. A simulated completion is not a physical verification of braking, opening, servo detachment, camera bandwidth, lighting or calibration accuracy. Use a clear test area, no person in the robot's path, and accessible power-off. The old known limitations of `/cmd_vel` and LDS-02 still apply.

Camera rebuild: ROS reception runs in a dedicated executor thread and replaces a single pending frame. JPEG decoding, funnel detection, diagnostics and atomic disk writes run separately at up to 5 Hz, including rejected frames. The original ROS JPEG and matching detection metadata are kept together; no re-encoding is introduced. HSV statistics use a bounding-box mask and integer histograms instead of full-image floating-point percentiles. The ROS header-age limit is restored to 1 s (`camera_header_max_age`); the independent local receipt timeout remains 1 s and camera startup timeout remains 30 s. The header age is checked at reception plus elapsed local monotonic time, before and after processing. Status reports callback header age, replaced frames and rejection counts. Calibration continues to wait for the bounded pipeline to drain after stopping. The ROS header age is not a measured end-to-end video latency. A driver or upstream delay may persist; the new worker does not hide it. LiDAR, odometry and motion safety timeouts are unchanged.

## Green ball profiles and observation

This release starts from the physically confirmed camera-rebuilt version. The
funnel detector and the ROS camera receive/processing pipeline retain their
previous behavior; a separate green-ball detection mode is selected only by
ball calibration, observation and search. MediaPipe is not used; docking, collection and full mission are documented below.

1. In **Connection**, place one green ball in front of the stationary robot,
   horizontally centered in the camera image. Measure from the lens to the ball
   center (default 0.40 m). Choose Profile 1, 2 or 3 and calibrate. The camera
   accepts 15 stable frames and shuts down; the PC stores the selected profile
   in `ball_profiles.json`. Preserve this data file when replacing the project
   in a later release. A failed calibration does not overwrite a saved profile.
2. Use the existing servo initialization, exploration and gate deployment steps.
   The successful deployment retains the estimated gate pose and the saved user
   point, if exploration was completed in the same ROS session.
3. In **Steps**, select **Observe user & ball**, choose the calibrated profile,
   confirm the detached gates and clear test area, and start. The robot chooses
   a checked side position near the requested user distance (default 0.50 m),
   using the bare robot footprint and existing safety distances. It can select
   a farther candidate. It turns left in place, drives forward, turns left to
   face the saved point, stops, starts the ROS camera and waits for a stable
   ball before requesting sound 1 from the TurtleBot3 `/sound` service. It watches the green ball for the
   configured duration (default 60 s). No person or leg tracking is performed.
4. For an independent test, select **Standalone test**, use a stationary dummy
   user directly in front of the robot, and measure from the robot's turning
   axis to that point (default 0.85 m). A new map is built; a gate pose is retained
   only if a prior deployment in the same session is still valid at the current
   pose. Do not test motion with a person in the movement area.

The ball's image coordinates and calibrated HSV/size are measurements, not a
calibrated world position. A disappearance is only a candidate shot: at least
a stationary-ball confirmation must precede the cue, then at least eight consecutive distinct
missing detections and 2.5 seconds without seeing the ball. Any valid detection
resets the missing count. Profile-based tracking accepts green pixels down to
HSV V=25 in the normal pass. If no valid contour exists, a second pass uses
H margin 16, S/V margin 80, V floor 22 and stricter circularity/fill/aspect
checks. The normal profile pass also rejects elongated contours (aspect <0.70).
Calibration and ambiguity rejection are unchanged. A video interruption resets tracking;
no motion or search is triggered. The initial green HSV band is an estimate
until it is checked with the real ball and lighting. The chosen viewing position
is not verified by a human-pose detector. The physical sound, camera field of
view, braking and positioning require real-robot tests.

See `CHANGELOG.md` for the complete release change summary. All runtime parameters
are in `config.toml`; measured ball profiles are data, not configuration.

### Search & locate ball (Step 4)

Keep `ball_profiles.json` when replacing the project. Calibrate once per lighting/ball setup. Observation now finishes on the existing possible-shot event (or observation timeout), plays sound 1 as its cue, and retains its map for the next explicitly started step. Wait until the previous operation and camera stop; select the same profile and start **Search ball**. Saved gates are checked first. Without a valid saved observation pose, use Standalone test with a measured stationary dummy user ahead of the robot, detached gates and a clear test area with no people. Confirm the setup and start search. The operator must be able to physically stop the robot.

The robot turns in 20-degree steps by default, waits for fresh stationary video and confirms 3 of 5 distinct frames. A potential detection extends a stationary scan to at most 15 distinct frames, with a rolling five-frame confirmation window. No direct approach to an unconfirmed object is performed. A full unsuccessful sweep leads to a safe unvisited viewpoint ranked by estimated new visibility. Search is bounded by radius and timeout. A found ball plays sound 1 and is saved in `~/.cache/ballmate/deployment/<operation-id>/ball_location.json` and `ball_reference.jpg`; exhausted search plays sound 3. Camera and motion stop; docking is a separate step described below; pickup is not implemented. Position is an estimate from apparent size and unmeasured camera extrinsics; do not use it as an exact docking/pickup target. The map's sampled directions do not guarantee actual camera coverage. Existing safety stops remain enabled.

### Observation final heading and settling

After the final turn towards the user the robot now enters **Settling observation pose** with zero velocity. It waits for stationary measured motion and stable odometry before storing its observation pose and starting the camera. The desired final stopping error is about 2 degrees, with the existing maximum settled heading error of 0.10 rad (~5.7 degrees). Small remaining left turns can be corrected (maximum two corrections); excessive overshoot stops the stage, without a full corrective circle. During settling, displacement over 0.04 m or rotation over 0.20 rad relative to the zero command is a fault. After settling, the original 0.04 m / 0.10 rad movement limits still apply; the error message now includes measured drift. The original velocity guard and camera settings are unchanged. Test with a dummy target, without people in the travel area. Preserve `ball_profiles.json` when updating.

### Stable start cue and tracking camera startup recovery

After the observation camera starts, **Waiting for stable ball** requires at
least five distinct frames spanning at least 0.8 s, at least 80% valid detections
(at least four), a valid latest detection, center displacement at most 8 px
and radius variation at most 20% relative to the latest detection. It rechecks
with a new frame before calling sound 1. If the ball moves or disappears before
the cue, it waits again; no cue if the readiness deadline (30 s) expires.
The 60 s exercise timer starts after the service acknowledges the cue.

For observation and search only, a missing initial camera frame for 10 s
(or an early camera exit) triggers at most one restart. The robot stays stopped;
the old process must exit and ROS image publishers must disappear before
removing old frame/status files and starting the camera again. The existing
30 s startup limit and frame age checks remain; the live video is not
restarted automatically during motion. Diagnostics include elapsed time and
worker counters. Deployment and ball calibration camera startup are unchanged.

## Return & dock gates (standalone or after search)

This is an experimental docking movement, not confirmation of mechanical engagement.
Before running `bash start.sh` from the BallMate directory, keep the robot stopped,
gates detached, linkage clear and physical power-off access available. There is no
servo confirmation prompt. The saved `deployment.servo_closed` angle (default +22°) is commanded
once automatically after live sensors and SSH are ready. No automatic servo movement
on reconnect; the manual Connection tab remains available. Wait for `Commanded 22°`
(or the configured angle), then fit the closed gates and check the actual mechanism.
Verify that the linkage can safely travel from -40° to -44° before testing (detached,
not against a hard stop). This is a new experimental command, not measured feedback.

1. In Steps, leave the deployment settings at 0.05 m / 0.03 m/s and 0.40 m / 0.06 m/s
   for the first test. Clear all people and obstacles from the travel area.
2. Scroll to **Return & dock gates**, leave **Standalone** selected, confirm the
   setup and press **Return & dock**. No ball or ball calibration is needed.
3. The existing deployment sequence opens gates and learns the funnel. The new test
   tries 12 directions at 0.25/0.20/0.15/0.10 m, returns to the saved reference, faces the saved heading,
   and estimates the direction from stable stationary funnel measurements. The docking panel shows progress.
4. Once the direction is confirmed, the camera is stopped. The robot advances using
   odometry and live LiDAR at up to 0.03 m/s; the final 0.08 m is at up to
   0.015 m/s. The first 0.04 m of this slow segment leaves the servo at -40°;
   in the last 0.04 m it opens progressively to -44° in 0.8° steps tied to measured
   travel, then detaches PWM. A 0.2° left aim bias is requested, clamped to the
   existing insertion corridor. Both return and insertion targets are translated
   0.060 m right in their local frame. In standalone tests the planned target
   extends 0.04 m beyond the measured placement pose along its saved heading
   (configurable from 0 to 0.04 m). Normal docking keeps zero extra forward travel.
   The extension is experimental, not a contact or force controller; all existing
   obstacle and progress checks remain active. Actual contact distance depends on geometry.
   Stop immediately on misalignment or mechanical resistance. It does not close gates.
5. `Complete` means the commanded motion and servo worker finished; verify that the
   adapter entered the groove. A blocked, unknown or mismatched route stops safely.
   No automatic physical contact retry or automatic closure has been implemented.
6. After Stop, wait for wheel/servo/camera cleanup. If the standalone test stopped
   before approach, a valid same-session reference can enable **Retry saved docking**.
   Confirm that the robot and gates have not been moved manually. The robot builds
   a fresh scan before planning; it does not deploy gates again. If no route is
   safe, it waits for new scans for the existing 15 s recovery window after the
   first full candidate pass, then stops only the step. After approach or an
   invalid reference, detach gates, use Connection → HS-81 initialization and
   fit them again before a new test. SSH and Bringup remain active.

For the later combined sequence, after deployment, observation and successful search
in the same connected session, deselect Standalone and press Return & dock. The saved
funnel reference and odometry frame, estimated gate pose, map and found ball position
are reused. Direct return or one intermediate waypoint is supported, not unrestricted
path planning. No blind route or motion after sensor/SSH loss. The camera uses the
shared adaptive funnel detector, not the ball detector. At least 7 of 9 distinct stable
frames and compatible hue are required. X offset from the saved off-center funnel
reference estimates yaw; Y is diagnostic and radius uses the broad identity check. The planned reference and insertion targets move 0.060 m
right; the expected camera pixel displacement is compensated using the measured
reference-to-placement distance and the existing approximate focal length. A small
0.2° left bias remains when the translated corridor allows it. Up to five bounded fine-aim turns are allowed, constrained by the saved
insertion corridor. Two independent stationary frame windows must confirm
the settled angle before insertion; exhausted correction budget is a stop, not a pass. After confirmation the camera is stopped before any approach
motion; no more frames or detections are required. Odometry limits travel to the planned insertion pose (including the bounded
profile-specific extension), and live LiDAR/map, drift, heartbeat and progress checks
remain active. A missing funnel before confirmation or conflicting direction still
stops the step; there is no automatic contact retry.
`~/.cache/ballmate/deployment/<id>/docking.json` contains the final pose, commanded
servo angle, direction confirmation, approach heading, placement_target, insertion_target,
insertion_extra, original strict-match diagnostic
and (for a normal run) the saved ball position. Keep the
PC `ball_profiles.json` when replacing the source files.

### Experimental independent retrieval test

The previous standalone docking version was reported by the operator to seat the gates perfectly. The ordinary standalone docking algorithm and parameters remain unchanged. This new test is separate from **Return & dock gates** and **Full mission**.

1. Start normally (`bash start.sh`), with gates detached for the automatic servo initialization. Fit closed gates only after initialization. Use an empty floor test area with no person or hands in the travel area and a physical stop available.
2. In **Ball search**, select an existing calibrated ball profile. The dimensions are fixed in `[retrieval]` in `config.toml`: `front_extent = 0.30`, `gate_half_width = 0.06` (from the gate center), `gate_inner_length = 0.10`. Collision checks use the greater of the existing robot half-width and gate half-width plus the absolute gate-center lateral offset (0.11 m by default). Verify that the actual partially open assembly fits these bounds, including protrusions and rear extent. No dimension fields are needed in the dashboard. Confirm the setup, then click **Deploy, search & dock**. Deployment uses the existing settings above.
3. The robot saves its original pose, performs the existing placement and 40 cm reverse/calibration (if the default deployment settings are used), then runs the existing ball search with the saved gates and a virtual map reference (not a person in this empty-floor test). It checks the stationary camera first if the gate is already in view. Actual rotations require fresh LiDAR coverage and a clear swept footprint; failures report occupied/unknown cells and coverage. It saves the ball position and returns directly to the saved funnel reference using the existing docking algorithm with a separate experimental retrieval profile: slow approach for the last 6 cm, and at most +5 cm beyond the saved placement pose (1 cm farther than ordinary standalone). The final 4 cm servo ramp remains unchanged. There is no contact or force measurement; stop if seating binds. No artificial side departure is performed. If the ball cannot be found, it stops instead of docking blindly.
4. Inspect attachment from outside the travel area; do not move robot or gates. Confirm secure attachment and the closed-travel/opening range, then click **Close gates, return to saved ball & collect**. The independent retrieval test now uses the same pickup sequence and calibration as Full mission: close to the saved initial angle, travel with the camera on, drive to a camera-centred viewing pose about 30 cm from the saved ball, confirm one stationary window of five frames (at least three consistent detections), freeze the estimated world position, switch the camera off, aim once using `gate_left + pickup_right_extra`, open to `travel_angle` (0° by default), and drive slowly and straight to the measured pickup target. The full conservative envelope, LiDAR, virtual boundary and odometry checks remain enabled. The manual inspection before closing and returning is unchanged. See the pickup tuning section below.
5. Check that the ball is actually inside the gates. Confirm the linkage and clear area, then click **Close gates & return to start**. With wheels stopped, the existing servo worker commands the saved partial-closure travel angle back to the initial configured closed angle. It then drives to the original robot position (a dummy delivery target, not a real user). The same conservative open footprint is retained for return. A completed servo command is not proof of capture, and the ball must be inspected manually at the end.

All parts remain independently available in Steps. The integrated retrieval test has two explicit inspection checkpoints. Stop cancels the active operation or pending confirmation without restarting SSH. Any frame reset, unrelated operation or changed pose invalidates the continuation. This independent test does not use an actual user. MediaPipe, automatic mechanical verification, torque feedback and blind obstacle overrides are not implemented. The gate offset and the vision distance model are approximate. The 0.10 m inner length describes the capture area; it does not independently determine the center offset from the axle. If a gate itself appears as a LiDAR obstacle or the camera is occluded, the test may stop safely; do not disable checks. Recalibrate or inspect before continuing. Preserve your local `ball_profiles.json` (not included in the source archive).

## Experimental shared obstacle clearance

The global `[exploration].clearance` default and Dashboard minimum are now 0.04 m (previously 0.12 m). This affects the shared planning and collision checks across exploration, deployment, observation, search, docking and retrieval. Physical extents, occupancy, unknown-cell checks, live LiDAR coverage, braking sweep/lease, and velocity guard are unchanged. Directional margins using the minimum of global and side clearance now use 0.04 m; the docking-specific fixed 0.05 m side margin remains unchanged. Person separation in normal route and turn checks retains at least the former combined 0.42 m beyond the relevant footprint, using `person_min_combined_clearance`; the direct 0.30 m person buffer remains unchanged. The operator subsequently reported successful movement with this margin; this is not a certification of braking or human safety. Test with no person in the travel area, low-speed retrieval and physical stop available. Do not use the change as evidence that the robot can safely operate near people or that the seven previously occupied cells will disappear.


## Full mission — integrated one-exercise prototype

Base: the operator-approved clearance-tuning version. The operator reported all tested behavior working except the partially closed gate position. The new absolute servo target is `0.0` degrees, to be physically verified before loaded travel. The closing endpoint is still the saved initial angle (+22° by default); docking still opens to −44°. The ordinary standalone docking profile is unchanged. The integrated retrieval/full mission uses the 0.06 m slow approach and +0.05 m bounded insertion extension (previously +0.04 m).

1. Preserve `ball_profiles.json` from the local installation. Start `bash start.sh` with the gates detached and linkage clear. Wait for the automatic configured initial angle and sensor readiness. Fit the closed gates. Verify the 0° travel position mechanically in a safe stationary setup before use. Never force the servo against its mechanical limits.
2. Open **Full mission**, select a calibrated profile, enter the measured distance from the turning axle to the fixed user point behind the robot (default 0.25 m), and confirm the setup. The other parameters are the saved Steps settings, not a second set of tuning values. The user position is an odometry-based estimate, not person tracking. First test using a dummy user position in an empty floor area with an operator able to stop the robot physically.
3. Click **Start full mission**. The robot saves the starting pose and user point, explores and chooses a placement facing the user. Full-mission placement candidates reserve room for the later loaded turn: loaded body radius + existing person separation + alignment movement + insertion extension + 1.5 times exploration pose tolerance (about 0.882 m at default geometry). The measured placement pose must still meet the reserve without the selection tolerance (about 0.830 m). Insufficient space stops the mission. These are computed internal limits, not new user-entered configuration keys. The original independent exploration remains unchanged.
4. It deploys the gates, reverses and calibrates the funnel using the saved map. It moves to the side observation position, confirms the ball, sounds the existing cue and waits for a possible shot. Only a cue and confirmed ball disappearance trigger search; an observation timeout without disappearance stops the mission. Search uses the actual saved user point and the gate position, not a virtual floor-test origin. Failure to find the ball stops the mission.
5. It remembers the ball and returns to dock using the retrieval profile. All stage transitions wait for the previous guard, camera and servo processes to finish, fresh sensors and consistent pose/frame. No standalone fallback or automatic mechanical contact retry. Stop cancels an active stage or a pending continuation; SSH remains connected.
6. Full mission automatically continues after successful docking, fresh sensors and an unchanged pose/frame. With wheels stopped, the servo moves from the docking angle to the saved closed angle (+22° by default). The ball camera starts before a straight, camera-centred trip toward the saved ball, stopping about `visual_standoff = 0.30` m from the ball. No gate aim offset is used for this viewing trip. If already within that distance the robot does not back up. At rest and without an arrival turn or camera scan, one five-frame window (at least three mutually consistent detections) confirms the ball and estimates its world coordinates. Reject estimates more than `max_ball_shift` from the search memory; wait stationary for a matching window within the existing visual timeout, never chase with repeated rotations. Freeze the confirmed ball and pickup pose, stop the camera, then make at most one final alignment turn using the gate centre relative to the axle. Positive `pickup_right_extra` shifts aim to the right; default zero. Open to `travel_angle` (0° by default) while stationary only after checking the actual straight corridor and fresh LiDAR. Drive straight to the frozen target, settle, close to the stored initial angle, and automatically continue to delivery. No second aiming turn if the settled heading misses the corridor. Neither mechanical attachment nor ball retention is measured; these transitions are based on software evidence only. Independent Steps retain their manual mechanical inspection checkpoints.
7. The robot chooses a checked direct delivery pose near the saved user, not the original close starting pose. With the default loaded forward extent 0.30 m, final straight-leg person gap 0.30 m and extra target margin 0.02 m, the preferred axle distance to the saved point is about 0.62 m (previously 0.64 m). The oriented envelope and full leg are still checked; turn clearance is unchanged. The 0.30 m gap is measured in the model from the oriented body envelope to the saved point, not to a tracked person. The usual 0.42 m person gap still applies to turns and other stages. The final delivery leg uses the existing pickup speed (0.025 m/s) instead of the travel speed (0.04 m/s), checks the entire leg including live LiDAR hits, virtual wall and unknown cells, and checks the final gap after settling. There is no final turn or automatic release. Candidate radii and bearings remain unchanged; fallback poses can be farther away. If no safe pose exists, the robot stops. The final pose is approximate and may not face the user exactly.

The third tab displays stage progress, status, a shared map, camera preview, saved user and delivery coordinates, and Stop. All independent Steps remain available outside the active full mission. The operator reported the prior mission_observation build worked on the physical robot with manual checkpoints. This build removes those two checkpoints only in Full mission. The HS-81 has no mechanical-position/attachment feedback and the camera does not reliably establish capture after closing. The new automatic continuation and closer delivery have not been tested on physical hardware. This remains a supervised prototype, not a certified assistive robot or a verified fully unattended mission. Test with a dummy user position and no people in the movement area before considering use near a person. No automatic release, repeated exercise loop, MediaPipe, new dependencies or hardware firmware changes.

## Camera brightness (Connection)

The USB camera now starts with `camera_brightness = 128` in `[deployment]` of
`config.toml` (the camera's reported factory brightness). In **Connection → Camera
settings**, enter an integer from 0 to 255 and click **Save brightness**. The
saved value applies to the next camera launch, including calibration, deployment,
observation, search, docking, retrieval and Full mission, including camera retries.
Stop or complete any running operation before changing the value. Start calibration
again to inspect the new image; restarting BallMate is not necessary. The field
shows the saved command, not a measured hardware readback. Recalibrate the ball
under the chosen lighting/brightness before running a mission. Exposure, gain,
white balance, power-line frequency and image freshness checks are unchanged.

### Adaptive green-ball calibration

Use Connection, select a saved profile slot and measure the stationary ball distance. Keep only one green ball visible and near the horizontal center. The camera brightness remains 128 by default. Calibration tries the normal HSV mask first (S >= 65, V >= 35), then, if the circle is incomplete or missing, bounded shadow masks (S >= 65, V >= 25; S >= 45, V >= 22). Shape and ambiguity checks remain active; an alternative cannot replace a detected object with a distant one. The best available circular contour is measured using original HSV pixels. This is adaptive threshold selection, not a trained neural network.

The latest 30 distinct fresh frames may contain missed detections. Calibration requires 15 geometrically consistent detections, with the latest frame also valid. A camera gap above 1 s or a nonstationary robot clears the window; a moving/ambiguous object is not learned. The original 5 px center tolerance, 18% radius tolerance and 30 s calibration timeout remain. Per-frame HSV 5th/50th/95th percentiles are aggregated using the lower/upper 10%/90% order statistics and median respectively, rather than taking the median of all three bounds. Tracking retains its normal/fallback filters, with a lower saturation floor only if a saved profile actually indicates lower saturation (never below 45). Recalibrate the selected profile for the new lighting; failed calibration does not overwrite saved profiles.

## Virtual radius wall

Every occupancy query used by motion planning and collision checks treats cells
extending beyond the active configured radius as occupied, even if a real LiDAR
ray reports free space. The raw sensor map is preserved separately; the virtual
wall is recalculated when a stage uses a different configured radius. The map
shows the outside as occupied (red). The existing center boundary margin,
physical dimensions, obstacle clearance and person separation remain unchanged.
Cell squares crossing the circle are conservatively occupied.

The default exploration radius is 1.7 m; independent observation and search retain their
existing 1.5 m defaults. A strict physical wall is more restrictive than the old
axle-only limit. Full mission now checks conservative room for the closed-gate
turn and the 0.40 m outward reverse before starting. With current default geometry
it requires at least 1.47 m of exploration radius. Full mission has its own Mission radius field, prefilled from the exploration settings (1.7 m in this release). No independent exploration run is required. The selected radius is passed with the command and kept unchanged through deployment, observation, search, docking, pickup and delivery. It is a per-mission setting, not an automatic rewrite of config.toml. A feasible radius is necessary, not a guarantee of a reachable route. Independent tests retain their separate settings.
Test without people in the travel area. This change has not been tested physically.

### Adaptive orange-funnel reference and opening diagnostics

The shared deployment/docking detector evaluates normal (S >= 150, V >= 45),
strong-saturation (S >= 180, V >= 45), and shadow (S >= 110, V >= 30) masks.
The existing red/orange hue intervals and top-55%-center restriction are retained.
The shadow mask requires circularity and fill >= 0.60; other geometry thresholds
are unchanged. Candidates are scored by area × circularity × fill. Comparable
distinct candidates are rejected; duplicate masks of the same object are not
considered separate objects. The contour's actual bounding box must remain inside
the image; an enclosing circle that extends past an image edge is not itself a
reason to reject a complete slightly elliptical object.

Deployment now accepts 15 geometrically consistent hits from up to 30 fresh
frames; missing detections no longer reset the whole calibration. A gap over
1 s or robot motion resets the window. The last frame must be a valid hit, and
the existing strict reference consistency test still applies. The funnel
calibration timeout is 25 s (was 15 s); the overall operation timeout and all
camera freshness limits are unchanged. Diagnostics report hits and filter mode.

Opening still uses the initialized command (normally +22°) to absolute -40°
in 0.8° increments with 0.08 s minimum intervals and 0.50 s final settling.
The GPIO worker logs the start/end command and count of issued setpoints
(79 at the defaults). A successful worker exit is not physical feedback.
If the gates open only slightly, stop, detach gates and verify the free linkage,
servo power and actual shaft motion before any new placement. Do not increase
the commanded endpoint or force the mechanism against a stop.

### Full-mission observation positioning
If the deployed gate blocks the direct path to a near side pose, the planner also checks 0.9, 1.0, 1.1 and 1.2 m from the saved user (in addition to the original distances) and up to 85 degrees from the initial radial bearing. All candidates retain the original swept-body, virtual wall, user and unknown-cell checks. The camera must still confirm a stable ball before the exercise cue. Planning failure reports the current radius, candidate distance/angle, and rejection categories. This is not general obstacle bypass.

### Observation route recovery

If a route becomes blocked after choosing a viewing pose, BallMate stops and
enters **Replanning observation** rather than waiting on that same route. It
waits for stationary odometry and three fresh clear scans with safe turning
clearance, then tests other existing side positions from the measured pose.
Failed targets are excluded. It checks minimum stopping lookahead during
planning and preserves occupied/unknown cells, remembered gate occupancy,
user clearance and the virtual boundary. At most two alternative-route attempts
are allowed, with the existing 15-second recovery and 120-second positioning
limits. If no checked direct alternative exists, it stops with diagnostics.
This is not general multi-waypoint navigation or collision-tolerant operation.
First test the new recovery with a dummy user and a supervised clear test area.

### 2026-12-15 — docking adjustment

Default robot IP: `10.35.189.176` (startup prompt and `--ip` override still available). The docking approach is translated 0.060 m right relative to the previous nominal trajectory; the stored deployment pose and image are not rewritten. Current 0.2° yaw bias, 0.025 m corridor tolerance, 5° heading constraint, speeds and servo ramp remain unchanged. Expected image X displacement is estimated from the measured reverse geometry; the actual physical offset must be measured. Standalone forward extension is now 0.04 m (was 0.03), retrieval/full mission 0.05 m (was 0.04). This is a bounded target, not a force or contact controller. Full mission reserves the combined forward/lateral displacement before selecting a gate location. Test independently, without people in the motion area; stop if the linkage binds or seating is incorrect. No collision checks are relaxed. Preserve `ball_profiles.json` from the installed copy.

### Unexpected LiDAR cells

The map separates dark red virtual walls, red latest integrated scan hits and light red remembered obstacles. Both hit categories still block movement. A remembered obstacle clears only after three valid free-ray observations in the last eight accepted scans, with no intervening return in that cell. An unobserved scan does not erase the evidence, but old evidence expires. Invalid/no-return rays do not establish free space. If red hits remain in a physically empty area with the robot stationary, collect raw `/scan` and TF diagnostics rather than reducing the collision footprint. A stopped map is the last snapshot, not a live sensor view.

### Signed docking fine tuning

In `[docking]`, `left_offset` accepts -0.08 to +0.08 m and `left_bias_deg`
accepts -10 to +10 degrees. Positive values request a left correction, negative
values a right correction. Current defaults are -0.060 m and +0.2 degrees. Restart
BallMate after editing the config. The angular bias is a requested correction,
not an unrestricted rotation: the original visual acceptance threshold, heading
and insertion-corridor constraints still apply. Larger lateral translations can
miss the physical slot even if the simulated approach completes. Adjust one
parameter at a time, in small increments, using a standalone floor test with no
people in the motion area and the stop control available. Do not proceed to
loaded travel if the adapter is not seated. All existing obstacle, person,
velocity, servo, and insertion-distance checks remain unchanged.

### Docking with a side-clipped funnel

The original deployment calibration still requires the complete funnel. During
return docking only, the detector may reconstruct an ellipse from a funnel
clipped by either vertical image edge. It excludes the artificial frame-edge
line and checks the curved arc, approximate radius against the stored reference,
ellipse aspect ratio, fit residual and overlap with the visible silhouette. A
visible fraction of approximately 43% or more and at least 150 degrees of arc
are required; small fragments, ambiguous candidates, top/bottom clipping and
poor fits are rejected. The normal stationary 3-of-5-frame, hue, yaw, insertion
corridor and LiDAR checks remain in force. The reconstructed full center is used
for the same signed image compensation as before. No additional search turn or
blind insertion is introduced. Current operator settings: `left_offset = -0.06`,
`left_bias_deg = 0.2`. Test with no people in the travel area; physical attachment
still requires verification.

### Rejecting background orange objects during docking

The saved radius and median hue now filter both full and side-clipped
contours before ranking. Docking accepts a broad radius ratio of 0.60–1.45;
this is not an exact size match. If a clipped ellipse has a poor direct fit,
up to 100 deterministic sampled fits can recover a genuine curved arc despite
a connected orange bracket. At least 65% contour support, 150 degrees of
arc, 43% visible area, 0.85 silhouette overlap and the existing shape/radius
checks are required. Hue is measured inside the fitted silhouette. The
controller independently checks the radius ratio and hue and compares the
center with the shifted reference; it does not override the insertion corridor.
A failed direction check reports actual and expected center, compensated
pixel error, radius ratio and hue difference. No extra search turn or blind
advance has been added. Settings and initial deployment calibration unchanged.

### Repeatable docking alignment

The final return waypoint uses a 1 cm position tolerance (settled position
within 1.5 cm) and 0.010 rad (~0.57 deg) turn tolerance. Other waypoints retain
their original tolerances. Stationary camera matching now uses 7 consistent
hits out of 9 distinct frames, selects the largest consistent group with
a deterministic spread/center tie-break, and requires a 4 pixel center spread.
The visual turn tolerance is 0.004 rad (~0.23 deg), at most 5 corrections,
and two independent frame windows with consistent target headings. A
nonconvergent target stops without insertion. Fine turns near the target
use 0.015–0.06 rad/s; normal large turns retain their existing maximum.
Stationary frame collection is reset for displacement over 3 mm or heading
change over 0.004 rad; a reset no longer extends the reference timeout.
Overall docking timeout is 210 s; each reference window still has its 20 s
phase timeout. The dashboard and successful docking.json expose target heading,
residual heading, correction count, stable window count and final lateral
error relative to the planned pose in odometry. The final insertion remains
straight with original LiDAR, drift, servo and speed checks. No camera feedback
during that movement. Offset -0.06 m and bias +0.2 deg are unchanged.
The numerical tolerances are controller targets, not measured mechanical
accuracy. Very low angular commands may be below the real motor deadband;
physical repeatability must be measured on the empty floor before use.

### Adaptive residual acceptance after physical docking trials
The precise rotation tolerance remains 0.004 rad (0.23 deg). After three
visual corrections, a residual up to 0.010 rad (0.57 deg) may be accepted
only with two independent stationary frame windows agreeing on the target
heading within the original 0.004 rad, and with the existing insertion
alignment and safety checks. The correction budget is eight rather than
five. The dashboard reports residual and currently allowed angle. A
persistent 1.2 degree residual is not accepted. All movement and geometric
safety limits remain unchanged. Physical repeatability is not guaranteed.

### Faster, damped visual docking (current defaults)
Supersedes the precision/relaxation defaults above. Docking takes seven distinct
stationary frames, requiring five consistent detections (4 px center spread),
and still requires two independent agreeing windows before insertion. Motor
turns settle to 0.006 rad (0.34 deg); the measured visual residual may be
accepted up to 0.012 rad (0.69 deg), or 0.016 rad (0.92 deg) after one
correction. Target agreement between windows is limited to 0.012 rad.
At most four visual corrections are allowed; if their sign reverses, the
next commanded correction is halved. Acceptance always checks the full
residual, not the damped command. Visual turns near the target use
0.025–0.10 rad/s and a proportional gain of 1.2; navigation turns retain the
old gain and ordinary speed limits. After a visual turn, a settled heading
inside the aim tolerance proceeds to a fresh camera check rather than
repeating the same motor target. The image observation gate allows raw
pixel errors equivalent to up to 0.14 rad (8.02 deg), including the reported
49.9 px at 554.3 px focal length, but the 5 deg saved-heading bound,
2.5 cm insertion corridor, color/size identity checks and all motion safety
checks are retained. Camera freshness, independent confirmation, calibrated
offset -0.06 m, bias +0.2 deg, insertion speeds/depth and servo stay unchanged.
This is a floor-test compromise, not a guarantee of mechanical precision.

### Near-robot LiDAR diagnostic (read-only)

With BallMate connected, the robot stationary and no mission running, copy `lidar_diagnostic.py` to the robot using SSH/SCP. Source ROS Jazzy and the existing workspace, export the configured ROS_DOMAIN_ID (104 by default), then run `python3 lidar_diagnostic.py`. The script subscribes only to `/scan` and TF; it never publishes motion or modifies the map. It prints close returns in the base frame (positive x forward, positive y left) and writes `lidar_near.csv`. Compare a stationary scan with the attachment fitted against a stationary scan with the attachment safely removed, if practical. Do not move the mechanism while powered or while any mission is active. Persistent returns may be self-reflections, but raw range and angle alone do not establish their physical cause. No obstacle mask is enabled.

### Full mission: return recovery and camera continuity

Observation now hands its existing ball-mode camera to search on a confirmed
shot (same profile and preview directory). The robot still stops and waits
for the previous velocity guard to exit before starting the next guard. Search
uses fresh stationary frames, not the old observation detections. Standalone
steps retain their previous camera lifecycle; Stop shuts down the camera.

When the bare robot drifts off a return leg before docking, it stops and can
replan from a measured stationary pose with a new transformed LiDAR scan, up
to twice. The dashboard displays `Recovering docking travel` and the drift
values. Unsafe/unknown routes or exhausted recovery still stop the mission;
there is no automatic retry of mechanical insertion. Existing configured
clearances, offset, yaw bias and speeds remain unchanged. Physical validation
is still required on an empty supervised test floor.

### Remote monitor startup regression fix
The camera handoff uses `Exploration.status` to check readiness without
requiring an idle camera. Its new import was not removed by the existing
remote source assembler. Since the Pi receives a single compressed Python
program, this caused `ModuleNotFoundError: No module named 'exploration'`
after successful SSH and clock checks. The assembler now strips the updated
import. A new isolated-process test executes the exact compressed loader
without local project modules (ROS main is not invoked). SSH configuration,
heartbeat, ROS bringup, camera handoff, return recovery and saved odometry
coordinates are unchanged.

### Loaded travel drift recovery (both retrieval modes)
If the loaded robot drifts on the way to the saved ball viewing position or
on the delivery leg, it stops, checks the rear swept envelope and attempts
one measured 2 cm straight reverse at up to 1.5 cm/s, then replans towards
the original target. The ordinary person clearance is required during the
reverse and turns. Fresh LiDAR, odometry and the independent velocity guard
remain mandatory. An unsafe rear path, failed reverse, second drift in the
same loaded stage, or drift during the final open-gate pickup stops the
robot; there is no automatic mechanical contact retry. The independent
retrieval test now also uses the same checked backoff. Test on an empty
supervised floor first.
For locally modified installations, apply only the retrieval/dashboard
runtime patch to retain hardware-specific LiDAR and configuration changes.

### Pickup corridor recovery and shared tuning
Before opening, the robot waits stationary for three distinct clear LiDAR
map updates. A blocked corridor can recover for the existing 15 s sensor
recovery interval. The diagnostic separates live hits, remembered cells,
unknown cells and virtual-wall cells and reports coverage and person gap.
The corridor is checked along the actual settled heading (the same line
used by forward travel), not an alternative projected heading. If its
projected endpoint would miss the target beyond the position tolerance,
stop without attempting another aiming turn. No occupied or unknown cells
are erased or declared free.

### Simple camera-centred pickup (both modes)

Both Full mission and Steps → retrieval use the same pickup algorithm.
The original search coordinates are retained in `ball_before_pickup`.
Approach using camera extrinsics rather than gate offset; the default
viewing distance `visual_standoff` is 0.30 m, tunable from 0.20 to 0.60 m.
Confirm once at rest using the existing five-frame, three-hit consensus.
The refined estimate must agree with the original memory to within
`max_ball_shift` (0.15 m). Then freeze `ball_verified`, `ball` and
`pickup`, stop the camera, turn once if required and open/drive straight.
A missing ball times out while stationary, without camera scanning.
The prior sensor-recovery fix remains: wait stationary up to 15 s for
fresh sensors and distinct map updates, except that an interrupted active
servo operation must stop because its actual position is not measured.

Calibration in `[retrieval]`:
- `gate_left = 0.05` m is the nominal physical capture centre left of
  the robot axle. The centre is reported about 0.02–0.03 m left of the
  adapter, so measure the axle-to-adapter offset to establish the actual
  nominal centre. The camera image reference is not a metric transform.
- `pickup_right_extra = 0.0` m: signed empirical rightward axle aim
  correction, [-0.06, +0.06]. Positive shifts right, negative left.
  Applied only to the final capture geometry, not the viewing trip.
- `gate_forward = 0.10` m: nominal centre ahead of the axle.
- `pickup_forward_extra = 0.0` m: signed final drive extension
  [-0.05,+0.05], positive farther, negative shorter; effective forward
  centre must remain at least 0.05 m, within the loaded envelope.
- `visual_standoff = 0.30` m: target camera-to-ball distance before
  confirmation; separate from the final pickup travel.
- The user-reported mission radius 1.9 m and maximum pickup travel 0.80 m
  are retained in the complete example config; the latter is a ceiling,
  not a fixed travel command. The local config may contain other tuning,
  so merge only the pickup keys if updating an existing installation.

Docking parameters, user separation, the loaded footprint calculation,
LiDAR/TF checks and the final delivery path are unchanged. Restart after
config changes. Floor validation is required: camera extrinsics, gate pose
and odometry are approximate, and physical capture is not measured.
