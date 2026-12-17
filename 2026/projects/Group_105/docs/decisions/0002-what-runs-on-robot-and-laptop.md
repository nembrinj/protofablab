# 2. What runs on the robot and what runs on the laptop

- Status: accepted
- Date: 2026-11-04, updated 2026-11-19, 2026-11-28, 2026-12-11 and 2026-12-17

## Context

Pose estimation on every camera frame is too heavy for the robot's Raspberry Pi, which also runs the LiDAR, the motors and the ROS 2 drivers. The course setup already uses a laptop with ROS 2 Jazzy on the same network as the robot.

Until 2026-12-11 the tracker and the follower ran on the laptop too: each scan crossed the Wi-Fi to the laptop, and each speed command came back. In the lab on 2026-12-09, with the camera's frames on the same Wi-Fi, the scans reached the laptop in bursts, with pauses of up to 1.4 s: the follower stopped the robot 3 to 15 times per session when the walker's state did not come in time. On 2026-12-11, in a room where every group used the same network, the following was hard to show at all.

## Decision

- **Robot (Raspberry Pi):** the drivers (TurtleBot3, camera), the recording, `drive_guard`, which stops the robot when the speed commands stop arriving ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)), and, while the robot drives beside the walker, the LiDAR tracker and `walker_follower`: the scans, the odometry and the speed commands stay on the robot.
- **Laptop:** everything else: pose estimation, the tracker while the robot is parked, the session logic, the spoken cues, Nav2, RViz and the dashboard containers. It tells the robot 5 times a second that the session runs, and sends speed commands only for Nav2 and teleop.

The camera stream goes to the laptop as compressed frames (MJPEG) over ROS 2.

## Consequences

- The laptop can run the full pose model and reuse the `walk_analysis` code.
- Video crosses Wi-Fi, which adds delay and can drop frames. So the camera's steps are matched to a walk by the time of the frames, not by when they arrive, and the laptop drops frames more than 2 s late.
- The robot's clock must match the laptop's: in the first lab test it was two months behind. `demo.sh` sets it at each start.
- A pause of the Wi-Fi makes the laptop's view lag; the robot keeps following the walker, and stops when they stop or walk out of its view, as before.
- The follower drives only while it hears the session (`/session/running`), so the laptop still stops the robot: at once with Ctrl+C on the session, within 3 s when the laptop or its Wi-Fi is gone. After a minute without it, the follower ends, with the tracker ([ADR 10](0010-one-command-starts-the-demo.md)). 3 s rides over the pauses of up to 1.4 s seen in the lab.
- Nav2 and teleop still send their speed commands from the laptop, so the robot must stop by itself when they stop arriving, for example when Wi-Fi drops. The TurtleBot3 driver does not: it keeps the last command (checked on the real robot on 2026-11-27). `drive_guard` on the robot stops it ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)); the follower's commands go through it too.
- The Raspberry Pi also runs the tracker and the follower (Python, about 9 scans a second); in the lab the walker's position came as often as the scans. The packages are copied to the robot and built there after each change.
- The simulation, or a replay of a recording of scans, runs the tracker and the follower on the laptop, with the session, as before. A replay of a demo (`demo.sh --replay`) plays what the tracker and the follower sent from the recording, and runs the laptop's side again; for a recording without their drawings, they run on the laptop as well, only to draw.
- If the camera stream stops, the LiDAR goes on measuring, and the walk has no camera count. With `require_camera:=true`, the session pauses instead, and says so.
- The cues come from the laptop's speaker: no extra hardware, and no extra load on the robot's battery. The walker has to be within earshot of the laptop.
- In a home product the laptop would be a small home hub.

## Alternatives considered

- **Pose model on the Raspberry Pi**: no network delay, but too slow at a useful frame rate.
- **Tracker and follower on the laptop** (until 2026-12-11): all our code in one place, and only the guard to build on the robot; but the following waited for the Wi-Fi.
- **Cloud processing**: sends video of the patient off-site.
- **A USB speaker on the robot**: the plan until the end, because the walker hears it where they walk. It was not built, so the laptop speaks the cues, the fallback of the first plan. The cues are on a ROS 2 topic (`/session/cue`), so a node on the robot could speak them instead.
