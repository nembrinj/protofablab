# Robot and demo

Starts the whole demo with one command on the laptop, `demo.sh`, on ProFab or on a phone's hotspot ([ADR 10](../../docs/decisions/0010-one-command-starts-the-demo.md)).

| Where | What runs | Started by |
| --- | --- | --- |
| Robot, at boot | TurtleBot3 drivers (`turtlebot3_bringup.service`), [`drive_guard`](../src/drive_guard/README.md) (`drive_guard.service`) | systemd, after `install.sh` |
| Robot, during a demo | [Tracker and follower](../src/walker_follower/README.md) (`walker_follower@left` or `@right`), camera (`robot_camera`), recording (`robot_record@<name>`) | `demo.sh`, as the user's own services |
| Laptop | The session, the camera's step count, RViz | `demo.sh` |

- [Once](#once)
- [Run](#run)
- [Replay](#replay)
- [Network](#network)
- [Tests](#tests)
- [Manual test on the real robot](#manual-test-on-the-real-robot)

## Once

1. On the laptop, a key for the robot: `ssh-copy-id ubuntu@192.168.1.105` (or the address it has).
2. On the laptop, the code to the robot: `ros2_ws/robot/deploy.sh --robot 192.168.1.105`. It keeps the robot's ssh host key, and names any package from apt the robot still needs. If it says another computer's key is kept (a wrong address the first time, or the robot set up again): `ssh-keygen -R group105-robot`, then again.
3. On the robot: `sudo ~/group105_ws/robot/install.sh`. The drivers and the guard then start at boot; stop any started by hand first. `--remove` undoes it.
4. On the robot, for the hotspot: `sudo ~/group105_ws/robot/wifi.sh` (see [Network](#network)).
5. On the laptop, for the camera's videos: `sudo apt install ffmpeg`.

The laptop's own settings, in `~/.config/group105/demo.env` (all optional):

```bash
BROKER_HOST=<the dashboard's computer>   # default localhost
VENV=<the camera's environment>          # default .venv-ros, made by scripts/setup_ros.sh
MODEL_DIR=<the camera's models>          # default walk_analysis_with_camera/models
RECORDINGS=$HOME/recordings              # where the recordings are copied
```

## Run

Switch the robot on, park it beside the path with the path clear, and wait about a minute. Then, on the laptop:

```bash
ros2_ws/robot/demo.sh left     # the walking path is on the robot's left; right for the other side
```

`demo.sh` does, in this order:

1. Finds the robot on the laptop's network, and sets its clock.
2. Copies the code to the robot and builds it there, if it changed.
3. Checks that only the guard sends to the wheels (below).
4. Starts the tracker, the follower, the camera and the recording on the robot, then the session and RViz on the laptop.
5. At Ctrl+C: stops the robot and everything it started, copies the recording to the laptop, deletes it on the robot once the copy has the same checksums, and makes the camera's video, `<name>/<name>_camera.mp4`.

| Option | Effect |
| --- | --- |
| `--view demo` | RViz for an audience: the camera's picture large ([views](../src/walk_session/README.md#in-rviz)) |
| `--no-camera`, `--no-record`, `--no-rviz` | Without that part |
| `--robot ADDRESS` | Does not search for the robot |
| `--sim` | The [simulation](../src/walk_simulation/README.md) on the laptop in place of the robot. Refuses a computer that runs the robot's drivers, or is not on `ROS_DOMAIN_ID` 77 |
| `--replay NAME` | Plays a recording again ([Replay](#replay)) |
| `-- name:=value ...` | Launch arguments for the session |
| `FOLLOW_ARGS='hold_heading:=false' demo.sh left` | Launch arguments for the [tracker and the follower](../src/walker_follower/README.md#run) on the robot, for one demo. `zone_half_length_m` belongs here too, not after `--` |

`deploy.sh` copies and builds the code without a demo.

| Situation | What happens |
| --- | --- |
| A second Ctrl+C while the recording is copied | It stays on the robot, and is copied at the end of the next demo |
| A copy that differs from the robot's recording | The robot keeps its own, with a warning |
| A recording deleted on the laptop | Gone, if the robot had deleted its own; otherwise the next demo copies it again |
| Frames lost over the Wi-Fi or in the camera | The picture stands still in the video, which keeps the recorded time |
| The laptop cannot reach the robot any more | The follower stops the robot within 3 s; a minute later it ends, with the tracker, the camera and the recording |

### Only the guard may send to the wheels

A teleop or a test left running on `/cmd_vel` drives the robot past the guard. So before it starts anything, `demo.sh` asks ROS on both computers who sends there, until the robot's own answer shows the guard and the list has stayed the same for 5 s. In the simulation that adds 10–15 s to the start.

| Sends to `/cmd_vel` | `demo.sh` |
| --- | --- |
| Only the guard | Starts: "/cmd_vel only from the guard" |
| Also a teleop or a test, on the laptop or on the robot | Starts nothing: "Something other than the guard sends to /cmd_vel: …" |
| ROS on the robot does not answer, or does not show the guard | Starts nothing: "ROS on the robot does not show the guard sending to /cmd_vel…" |
| Also something on a third computer (another laptop on ProFab) | Not always seen: starts |
| Something started after the check | Not seen |

### Camera

`camera.yaml` sets 640 × 480, 10 frames per second and JPEG quality 70: about 0.25 MB/s over the Wi-Fi. At 15 per second and the default quality 95 it was 0.7 MB/s, and on the lab's shared Wi-Fi the scans and the speed commands then came late. The recording is made on the robot, so the frames cross the Wi-Fi once, to the laptop's step count, and once more for each viewer: RViz's demo view, or the camera ticked in the full view.

## Replay

```bash
ros2_ws/robot/demo.sh --replay demo_20261216_173755
```

Plays a demo again on the laptop alone: the laptop's side runs as in the demo, with RViz and the dashboard. It takes the recording's name in `RECORDINGS`, or its folder. Space pauses it, Ctrl+C ends it, and it stops by itself 3 s after the end. `--view demo`, `--no-camera`, `--no-rviz` and `-- name:=value` work as above; `left` or `right` is only needed for a recording that does not say it.

| Played from the recording | Worked out again on the laptop | Not played |
| --- | --- | --- |
| Scans, odometry, the walker's position and steps (`/person/state`), the camera's frames, the tracker's and the follower's drawings | The camera's steps, the walks, the session's panel, the cues, the walks sent to the dashboard | Speed commands (`/cmd_vel`, `/drive_guard/cmd_vel`), and what the laptop worked out in the demo (`/gait/*`, `/session/*`) |

It runs on `ROS_DOMAIN_ID` 79, on the laptop only, so nothing reaches the robot, even when it is on. The dashboard gets the walks as a new session, at the time of the replay.

| Situation | Result |
| --- | --- |
| The recording's walks | The same as in the demo: duration, steps, speed, stops |
| The camera's steps | Can differ by several steps: the pose model skips frames while it is busy, and `foot_motion` then misses steps. The final demo was counted with the older rule, `-- camera_algorithm:=ankle_spread`, and a filter that is gone ([ADR 12](../../docs/decisions/0012-the-camera-counts-steps-by-foot-motion.md)) |
| A recording without the tracker's and the follower's drawings | The laptop draws them from the recorded scans, with today's settings. The walker's position and steps still come from the recording |
| A recording without the camera | Runs without it: "Camera not in the recording" |
| A walk still going when the recording ends | Sent, as at Ctrl+C in a demo |

## Network

The robot joins ProFab or the hotspot, whichever it hears best when it connects, and stays on it. The laptop must be on the same network. `demo.sh` finds the robot by its last address, the address ProFab has given it so far (192.168.1.105), or by trying every address of the laptop's network; it only takes a computer with the robot's ssh key, so never another group's robot. ROS on the laptop then talks to the robot's address directly (`ROS_STATIC_PEERS`), because ProFab drops the messages by which ROS finds other computers by itself.

| Situation | Result |
| --- | --- |
| Robot and laptop on ProFab | Found at 192.168.1.105 |
| Robot and laptop on the hotspot | The first time, found by trying the hotspot's addresses (14 on an iPhone); then at its last address |
| Robot and laptop on different networks | "Robot not found": switch the laptop over |
| A network of more than about 1000 addresses | Not searched: give the address with `--robot` |
| The robot changes networks while on | Its drivers and guard start again with the new address (`network_changed.sh`). A running demo stops, as when the laptop is gone: start it again |

`wifi.sh` asks for the hotspot's name and password and keeps them only on the robot. Unless you type `yes` within 2 minutes, it goes back to the old settings, also when the ssh connection drops. The hotspot must allow WPA2 ("Maximize Compatibility" on an iPhone). An iPhone shows its hotspot to the robot only while its Personal Hotspot screen is open: keep it open next to the robot while the robot starts.

## Tests

| What | How |
| --- | --- |
| The scripts | `bash -n *.sh` and `shellcheck -x *.sh` |
| The services | `systemd-analyze verify` |
| `camera_video.py`, `path_side.py` | `ament_flake8` and `ament_pep257`; tried on recordings, no automatic test |
| The check of `/cmd_vel`, copying and deleting the recordings, finding a recording and waiting for the session | `bash test_robot.sh`: made-up answers of ROS, and a folder on the laptop in place of the robot |
| A whole demo without the robot | `demo.sh --sim` with the simulation, the computer itself as the robot: copied the code, followed the walker, refused a second sender on `/cmd_vel`, and Ctrl+C stopped all of it |
| A whole replay | `demo.sh --replay` on lab recordings, in both views: the demo's walks to the step, and no speed command while it ran |

## Manual test on the real robot

Setup: the robot charged, parked beside a clear path, the laptop and the phone at hand. Steps 1–3 and 5 were run on the robot and went as expected, on ProFab and on the hotspot. Steps 4 and 6–10 were not run there, so a robot that changes networks, and a refused second sender, are only shown by the tests above.

1. `install.sh`, then switch the robot off and on. Expected after about a minute: `systemctl is-active turtlebot3_bringup drive_guard` on the robot says `active` twice.
2. Laptop on ProFab: `demo.sh left`. Expected: "Clock … s off" under 0.2 s, "Code the same as here" (or a copy), "/cmd_vel only from the guard", the battery, "Ctrl+C ends the demo", RViz with the walker's points once you walk.
3. Stand beside the robot, in the yellow box in RViz, until it turns green ("Ready: walk"), then walk: the robot follows. Ctrl+C. Expected: the robot stops at once, "Copying the recording demo_…", "Deleted demo_… on the robot: the copy here is whole.", "Making the camera's video of demo_…", and the recording in `RECORDINGS`, its video in its folder. `ros2 bag info` on it shows `/camera/image_raw/compressed` at about 10 per second.
4. During step 3, `ros2 param get /camera/usb_cam .image_raw.compressed.jpeg_quality` says 70, and `ros2 topic bw /camera/image_raw/compressed` about 0.25 MB/s.
5. `wifi.sh` at the robot; type `yes` when asked. Expected: "Kept". Switch the robot off, the hotspot on (on an iPhone, its Personal Hotspot screen open next to the robot), the laptop onto the hotspot, the robot on. `demo.sh left`. Expected: "Looking for the robot on this network...", then as in step 2.
6. With the demo of step 5 running, switch the hotspot off. Expected: the robot stops within 3 s. Wait a minute, then with the laptop on ProFab: `ssh ubuntu@192.168.1.105 systemctl --user is-active walker_follower@left robot_camera` says `inactive` twice, and `journalctl --user -u walker_follower@left` there contains `Ending: no session for 60 s`. `demo.sh left` again on ProFab finds the robot there, and at its end also copies the recording of step 5.
7. On ProFab, in a second terminal of the laptop, a sender of stops straight to the wheels: `ros2 topic pub -r 1 /cmd_vel geometry_msgs/msg/TwistStamped '{}'` (zero speed: the robot stands). Then `demo.sh left`. Expected within about 15 s: "Something other than the guard sends to /cmd_vel: /_ros2cli_… /drive_guard", and nothing starts on the robot. Ctrl+C in the second terminal, then `demo.sh left` starts.
8. The same with the sender in an ssh terminal on the robot. Expected: refused as in step 7.
9. The robot still on, `demo.sh --replay` with the recording of step 3. Expected: in RViz the yellow box turning green and the walker's points as in step 3, the same walks in the terminal as in the demo, and the robot does not move.
10. `demo.sh left --view demo`. Expected: RViz shows the camera's picture beside the map, without the start box: stand still beside the robot for 3 s, then walk. The picture moves smoothly, and the walker's points keep up with you, although RViz takes a second copy of the frames over the Wi-Fi. If the points lag, show the full view in live demos, and the demo view in replays.
