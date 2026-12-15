# Robot and demo

Starts the whole demo with one command on the laptop, `demo.sh`, on ProFab or on a phone's hotspot. The robot starts its drivers and the guard at boot; `demo.sh` finds the robot on the laptop's network, sets its clock, copies the code to it if it changed, and starts the tracker, the follower, the camera and a recording on the robot and the session on the laptop. Ctrl+C stops all of it and copies the recording to the laptop, deletes it on the robot, and makes the camera's video in the recording's folder.

| Where | What runs | Started by |
| --- | --- | --- |
| Robot, at boot | TurtleBot3 drivers (`turtlebot3_bringup.service`), [`drive_guard`](../src/drive_guard/README.md) (`drive_guard.service`) | systemd, after `install.sh` |
| Robot, during a demo | [tracker and follower](../src/walker_follower/README.md) (`walker_follower@left` or `@right`), camera (`robot_camera`, settings in `camera.yaml`), recording in `~/recordings` until it is copied (`robot_record@<name>`) | `demo.sh`, as the user's own services |
| Laptop | the session, the camera's step count, RViz | `demo.sh` |

## Once

1. On the laptop, a key for the robot: `ssh-copy-id ubuntu@192.168.1.105` (or the address it has).
2. On the laptop, the code to the robot: `ros2_ws/robot/deploy.sh --robot 192.168.1.105`. It keeps the robot's ssh host key, and names any package from apt the robot still needs. If it says another computer's key is kept (a wrong address the first time, or the robot set up again): `ssh-keygen -R group105-robot`, then again.
3. On the robot: `sudo ~/group105_ws/robot/install.sh`. The bringup and the guard then start at boot; stop any started by hand first. `--remove` undoes it.
4. On the robot, at the robot, for the hotspot: `sudo ~/group105_ws/robot/wifi.sh` (see Network).

This laptop's own settings, in `~/.config/group105/demo.env` (all optional):

```bash
BROKER_HOST=<the dashboard's computer>   # default localhost
VENV=<the camera's environment>          # default .venv-ros, made by scripts/setup_ros.sh
MODEL_DIR=<the camera's models>          # default walk_analysis_with_camera/models
RECORDINGS=$HOME/recordings              # where the recordings are copied
```

## Run

Switch the robot on, park it beside the path with the path clear, and wait about a minute for the bringup. Then, on the laptop:

```bash
ros2_ws/robot/demo.sh left     # the walking path on the robot's left; right for the other side
```

It prints the robot's address, the clock offset, the battery and what runs, then starts the session with RViz. Options: `--no-camera`, `--no-record`, `--no-rviz`, `--view demo` (RViz for an audience: [views](../src/walk_session/README.md#in-rviz)), `--robot ADDRESS`, `--sim` (the [simulation](../src/walk_simulation/README.md) on the laptop in place of the robot; it refuses a computer that runs the robot's drivers or is not on `ROS_DOMAIN_ID` 77); launch arguments for the session after `--`. The [follower's launch arguments](../src/walker_follower/README.md#run), for one demo: `FOLLOW_ARGS='hold_heading:=false' demo.sh left`. Ctrl+C ends the demo: the follower stops the robot, and the recording is copied to the laptop (a second Ctrl+C leaves it for the end of the next demo). Each recording is then deleted on the robot once the copy on the laptop has the same files with the same checksums; one that differs stays there, with a warning. So a recording deleted on the laptop is gone; one that is still on the robot comes back with the next demo. Last, `camera_video.py` makes the camera's video of each recording that has none, `<name>/<name>_camera.mp4`: each frame stays until the next one, so the video runs at the time it was recorded, with the picture standing where frames were lost. It needs ffmpeg on the laptop (`sudo apt install ffmpeg`); a recording without camera frames gets none. By hand: `python3 ros2_ws/robot/camera_video.py <recording folder>`, with ROS sourced. One recording is one folder: to delete it, delete the folder. If the laptop can no longer reach the robot then, the follower stops the robot within 3 s, and a minute later ends by itself, with the tracker, the camera and the recording. `deploy.sh` copies and builds the code without a demo.

Only the guard may send to the wheels (`/cmd_vel`): anything else there, a teleop or a test left running, drives the robot past it. Before it starts anything on the robot, `demo.sh` asks ROS on the laptop and on the robot who sends there, until the robot's own answer shows the guard and the list has stayed the same for 5 s (ROS finds the programs one by one; a lost message delays one by 3 s). That adds 10–15 s to the start in the simulation; on the robot, where each question starts ROS's command line on the Raspberry Pi, see step 2.

| Sends to `/cmd_vel` | `demo.sh` |
| --- | --- |
| Only the guard | Starts: "/cmd_vel only from the guard" |
| Also a teleop or a test, on the laptop or on the robot | Starts nothing: "Something other than the guard sends to /cmd_vel: …" |
| ROS on the robot does not answer, or does not show the guard | Starts nothing: "ROS on the robot does not show the guard sending to /cmd_vel…" |
| Also something on a third computer (another laptop on ProFab) | Not always seen: starts |
| Something started after the check | Not seen |

## Replay

`demo.sh --replay demo_20261215_174156` plays a demo again on the laptop alone, for example to film the screen. It takes the recording's name in `RECORDINGS`, or its folder. Options: `--view demo`, `--no-camera`, `--no-rviz`, `left` or `right` (only for a recording that does not say it), and the session's launch arguments after `--`. The robot's side comes from the recording, and the laptop's side runs again as in the demo, with RViz and the dashboard:

| Played from the recording | Worked out again on the laptop | Not played |
| --- | --- | --- |
| Scans, odometry, the walker's position and steps (`/person/state`), the camera's frames, the tracker's and the follower's drawings | The camera's steps, the walks, the session's panel, the cues, the walks sent to the dashboard | Speed commands (`/cmd_vel`, `/drive_guard/cmd_vel`), and what the laptop worked out in the demo (`/gait/*`, `/session/*`) |

It runs ROS on `ROS_DOMAIN_ID` 79, on the laptop only and without the robot's address, so nothing reaches the robot, even when it is on. It waits until the session and RViz listen, then plays the recording once on the recording's clock (`--clock`, `use_sim_time:=true`: the camera's results count only if their frames are recent). It stops 3 s after the end, once the last walk is sent. Space pauses it; Ctrl+C ends it. The dashboard gets the walks as a new session, at the time of the replay.

| Situation | Result |
| --- | --- |
| The recording's walks | The same as in the demo: duration, steps, speed, stops |
| The camera's steps | Can differ by a step: the camera's model skips frames while it is busy |
| A recording without the tracker's and the follower's drawings (`ros2 bag info` shows no `/lidar_person_tracker/markers`) | The tracker and the follower run on the laptop as on the robot, only to draw them from the recorded scans: the strip, the walker's points, the start box and their panels. The side comes from the recording (`path_side.py`). What they work out goes to topics nobody reads (`/redraw/person/state`, `/redraw/drive_guard/cmd_vel`): the session keeps the robot's walker state. They draw with today's settings, not the robot's at the time: in the recordings of 15.12 the start box was 0.6 m to either side, now 1 m, so it turns green 2 s earlier than it did on the robot |
| A recording without the camera | Runs without it: "Camera not in the recording" |
| A walk still going when the recording ends | Not sent, as when the demo ended |

## Network

The robot joins ProFab or the hotspot, whichever it hears best: with the hotspot on next to it, the hotspot. The laptop must be on the same network. `demo.sh` finds the robot by its last address, the address ProFab has given it so far (192.168.1.105), or by trying every address of the laptop's network; it only takes a computer with the robot's ssh key, so never another group's robot. ROS on the laptop then talks to the robot's address directly (`ROS_STATIC_PEERS`), because ProFab drops the messages by which ROS finds other computers by itself.

| Situation | Result |
| --- | --- |
| Robot and laptop on ProFab | Found at 192.168.1.105 |
| Robot and laptop on the hotspot | The first time, found by trying the hotspot's addresses (14 on an iPhone); then at its last address |
| Robot and laptop on different networks | "Robot not found": switch the laptop over |
| The robot changes networks while on | Its drivers and guard start again with the new address (`network_changed.sh`; not yet tried). A demo running then stops following (no session for 3 s), and a minute later the follower, the tracker, the camera and the recording end |

`wifi.sh` asks for the hotspot's name and password and keeps them only on the robot. The new settings take effect at once; unless you type `yes` within 2 minutes, it goes back to the old ones, also when the ssh connection drops. The phone's hotspot must allow WPA2 ("Maximize Compatibility" on an iPhone). An iPhone shows its hotspot to the robot only while its Personal Hotspot screen is open: keep it open next to the robot while the robot starts. The robot picks a network when it connects and stays on it. It takes the address each network gives it; with no fixed router left, it should have internet on the hotspot (to install packages; not yet tried).

## Camera

`camera.yaml`: 640×480, 10 frames per second, JPEG quality 70: about 0.25 MB/s over the Wi-Fi. At 15 per second and the default quality 95 it was 0.7 MB/s, and on the lab's shared Wi-Fi the scans and the speed commands then came late. The recording is made on the robot, so the frames cross the Wi-Fi only once, to the laptop's step count. Each viewer of the frames on the laptop takes another copy over the Wi-Fi: RViz's demo view, or the camera ticked in the full view.

## Tests

`bash -n` and `shellcheck` on the scripts, `systemd-analyze verify` on the services, `ament_flake8` and `ament_pep257` on `camera_video.py` and `path_side.py`. `bash test_robot.sh` checks the `/cmd_vel` check with made-up answers of ROS and a clock that moves only while it waits: only the guard, seen on both sides, passes; a sender on the laptop or on the robot, a second guard, a robot whose ROS does not answer, and a guard found too late to settle are refused. It also checks the copying of recordings, with a folder on the laptop as the robot's home: a new recording is copied and then deleted there; one already on the laptop whole (a `.DS_Store` besides) is deleted there without copying it again; one that differs on the laptop, or whose checksums the robot does not give, stays there; after Ctrl+C nothing more is copied or deleted. And `replay.sh`: a recording found by its name or its folder, one that is not there refused, its camera seen in its metadata, and the wait for the session: played to at once when it listens, waited for when it takes a minute, given up after 90 s or as soon as the session ends. `demo.sh --replay` on the recording of 15.12 in the VM, in both views, with its drawings redrawn: the same three walks as in the demo, to the step and the 0.01 m/s; the strip, the green points and the start box as in the demo; no `/cmd_vel` or `/drive_guard/cmd_vel` at all while it ran; it stopped 3 s after the recording's end, nothing left running. `path_side.py` said left for the three demos of 15.12, as they were, and refused a recording of scans only. Ctrl+C typed in the middle, on a terminal, stopped all of it within 2 s; Space paused and resumed it. `camera_video.py` was tried on a recording of 15.12 (36 s, 322 frames): a 36 s video, and nothing for a recording without the camera; it has no automatic test, since it needs ROS and a recording. `demo.sh --sim` against the simulation, with the computer itself as the robot: it deploys, the robot follows the walker, Ctrl+C stops the services and copies the recording, a follower left running is stopped first, a second sender on `/cmd_vel` (`ros2 topic pub`) was refused with nothing started, and a follower whose session never came ended after a minute, with the tracker, its service, the camera's and the recording's. `wifi.sh`'s new settings checked with `netplan generate` on a copy of the robot's, and its keep or undo with `netplan` left out (yes, no, connection dropped). Not yet run on the robot: the steps below.

## Manual test on the real robot

Setup: the robot charged, parked beside a clear path, the laptop and the phone at hand.

1. `install.sh`, then switch the robot off and on. Expected after about a minute: `systemctl is-active turtlebot3_bringup drive_guard` on the robot says `active` twice.
2. Laptop on ProFab: `demo.sh left`. Expected: "Clock … s off" under 0.2 s, "Code the same as here" (or a deploy), "/cmd_vel only from the guard" (note how long after "Code" it comes: 10–15 s in the simulation), the battery, "Ctrl+C ends the demo", RViz with the walker's points once you walk.
3. Stand beside the robot, in the yellow box in RViz, until it turns green ("Ready: walk"), then walk: the robot follows. Ctrl+C. Expected: the robot stops at once, "Copying the recording demo_…", "Deleted demo_… on the robot: the copy here is whole.", "Making the camera's video of demo_…", and the recording in `RECORDINGS`, its video in its folder showing the walk. The first time, the recordings copied before are deleted on the robot too: `ssh ubuntu@<robot> ls ~/recordings` then shows nothing. `ros2 bag info` on it shows `/camera/image_raw/compressed` at about 10 per second.
4. During step 3, `ros2 param get /camera/usb_cam .image_raw.compressed.jpeg_quality` says 70, and `ros2 topic bw /camera/image_raw/compressed` about 0.25 MB/s.
5. `wifi.sh` at the robot; type `yes` when asked. Expected: "Kept". Switch the robot off, the hotspot on (on an iPhone, its Personal Hotspot screen open next to the robot), the laptop onto the hotspot, the robot on. `demo.sh left`. Expected: "Looking for the robot on this network...", then as in step 2.
6. With the demo of step 5 running, switch the hotspot off. Expected: the robot stops within 3 s (no session). Wait a minute, then with the laptop on ProFab: `ssh ubuntu@192.168.1.105 systemctl --user is-active walker_follower@left robot_camera` says `inactive` twice, and `journalctl --user -u walker_follower@left` there contains `Ending: no session for 60 s`. Run `demo.sh left` again on ProFab: it finds the robot there, and at its end (Ctrl+C) also copies the recording of step 5.
7. On ProFab, in a second terminal of the laptop, a sender of stops straight to the wheels: `ros2 topic pub -r 1 /cmd_vel geometry_msgs/msg/TwistStamped '{}'` (zero speed: the robot stands). Then `demo.sh left`. Expected within about 15 s: "Something other than the guard sends to /cmd_vel: /_ros2cli_… /drive_guard", and nothing starts on the robot. Ctrl+C in the second terminal, then `demo.sh left` starts.
8. The same with the sender on the robot: in an ssh terminal on the robot, `ros2 topic pub -r 1 /cmd_vel geometry_msgs/msg/TwistStamped '{}'`. Then `demo.sh left` on the laptop. Expected: refused as in step 7, and nothing starts on the robot. Ctrl+C in the ssh terminal.
9. After step 3: `ros2 bag info` on its recording lists `/lidar_person_tracker/markers`, `/lidar_person_tracker/panel`, `/walker_follower/markers` and `/walker_follower/panel`. Then, the robot still on, `demo.sh --replay <its name>`. Expected: in RViz the yellow box turning green and the walker's points as in step 3, the same walks in the terminal as in the demo, and the robot does not move.
10. `demo.sh left --view demo`. Expected: RViz shows the camera's picture beside the map, the robot's axes and both panels, without the grid and the start box. Stand still beside the robot where the box was in step 3 for 3 s, then walk: this view does not show when the robot is ready. Expected: the picture moves smoothly, and the walker's points keep up with you: RViz takes a second copy of the frames over the Wi-Fi (about 0.5 MB/s in all). If the points lag, show the full view in live demos, and the demo view in replays.

Passed on 2026-12-15: steps 1, 2 and 5, and step 3 as it was then (following, and copying the recording; the box in RViz, deleting on the robot and the video came after). Still to do: 3 as it is now, 4 and 6–10.
