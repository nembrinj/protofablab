# 10. One command on the laptop starts the demo

- Status: accepted
- Date: 2026-12-11

## Context

A demo with the robot took a terminal for each part: the robot's clock (with the password), the bringup, the guard, the camera, the tracker and the follower on the robot, the session and a recording on the laptop. Each had its own settings, and the laptop had to be told the robot's address for ROS to find it on ProFab. Shown to the professors on 2026-12-11, on ProFab shared with all groups, this was slow and hard to follow; they asked for a single command, and whether an app could start it.

ProFab is shared by every group and drops the messages by which ROS finds other computers. A phone's hotspot is the walker's own network, as at home, but gives the robot another address each time.

## Decision

- The robot starts its drivers and the guard at boot, and again when they die (systemd services, installed once with `install.sh`).
- One script on the laptop, `ros2_ws/robot/demo.sh left|right`, does the rest: it finds the robot, sets its clock, copies and builds the robot's code when it differs from the laptop's, starts the tracker and the follower, the camera and a recording on the robot, and the session on the laptop. Ctrl+C stops all of them, the follower first, and copies the recording to the laptop; once the copy there is whole, it is deleted on the robot, and the camera's video is made next to it.
- The tracker, the follower, the camera and the recording are the robot user's own services, started over ssh: they keep running when the ssh connection drops for a moment, and the follower still drives only while the session runs (3 s without it and it stops). After a minute without the session, counted from its start too, the follower ends, and the tracker, the camera and the recording with it: a demo that could no longer reach the robot at its end left them running, and they would follow the walker in a later session.
- `demo.sh` starts nothing on the robot while anything but the guard sends to the wheels (`/cmd_vel`), on the laptop or on the robot: a teleop or a test left running there would drive the robot past the guard ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)).
- The robot knows ProFab and the hotspot (`wifi.sh`) and joins whichever it hears best. `demo.sh` looks for it on the laptop's network: its last address, the address ProFab has given it so far, then every address of the network. It only takes a computer that our ssh key gets into, with the host key it had the first time and the file `install.sh` leaves, so it never starts anything on another group's robot.
- The camera sends 10 frames per second at JPEG quality 70, about a third of the Wi-Fi it took at 15 and 95, and the recording is made on the robot, so the frames cross the Wi-Fi once.

## Consequences

- One command and one Ctrl+C for a demo; the side of the path is the only choice.
- Setup once per robot: an ssh key, `deploy.sh --robot <address>` for the first time, `install.sh`, and `wifi.sh` for the hotspot, at the robot.
- The laptop needs its own settings for the dashboard's address and the camera's Python environment, in a file outside the repository.
- The check of `/cmd_vel` adds 10–15 s to the start (in the simulation; not yet timed on the robot). It does not always see a sender on a third computer, and nothing started after it.
- Searching a network takes a few seconds; on a network bigger than about 1000 addresses `demo.sh` needs `--robot`.
- When the robot changes networks while on, its drivers and guard start again with the new address (if the robot has `networkd-dispatcher`); a running demo has to be started again.
- A session started by hand must start within a minute of the follower. A demo that loses the robot for more than a minute has to be started again.
- Run on the robot on 2026-12-15, on ProFab and on a phone's hotspot: steps 1–3 and 5 of the [README](../../ros2_ws/robot/README.md#manual-test-on-the-real-robot)'s manual test passed; 4 and 6–8 are still to do. In the simulation, with the computer itself as the robot, `demo.sh --sim` started, followed and stopped as on the robot.

## Alternatives considered

- **The follower runs until `demo.sh` stops it** (until 2026-12-15): a demo that lost the robot at its end left it running, and it followed the walker in any later session on the robot's `ROS_DOMAIN_ID`, a session started by hand too.
- **The follower follows only the session that started it**: `/session/running` would have to carry an ID, a change of the topics between the robot and the laptop, and a session started by hand has none.
- **A time limit on the robot's service** (systemd's `RuntimeMaxSec`): it ends a long demo too, and a left-over follower no sooner.
- **An app with a button**: what the professors asked about. It would run the same steps; the script comes first, a button can call it later.
- **One launch file for both computers**: ROS 2 launch cannot start programs on another computer.
- **Everything on the robot at boot, the follower included**: the side of the path changes from demo to demo, and the camera and the recording would run when nobody walks.
- **Docker on the robot and the laptop**: the same start-up steps, plus images for the Raspberry Pi.
- **A small travel router of our own**: one more device to carry and power; not wanted.
- **The robot's name on the network (mDNS)**: every group's robot is called `ubuntu`.
- **NetworkManager on the robot, to prefer the hotspot**: replaces how the robot's network is set up, with more to go wrong; switching the hotspot on next to the robot has the same effect.
