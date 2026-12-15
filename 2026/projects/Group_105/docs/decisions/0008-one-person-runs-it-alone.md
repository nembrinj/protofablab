# 8. One person runs and tests the robot alone

- Status: accepted
- Date: 2026-12-02, updated 2026-12-11

## Context

The robot is meant for a patient who does the walking exercise at home, alone. In the lab, most tests are done by one of us alone as well. The first manual tests of the driving asked for a second person next to the robot, ready to switch it off, and some asked for a second person to walk in the zone or to count the steps by hand. A test that needs two people is not done when one is in the lab, and it checks a setup that does not exist at home.

## Decision

Every run of the robot and every manual test is written for one person, who is also the walker. A step that cannot be done alone says why, and gives the closest way to do it alone.

| Needed | Alone |
| --- | --- |
| Stop the robot while it drives beside you | Stop walking: it stops about 0.3 m ahead of you. Step away, out of its view: it stops within 0.5 s. You carry the laptop: Ctrl+C in the session's terminal stops it at once; with the laptop's Wi-Fi off it stops within 3 s, since it drives only while it hears the session ([ADR 2](0002-what-runs-on-robot-and-laptop.md)). Last resort: lift the robot (about 1 kg), wheels off the floor |
| The guard dies without its own stop (`kill -9`, a crash) | Its launch file starts it again, and the new guard sends a stop: 2.1 s after the kill on the robot, 0.45 s in the VM ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)) |
| A second person in the zone | A chair put on the path after the room is learned: for the LiDAR, a new thing on the path is a person |
| A hand step count and the time of a walk | A phone on a stand films the walk; the steps are counted from the video afterwards. The time comes from the recording |
| The gap between the walker and the robot, seen from the side | The same video, or `position_m` on `/person/state` in the recording |

## Consequences

- The laptop is carried at waist height, far above the LiDAR's scan plane (about 0.2 m), so it does not show in the scan.
- Still not covered when one person is alone with the robot:
  - Someone who steps into the robot from the side: the guard looks ahead and behind only.
  - The walker has no button to stop the robot, only the ways in the table. Walking away quickly may be hard for a patient.
  - If the guard and its launch file both die, nothing starts the guard again, and the driver keeps the last command.
- On the robot's Raspberry Pi the guard takes 2.1 s to start again (0.45 s in the VM): after a crash of the guard, the robot drives on about 0.4 m at 0.2 m/s, or 0.3 m at a slow walker's speed.
- A chair does not move: a second person walking with the walker is not tested alone. While the robot drives, the tracker cannot tell two people close together apart anyway ([ADR 5](0005-follow-the-walker-with-the-odometry.md)).
- Counting steps from a video takes longer than counting them live, but the count can be checked again.

## Alternatives considered

- **A second person at every run**: how the tests were written first. Not how the robot is used at home, and often nobody else is in the lab.
- **A wireless stop button for the walker**: needs hardware we do not have, and a node on the robot to read it. Kept for later.
- **A time limit in the TurtleBot3 driver or its board, so that a dead guard does not matter**: a change to someone else's code ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)).
