# 5. While the robot drives, the tracker follows the walker's points with the odometry

- Status: accepted
- Date: 2026-11-20, updated 2026-12-11

## Context

In stage 2 the robot drives beside the walker ([ADR 1](0001-robot-drives-beside-the-walker.md)). The tracker's static mode compares each scan with the scan of the empty room ([ADR 4](0004-find-the-walker-against-the-empty-room.md)). Once the robot moves, the room moves in the scan, and walls and furniture would look like people.

The robot counts its wheel turns: its odometry (`/odom`) says where it is and which way it faces, from where it started, in a fixed frame called odom. Odometry drifts slowly, but over a few seconds it is exact enough.

## Decision

The tracker gets a second mode, `driving`. The mode is chosen by hand with the `mode` setting, also while the tracker runs.

1. The walker is first found as in the static mode, while the robot still stands where it learned the empty room.
2. From then on, each scan is put into the odom frame with the robot's pose at the time of the scan, so the robot's own movement is taken out. Only the points within 0.6 m of where the walker should be belong to the walker: where they were last, moved on by their walking speed. Everything else is ignored. The scan of the empty room is placed in the odom frame as well, when following starts; points within 0.15 m of it are the room, not the walker, so the track cannot move onto the furniture the walker passes.
3. The directions of the path are fixed in the odom frame at that moment. The tracker reports the walker's position along the path from the robot, which the follower needs to keep the gap, and the walking speed over the floor, from the positions in the odom frame. The steps are counted as before.
4. When no points are near for 1.5 s, the walker is lost: long enough for the gaps of 1.0–1.4 s in the scans over the lab's Wi-Fi, while the walker, at 0.15 m/s, stays well within the 0.6 m searched around where they should be.
5. Once the walker is lost after the robot has moved, the tracker looks for them again on their own line, within 0.5 m to either side, against the room in the odom frame. Their line is where across the path they were seen most often while followed, not where they were last: they may have walked away across the path. The tracker follows each group of points on the line from scan to scan, and takes one for the walker once it has seen it in 5 scans in a row (about 0.5 s) and it is within 1 m of where they were lost, or has been 0.2 m along the path from where it was first seen in 5 scans in a row: it walks. If more than one group fits, it takes none. Until 2026-12-11 it found them again only with the empty room, after the robot was parked and the room learned again by hand: nobody did that during a walk, so the session stopped there.

In both modes, the empty room is only used while the odometry shows the robot within 5 cm and about 6° of where it learned it. Otherwise, unless it looks for a lost walker (5), the tracker reports nobody and asks for the room to be learned again. This check uses the last pose the odometry gave, so a message that comes late over Wi-Fi does not matter. Without any odometry, the robot is taken to be parked.

## Consequences

- No map is needed, and nothing has to be set up for each room.
- The walker must be found before the robot drives: the session starts with the robot parked and the path clear.
- Anything within 0.6 m of the walker that was not there when the room was learned is taken as part of them: a chair moved in later, a part of the room the robot only sees once it has driven on, a second person right next to them. A second person further away is ignored, not counted, so in driving mode the tracker reports one person or nobody.
- The first recording on the real robot (2026-11-27) showed why the room has to be left out. Before that, the track moved onto a corner of the room as the walker passed it, stayed there for about 20 s and reported a person standing still, while the walker had walked on; a follower would have kept its distance to that corner. With the room left out, the same recording follows the walker from the moment they are found until the odometry stopped, beside the robot, at its speed. From a margin of 3 cm up the result is the same; 0.15 m leaves room for the noise of the LiDAR and the odometry.
- Following uses the odometry only from one scan to the next, so slow drift does not matter. A wheel that slips makes the walker jump; if the jump is bigger than 0.6 m, the walker is lost. When no odometry arrives for 1 s, for example while the Wi-Fi stalls, the walker is lost too.
- When the walker is lost while the robot drives, the tracker does not guess. The follower must stop; once the walker is found again, it waits for them to stand beside the robot.
- The room in the odom frame only holds what the robot saw where it learned it. Something still on the walker's line that it only sees once it has driven on, a bag, a chair, the end of the room, is taken for the walker if it is within 1 m of where they were lost. Further away it is not taken, and does not hide the walker either. Taken for the walker, it holds the track until the room is learned again; the follower does not drive, since it never walks.
- In replays of four lab recordings with the robot driving, the walker was lost 12 times after the robot had moved, and someone was found again each time, after 0.1–32 s, within 1 m of where they were lost. Whether it was the walker each time is not known: where the tracker that ran live still followed the walker, the replay found them twice (within 0.3 m) and once something 0.9 m away from them; once the camera showed only a bag on the floor. In the simulation, a walker who left the LiDAR's view and came back 2 m from where they were lost was found again once they walked, and followed again after they stood beside the robot.
- The LiDAR sits a few centimetres from the robot's centre; this is ignored.
- The heading in the odometry can drift a little while the robot stands still, so the turn limit is wider than the distance limit. A robot turned by less than that, for example by a bump, is not noticed. In the first following run on the real robot (2026-12-02), the odometry's heading matched the scans of the room within 4° over 108 s, while the robot itself turned by 44°. Since then the follower turns the robot back to the path's direction fixed here ([ADR 9](0009-the-follower-holds-the-heading.md)).
- In that recording, the odometry takes the robot's own movement out: the corner kept a speed over the floor of 0.00 ± 0.05 m/s while the robot drove towards it, and the walker beside the robot 0.15 m/s, the robot's speed. More drives recorded beside a walker, with `/scan` and `/odom`, set the radius and the time.
- Choosing the mode by hand keeps the behaviour easy to predict while it is tested.

## Alternatives considered

- **A SLAM map, and comparing each scan with it**: needs a good map of each room before the first session.
- **Recognise legs by their shape**: as in [ADR 4](0004-find-the-walker-against-the-empty-room.md), too few points per leg.
- **Take the robot's movement out by matching each scan with the one before**: needs no odometry, but is harder to build, and fails along long, plain walls.
- **Keep only the points that moved since the last scan**: also finds the walker, but loses them as soon as they stand still.
- **Keep only the points on the watched strip while following**: would not help with a chair on the path, and the walker often leaves the strip at its ends.
- **Give up a track that stands still for long**: the walker also stands still, at the turns and when they stop.
- **Switch the mode automatically when the odometry shows the robot moving**: one setting less, but harder to predict while testing.
