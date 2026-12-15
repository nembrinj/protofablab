# 9. The follower holds the robot's heading with the odometry

- Status: accepted
- Date: 2026-12-07

## Context

The follower drives the robot straight along the path, forward and backward ([ADR 1](0001-robot-drives-beside-the-walker.md)). It sent only a forward speed, no turn. In the first following run on the real robot (2026-12-02, `lab_follow_2`), the robot turned by itself while it drove: 40° clockwise by the odometry after 10.7 m of driving, 0.56 m nearer the walker's line. Fitting later scans of the room onto the first one gives the same turn, a little more: −31.5°, −34.6°, −38.3° and −44.2° at 39, 72, 85 and 108 s, where the odometry said −29.9°, −31.5°, −35.3° and −40.3°. So the turn was real, about 4° per metre driven, and the odometry saw it. Turned that much, the robot drives towards the walker's line, and `drive_guard` only looks ahead and behind; on 2026-12-02 it also backed towards something beside its start. The demo walk drives about 7 m: about 25° without a correction. The professor suggested on 2026-12-03 to correct the heading with a turn.

## Decision

While it follows, the follower turns the robot back to the heading it had in the odometry while it stood where it found the walker. That is the direction in which the tracker fixed the path ([ADR 5](0005-follow-the-walker-with-the-odometry.md)), and the robot is placed parallel to the path.

| | |
| --- | --- |
| Turn | 1 /s × how far it is turned from that heading, at most 0.1 rad/s (6° per second) |
| Turned by 1° or less | No turn: the robot does not get a turn command on every scan, and the guard sees a plain stop |
| Before it drives, when it stops because the walker is not seen, when the walker is lost | No turn |
| No odometry for 0.5 s | No turn, and a warning |
| `hold_heading:=false` in the session's launch command | No turn, as before |

The limit is far above the drift (under 1° per second at the robot's top speed) and well below what the guard lets through (1 rad/s). The guard needs no change: it passes turns, also while it blocks driving.

## Consequences

- The drift no longer builds up. With a drift of 4° per metre, the robot stays turned by about 1°, its tolerance: in the tests, 8 cm off its line after 4.8 m, against 20° and 0.83 m without the correction.
- What the robot has already moved sideways stays: it does not drive back to its line.
- It trusts the odometry's heading. On 2026-12-02 that matched the scans within 4° over 108 s; a part of a turn that the odometry misses stays. If the odometry's heading drifted while the robot did not turn, the robot would turn away from the path; the tracker would then be wrong as well, as it puts the scans into the odometry's frame.
- A robot knocked off its heading turns back within a few seconds: in the simulation, knocked by 14° in the middle of the `demo` walk, it was back to 3° after 3 s and within 1° after 5 s, 8 cm nearer the path; both walks were measured as before. Without the correction, the same knock left it turned by 18°, 0.78 m nearer the path 20 s later.
- On the real robot on 2026-12-09, the heading stayed within 3.3° over 6.45 m of driving (forward, back, forward again); the room's scans agree with the odometry within 0.5°. On 2026-12-02, without the correction: 44°. `hold_heading:=false` gives the robot of 2026-12-02 back.

## Alternatives considered

- **Keep the side distance to the walker**: the scan shows how far the walker is to the side, but the walker also moves sideways, so the robot would steer towards and away from a person. It could come on top of the heading, to bring the robot back to its line.
- **Match each scan with the room to find the heading**: does not need the odometry's heading, but is harder to build, and fails along long, plain walls (as in ADR 5).
- **A SLAM map and Nav2's localisation while following**: needs a map of each room, and Nav2 driving next to the walker ([ADR 7](0007-drive-to-the-spot-with-nav2.md) keeps Nav2 to driving to the spot).
- **No correction, the robot put back on its mark between walks**: on 2026-12-02 it had turned 30° within 30 s.
