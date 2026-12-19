# 12. The camera counts steps by foot motion

- Status: accepted
- Date: 2026-12-19

## Context

`gait_monitor` counted a step each time the ankles that YOLO finds opened wide and closed again (`ankle_spread`). YOLO's ankle points often jump from one foot to the other, so it also counted steps while the walker stood. `walk_session` hid part of them: it kept only the camera steps at moments when the LiDAR measured the walker moving.

That filter does not work for slow walks. The LiDAR sees the legs near the floor, and a slow walker stands on both feet between two steps. So its speed goes up and down with each step, and the filter also drops real steps, depending on when in the step a rule times it.

## Decision

- The camera's rule is `foot_motion`, written by Matin Mahmoudzadeh. It measures in the image how the feet move against the floor; one step is one swing of a foot ([how](../../ros2_ws/src/gait_monitor/README.md#how-it-counts-steps)). YOLO only says where the feet are, so its jumping points matter little, and a foot on the floor stays still also when the robot moves.
- The filter is gone. The LiDAR says when a walk starts and ends; every camera step in between counts.

Both rules without the filter, on the same YOLO11n points, with only the frames that were judged live:

| Steps | By hand | LiDAR | `foot_motion` | `ankle_spread` |
| --- | --- | --- | --- | --- |
| Recording of 2026-12-15, four walks | 6, 7, 8, 6 (27 clear steps; 3 turns and the end left out) | 7, 8, 9, 7 | 5, 8, 8, 6 | 8, 20, 15, 25 |
| Final demo, the walk there beside the robot | 9 | 9 | 8 | 9 |
| Final demo, the walk back | 8, or 7: a wheel broke at the last one | 8 | 8 | 4 |

Equal numbers can be luck, so the steps were also matched one by one, within 0.8 s: on 2026-12-15 with the steps counted by hand, in the demo with the LiDAR's.

| | `foot_motion` | `ankle_spread` |
| --- | --- | --- |
| Recording of 2026-12-15 | 25 of 27 found, 2 others counted | 20 of 27 found, 48 others |
| Final demo, the walk there | 7 of 9, 1 other | 8 of 9, 1 other |
| Final demo, the turn (0 from the LiDAR, not counted by hand) | 2 others | 2 others |
| Final demo, the walk back | 6 of 8, 2 others | 2 of 8, 2 others |

Replayed through the whole system, with 90 % of the frames judged, `foot_motion` counted 6 steps on the demo's walk there, 3 at the turn and 8 on the walk back. So on the walk there `ankle_spread` was better; `foot_motion` is better while the walker stands, and on the walk back.

## Alternatives

| Alternative | Why not |
| --- | --- |
| Keep `ankle_spread` and the filter | Shows 5, 6 and 5 steps for the first three walks of 2026-12-15, where the LiDAR has 7, 8 and 9: near it only by chance, as it leaves out real steps and keeps false ones |
| `foot_motion` with the filter | Shows 1, 1 and 0 steps for them: it times a step at the landing, when the LiDAR's speed, taken over the last second, is still low |
| Filter out only the stops of 3 s or more | Not needed: `foot_motion` hardly counts while the walker stands |

## Consequences

- The rule needs the frame, not only the points. Measuring the motion takes about 11 ms a frame, on top of YOLO11n's 98 ms.
- It needs frames close together. When the laptop is busy and the node skips frames, it misses swings: on the recording of 2026-12-15 it counts 28 steps with every frame judged, 17–20 with 63 % of them and 3–6 with half. `ankle_spread` hardly changes. A smaller picture for YOLO (480 instead of 640) is a third faster and helps there, but finds one step fewer on the demo's walk there, so it stays at 640.
- One ankle with a score of 0.3 is enough to find the feet, where `ankle_spread` needs both knees and both ankles at 0.5. So the coverage is higher, and it is now a part of the whole walk, not of the moving time.
- The camera's steps per minute are per minute of the LiDAR's walking time, times the coverage. On these walks they are 2 to 21 higher than the LiDAR's, or 6 lower; one step more or less changes them by about 6.
- `ankle_spread` stays selectable (`algorithm:=ankle_spread`, in the session `camera_algorithm:=...`), to compare. Without the filter, its false steps show.
- Checked on two recordings of one walker in one room, seen from the side. The LiDAR stays the main count.
