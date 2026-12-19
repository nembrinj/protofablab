# 11. The camera finds the legs with YOLO

- Status: accepted
- Date: 2026-12-15, updated 2026-12-16 (YOLO11n instead of YOLOv8n) and 2026-12-17

## Context

`gait_monitor` counts steps from the ankles, hips and knees that a pose model finds in each frame of the robot's camera. The camera sits low on the robot and sees the walker from the hips down. Before this decision, the model was MediaPipe Pose Landmarker Lite, the default of the offline prototype.

In the lab on 2026-12-15, with the robot following, MediaPipe found a person in 0–1 % of the frames in most runs, and in 42 % in the best one. The frames reached the laptop in time; the model found nobody in them. MediaPipe first looks for a whole person, then for the joints.

## Decision

The default model is YOLO11n Pose (`model: yolo11n`), on the laptop's CPU. YOLO finds people from parts of the body and gives the joints it sees, each with a confidence.

YOLO against MediaPipe, on the same frames of the best run, replayed through `gait_monitor`:

| | MediaPipe Lite | YOLOv8n Pose |
| --- | --- | --- |
| A person found | 42 % of the frames judged | 78 % |
| Legs usable, per walk | 22 %, 36 %, 53 % | 49 %, 77 %, 77 % |
| Legs usable without a break of more than 0.5 s, in stretches of 3 s or more | 16 s of the 72 s walked | 47 s |
| Frames judged, of about 10 per second recorded | 90 % (live) | 87 % (replay in the VM) |

Which YOLO: the two smallest pose models, on the same frames, one after the other in the same VM:

| | YOLOv8n Pose | YOLO11n Pose |
| --- | --- | --- |
| Time per frame, alone on the CPU (median) | 110 ms | 98 ms |
| Frames judged in under 100 ms, the time a frame has at 10 per second | 0 % | 89 % |
| Frames judged, replay at the recorded speed | 93 % | 98 % |
| Legs usable, per walk | 49 %, 73 %, 78 % | 48 %, 77 %, 79 % |
| Legs usable without a break of more than 0.5 s, in stretches of 3 s or more | 49 s | 49 s |
| Steps counted over those stretches (the LiDAR: 19) | 41 | 42 |

Both see the legs equally well: two replays of the same recording with the same model already differ by a few points. YOLO11n is faster, so it skips fewer frames.

## Alternatives

| Alternative | Why not |
| --- | --- |
| Keep MediaPipe Lite | Finds no one in most frames of this camera |
| MediaPipe Full or Heavy | The same search for a whole person first; not tried on these frames |
| YOLOv8n Pose (the default from 2026-12-15 to 2026-12-16) | Sees the legs as well as YOLO11n, but takes longer than the 100 ms a frame has, so it skips more frames |
| A bigger YOLO (`s` and up) | About 3 times the computation of `n`: on this CPU it would judge about a third of the frames, and the step count breaks off after 0.5 s without usable legs |
| YOLO26n Pose | Newer, the same size, more accurate on Ultralytics' COCO benchmark (57.2 against 50.0 mAP); not in `walk_analysis`'s model list, not tried |
| The camera higher, to see the whole body | The legs would be smaller in the picture, and the mount would have to be redesigned and printed again |

## Consequences

- The laptop needs PyTorch for the CPU and Ultralytics (`scripts/setup_ros.sh` installs them, about 700 MB) and the `yolo11n-pose.pt` weights (`download-model --model yolo11n`).
- YOLO11n takes about the whole 100 ms a frame has: in the VM it judged 98 % of the frames of a replay, but 67 % in the live demo of 2026-12-16, with RViz on the same CPU. Frames it has no time for are skipped, not queued.
- YOLO's confidence is not MediaPipe's visibility; `min_visibility` (0.5), the limit of the rule used then, is kept for both. `foot_motion` ([ADR 12](0012-the-camera-counts-steps-by-foot-motion.md)) uses 0.3.
- In the demo of 2026-12-16 the LiDAR counted 13 and 8 steps in the two walks. Beside the robot these are 9 and 8, the same as a count by hand; the other 4 are from walking into the start box. The camera saw the legs in 78 % and 58 % of the moving time and counted 9 and 4 steps there, about one fewer per walk than the LiDAR's rate gives for that time. The LiDAR stays the main count.
- Finding the legs is not yet counting the steps: on the recording in the tables above, the camera counted 51 steps per minute while it saw the legs, and the LiDAR 23 over the same time. A count by hand has since shown that the LiDAR was right; the rule that counted the camera's steps is replaced ([ADR 12](0012-the-camera-counts-steps-by-foot-motion.md)).
- The other models stay selectable: `model:=yolov8n` or `model:=lite` (MediaPipe), or `camera_model:=...` in the session.
