# 11. The camera finds the legs with YOLO

- Status: accepted
- Date: 2026-12-15

## Context

`gait_monitor` counts steps from the ankles, hips and knees that a pose model finds in each frame of the robot's camera. The camera sits low on the robot and sees the walker from the hips down. Until now the model was MediaPipe Pose Landmarker Lite, the default of the offline prototype.

In the lab on 2026-12-15, with the robot following, MediaPipe found a person in 0–1 % of the frames in most runs, and in 42 % in the best one. The frames reached the laptop in time; the model found nobody in them. MediaPipe first looks for a whole person, then for the joints.

## Decision

The default model is YOLOv8n Pose (`model: yolov8n`), on the laptop's CPU. YOLO finds people from parts of the body and gives the joints it sees, each with a confidence.

The same frames of the best run, replayed through `gait_monitor`:

| | MediaPipe Lite | YOLOv8n Pose |
| --- | --- | --- |
| A person found | 42 % of the frames judged | 78 % |
| Legs usable, per walk | 22 %, 36 %, 53 % | 49 %, 77 %, 77 % |
| Legs usable without a break of more than 0.5 s, in stretches of 3 s or more | 16 s of the 72 s walked | 47 s |
| Frames judged (10 per second sent) | 90 % (live) | 79 % (replay in the VM) |

## Alternatives

| Alternative | Why not |
| --- | --- |
| Keep MediaPipe Lite | Finds no one in most frames of this camera |
| MediaPipe Full or Heavy | The same search for a whole person first; not tried on these frames |
| YOLO11n Pose | The same kind of model, not compared on these frames; YOLOv8n is the one we have numbers for |
| The camera higher, to see the whole body | The legs would be smaller in the picture, and the mount would have to be redesigned and printed again |

## Consequences

- The laptop needs PyTorch for the CPU and Ultralytics (`scripts/setup_ros.sh` installs them, about 700 MB) and the `yolov8n-pose.pt` weights (`download-model --model yolov8n`).
- YOLO takes longer per frame: in the VM it judged 79 % of the frames, against 90 % for MediaPipe live. Frames it has no time for are skipped, not queued.
- YOLO's confidence is not MediaPipe's visibility; `min_visibility` (0.5) is kept for both.
- Not yet shown: that the steps are counted right. In the same run the step counts per walk were 5, 13, 18 with YOLO, 6, 10, 12 with MediaPipe, and 7, 8, 9 from the LiDAR. On the stretches where YOLO saw the legs without a break, it counted 47 steps per minute and the LiDAR 23 over the same time; at the walker's 0.3–0.4 m/s, 23 per minute would be steps of about 0.8 m, so the LiDAR may miss steps while the robot drives. A hand count from the video decides (manual test step 3 in `gait_monitor`). With legs usable in under 90 % of a walk, no walk counts yet (`camera_valid`).
- MediaPipe stays selectable: `model:=lite`, or `camera_model:=lite` in the session.
