"""Recorded video -> YOLO pose -> skeleton + step counting -> debug video and CSV.

Every frame is judged, by the video's own clock, so the result does not depend on
CPU speed. Needs ffmpeg. Two step counters:

    foot_motion   (default) foot motion relative to the floor, from optical flow;
                  see foot_motion.py. Ignores the robot turning and keypoint jumps.
    ankle_spread  the earlier distance-between-ankles counter (streaming.py).

    python -m walk_analysis.video_steps data/demo.mp4 --model yolo11n

Writes to outputs/<video>_<model>_<algorithm>/:
    ..._debug.mp4   skeleton, step count, cadence, foot region and motion graph;
                    flashes green on each step
    ..._skeleton.mp4  only the video and the skeleton, no text or graph; a normal,
                      high-quality H.264 MP4 that plays everywhere, VS Code included.
    ..._steps.csv   one row per counted step
    ..._frames.csv  one row per frame (pose, legs, foot motion, steps, cadence)
"""

import argparse
from collections import deque
import csv
import math
from pathlib import Path
import shutil
import subprocess
import time

import cv2
import numpy as np

from .foot_motion import FootMotionConfig, FootMotionGait
from .paths import OUTPUT_DIR, PROJECT_ROOT
from .pose_models import PoseDetector
from .streaming import ANKLE, StreamConfig, StreamingGait

ALGORITHMS = ('foot_motion', 'ankle_spread')
FLASH_S = 0.25   # how long the frame border stays green after a step
GRAPH_S = 8.0    # seconds of foot motion shown in the debug graph
GRAPH_H = 110    # height of the graph strip below the video
# Lines between the points the pose models fill in (MediaPipe numbering).
EDGES = [(11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23), (12, 24),
         (23, 24), (23, 25), (25, 27), (24, 26), (26, 28)]


def draw_skeleton(frame, points, min_visibility):
    """Only the skeleton: legs orange, upper body green, joints white. Draws in place."""
    h, w = frame.shape[:2]
    seen = [p.visibility >= min_visibility for p in points]
    for a, b in EDGES:
        if a < len(points) and b < len(points) and seen[a] and seen[b]:
            colour = (66, 173, 255) if a >= 23 else (153, 232, 99)
            cv2.line(frame, (int(points[a].x * w), int(points[a].y * h)),
                     (int(points[b].x * w), int(points[b].y * h)), colour, 3)
    for i in (11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28):
        if i < len(points) and seen[i]:
            cv2.circle(frame, (int(points[i].x * w), int(points[i].y * h)), 5, (255, 255, 255), -1)
    return frame


def draw(frame, points, gait, fps, flash, min_visibility):
    """Skeleton, legs orange, plus a text panel with steps and cadence."""
    h, w = frame.shape[:2]
    draw_skeleton(frame, points, min_visibility)
    cadence = '--' if math.isnan(gait.cadence_spm) else f'{gait.cadence_spm:.0f}'
    legs = 'legs OK' if gait.legs_visible else ('NO POSE' if not gait.pose_detected
                                                 else 'legs not visible')
    lines = [f'Steps: {gait.steps}   Cadence: {cadence} steps/min',
             f'{legs}   {fps:.1f} fps']
    cv2.rectangle(frame, (0, 0), (w, 70), (0, 0, 0), -1)
    for row, text in enumerate(lines):
        cv2.putText(frame, text, (10, 28 + row * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (255, 255, 255), 2, cv2.LINE_AA)
    if flash:
        cv2.rectangle(frame, (0, 0), (w - 1, h - 1), (0, 255, 0), 12)
    return frame


def _encoder(path, width, height, fps, crf=23):
    """Browser/VS Code playable H.264 MP4, fed raw BGR frames on stdin.

    crf: quality, lower is better; 23 is FFmpeg's default, 12 looks like the original.
    """
    command = ['ffmpeg', '-y', '-loglevel', 'error',
               '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{width}x{height}',
               '-r', str(fps), '-i', '-', '-an', '-c:v', 'libx264', '-crf', str(crf),
               '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
    return subprocess.Popen(command, stdin=subprocess.PIPE)


def _round(value, digits=3):
    return '' if value is None or not math.isfinite(value) else round(value, digits)


def _motion_graph(width, history, steps, stamp, config):
    """Strip with the foot motion of the last GRAPH_S seconds; thresholds dashed, steps green."""
    image = np.zeros((GRAPH_H, width, 3), np.uint8)
    w, top, bottom, top_value = width, 22, GRAPH_H - 8, 3.0

    def x_of(t):
        return int(w - (stamp - t) / GRAPH_S * w)

    def y_of(v):
        return int(bottom - min(v, top_value) / top_value * (bottom - top))

    for value, colour in ((config.motion_on, (0, 200, 255)), (config.motion_off, (120, 120, 120))):
        for x in range(0, w, 12):
            cv2.line(image, (x, y_of(value)), (x + 6, y_of(value)), colour, 1)
    for t in steps:
        if stamp - t <= GRAPH_S:
            cv2.line(image, (x_of(t), top), (x_of(t), bottom), (0, 255, 0), 2)
    points = [(x_of(t), y_of(v)) for t, v in history if math.isfinite(v)]
    for a, b in zip(points, points[1:]):
        if b[0] - a[0] < w * 0.05:   # do not bridge gaps without legs
            cv2.line(image, a, b, (255, 255, 255), 2)
    cv2.putText(image, f'foot motion vs floor, last {GRAPH_S:.0f} s (shank/s): white; '
                'step threshold: dashed; step: green', (8, 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    return image


def analyze_video(video, model='yolo11n', model_dir=PROJECT_ROOT / 'models', output_dir=None,
                  algorithm='foot_motion', config=None, progress_every_s=10.0,
                  skeleton_video=True):
    """Process every frame of `video`.

    Returns a dict: video, skeleton_video (None if not written), steps_csv, frames_csv
    (paths), total_steps, total_frames, fps, duration_s and algorithm.
    """
    if algorithm not in ALGORITHMS:
        raise ValueError(f'algorithm must be one of {ALGORITHMS}')
    if shutil.which('ffmpeg') is None:
        raise RuntimeError('ffmpeg is needed to write the videos: sudo apt install ffmpeg')
    video = Path(video)
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise FileNotFoundError(f'Cannot open {video}')
    fps = capture.get(cv2.CAP_PROP_FPS) or 15.0
    total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) or None
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    width, height = width - width % 2, height - height % 2  # libx264 needs even sizes

    name = f'{video.stem}_{model}_{algorithm}'
    output_dir = Path(output_dir or OUTPUT_DIR / name)
    output_dir.mkdir(parents=True, exist_ok=True)
    paths = dict(video=output_dir / f'{name}_debug.mp4',
                 skeleton_video=output_dir / f'{name}_skeleton.mp4' if skeleton_video else None,
                 steps_csv=output_dir / f'{name}_steps.csv',
                 frames_csv=output_dir / f'{name}_frames.csv')

    flow_based = algorithm == 'foot_motion'
    if flow_based:
        config = config or FootMotionConfig()
        counter = FootMotionGait(config)
        min_visibility = config.min_score
    else:
        config = config or StreamConfig()
        counter = StreamingGait(config)
        min_visibility = config.min_visibility
    detector = PoseDetector(model, model_dir)
    encoder = _encoder(paths['video'], width, height + (GRAPH_H if flow_based else 0), fps)
    clean = _encoder(paths['skeleton_video'], width, height, fps, crf=12) if skeleton_video else None
    steps_file = paths['steps_csv'].open('w', newline='', encoding='utf-8')
    frames_file = paths['frames_csv'].open('w', newline='', encoding='utf-8')
    steps_csv, frames_csv = csv.writer(steps_file), csv.writer(frames_file)
    steps_csv.writerow(['step_no', 'time_s', 'frame', 'confirmed_time_s', 'confirmed_frame', 'foot',
                        'interval_s', 'step_cadence_spm', 'rolling_cadence_spm', 'prominence',
                        'model', 'algorithm', 'run_id'])
    frames_csv.writerow(['frame', 'time_s', 'pose_detected', 'legs_visible', 'foot_motion',
                         'steps', 'cadence_spm', 'left_ankle_x', 'left_ankle_y', 'left_ankle_score',
                         'right_ankle_x', 'right_ankle_y', 'right_ankle_score'])

    index, previous_step, flash_until = 0, None, -1.0
    history, step_times = deque(), []
    started = last_print = time.monotonic()
    gait = None
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            frame = frame[:height, :width]
            stamp = index / fps  # the video's clock, not the wall clock
            points = detector.detect(frame, int(stamp * 1000))
            if flow_based:
                gait, events = counter.update(stamp, frame, points)
                motion = counter.motion
            else:
                gait, events = counter.update(stamp, points, width / height)
                motion = math.nan
            for event in events:
                interval = event.stamp_s - previous_step if previous_step is not None else None
                steps_csv.writerow([
                    event.event_id, _round(event.stamp_s), round(event.stamp_s * fps), _round(stamp),
                    index, event.foot, _round(interval),
                    _round(60 / interval, 1) if interval else '', _round(gait.cadence_spm, 1),
                    _round(event.prominence), model, counter.algorithm, event.run_id])
                previous_step = event.stamp_s
                step_times.append(event.stamp_s)
                flash_until = stamp + FLASH_S
            left = points[ANKLE[0]] if points else None
            right = points[ANKLE[1]] if points else None
            frames_csv.writerow([
                index, _round(stamp), int(gait.pose_detected), int(gait.legs_visible),
                _round(motion), gait.steps, _round(gait.cadence_spm, 1),
                *(('', '', '') if left is None else (_round(left.x, 4), _round(left.y, 4), _round(left.visibility))),
                *(('', '', '') if right is None else (_round(right.x, 4), _round(right.y, 4), _round(right.visibility)))])

            if clean is not None:
                clean.stdin.write(draw_skeleton(frame.copy(), points, min_visibility).tobytes())
            image = draw(frame.copy(), points, gait, fps, stamp < flash_until, min_visibility)
            if flow_based:
                if counter.region is not None:
                    x0, y0, x1, y1 = (int(v) for v in counter.region)
                    cv2.rectangle(image, (x0, y0), (x1, y1), (255, 200, 0), 1)
                history.append((stamp, motion))
                while history and stamp - history[0][0] > GRAPH_S:
                    history.popleft()
            cv2.putText(image, f'{model} + {counter.algorithm}  t={stamp:6.1f}s  frame {index}',
                        (10, height - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            for point, label in ((left, 'L'), (right, 'R')):
                if point is not None and point.visibility >= min_visibility:
                    cv2.putText(image, label, (int(point.x * width) + 8, int(point.y * height)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            if flow_based:
                image = np.vstack([image, _motion_graph(width, history, step_times, stamp, config)])
            encoder.stdin.write(image.tobytes())

            index += 1
            now = time.monotonic()
            if progress_every_s and now - last_print >= progress_every_s:
                last_print = now
                of = f'/{total}' if total else ''
                print(f'frame {index}{of}  steps {gait.steps}  '
                      f'({index / (now - started):.1f} frames/s)', flush=True)
    finally:
        capture.release()
        detector.close()
        steps_file.close()
        frames_file.close()
        encoder.stdin.close()
        if clean is not None:
            clean.stdin.close()
        if encoder.wait() or (clean is not None and clean.wait()):
            raise RuntimeError('FFmpeg could not encode the debug video')

    steps = gait.steps if gait else 0
    print(f'Done ({counter.algorithm}): {steps} steps in {index / fps:.1f} s of video '
          f'({index} frames, {time.monotonic() - started:.0f} s to process).')
    for key, path in paths.items():
        if path is not None:
            print(f'  {key:14s} {path}')
    return dict(paths, total_steps=steps, total_frames=index, fps=fps, duration_s=index / fps,
                algorithm=counter.algorithm)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('video', type=Path)
    parser.add_argument('--model', default='yolo11n', choices=['yolo11n', 'yolov8n'])
    parser.add_argument('--algorithm', default='foot_motion', choices=ALGORITHMS)
    parser.add_argument('--model-dir', type=Path, default=PROJECT_ROOT / 'models')
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args(argv)
    analyze_video(args.video, args.model, args.model_dir, args.output_dir, args.algorithm)


if __name__ == '__main__':
    main()
