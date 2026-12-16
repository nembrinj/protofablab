"""Live robot camera -> pose model -> skeleton, steps and cadence in the browser.

No ROS needed. The robot serves its newest JPEG with scripts/robot_camera.py,
SSH forwards it to http://127.0.0.1:8081/frame.jpg, and this module runs the
pose model on each new frame, counts steps with walk_analysis.streaming, and
shows the result at http://127.0.0.1:8765. For a test without the robot, give a
video file or a webcam index as the source instead.

    python -m walk_analysis.robot_live --model-dir models
    python -m walk_analysis.robot_live --model-dir models --source data/walk.mp4
"""

import argparse
from dataclasses import asdict
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
from urllib.request import urlopen

import cv2
import numpy as np

from .foot_motion import FootMotionGait
from .pose_models import PoseDetector
from .streaming import StreamingGait

ROBOT_URL = 'http://127.0.0.1:8081/frame.jpg'
# Lines between the points the pose models fill in (MediaPipe numbering).
EDGES = [(11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23), (12, 24),
         (23, 24), (23, 25), (25, 27), (24, 26), (26, 28)]
PAGE = b"""<!doctype html><meta charset="utf-8"><title>Group 105 live steps</title>
<style>body{margin:0;background:#111;color:#eee;font:16px system-ui;text-align:center}
img{max-width:100%;max-height:92vh}</style>
<p>Group 105 &middot; robot camera &rarr; pose &rarr; steps</p><img src="/live.mjpg">"""


class FrameSource:
    """Newest frame from the robot URL, a video file, or a webcam index."""

    def __init__(self, source):
        self.url = source if source.startswith('http') else None
        self.capture = None
        self._last_jpeg = None
        self.fps = None
        if self.url is None:
            self.capture = cv2.VideoCapture(int(source) if source.isdecimal() else source)
            if not self.capture.isOpened():
                raise SystemExit(f'Cannot open {source}')
            if not source.isdecimal():
                self.fps = self.capture.get(cv2.CAP_PROP_FPS) or 15.0

    def read(self):
        """Return a new frame, None if the robot has no new one yet; raise at the end."""
        if self.capture is not None:
            ok, frame = self.capture.read()
            if not ok:
                raise EOFError('end of video')
            return frame
        with urlopen(self.url, timeout=3) as response:
            jpeg = response.read(5_000_001)
        if jpeg == self._last_jpeg:
            return None  # the robot has not taken a newer picture yet
        self._last_jpeg = jpeg
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)

    def close(self):
        if self.capture is not None:
            self.capture.release()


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


class LiveSteps:
    """Run the loop in a background thread; start() and stop() from a notebook."""

    def __init__(self, model_dir, source=ROBOT_URL, model='yolov8n', image_size=480,
                 port=8765, output_dir=None, min_visibility=0.5, algorithm='foot_motion'):
        self.model_dir = Path(model_dir)
        self.source_name = source
        self.model = model
        self.image_size = image_size
        self.port = port
        self.min_visibility = min_visibility
        self.output_dir = Path(output_dir or self.model_dir.parent / 'outputs')
        # foot_motion: foot motion against the floor (ignores the robot turning);
        # ankle_spread: the earlier distance-between-ankles counter.
        if algorithm not in ('foot_motion', 'ankle_spread'):
            raise ValueError("algorithm must be 'foot_motion' or 'ankle_spread'")
        self.algorithm = algorithm
        self.stream = FootMotionGait() if algorithm == 'foot_motion' else StreamingGait()
        self.gait = None
        self.error = None
        self._jpeg = None
        self._new_jpeg = threading.Condition()
        self._running = False
        self._thread = self._server = None

    # ---- browser preview -------------------------------------------------
    def _handler(self):
        live = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path == '/':
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                if self.path != '/live.mjpg':
                    return self.send_error(404)
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    while live._running:
                        with live._new_jpeg:
                            live._new_jpeg.wait(timeout=1.0)
                            jpeg = live._jpeg
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass

        return Handler

    # ---- main loop ---------------------------------------------------------
    def _loop(self, source, detector, log):
        origin = time.monotonic()
        last_ms = -1
        frames, window, fps, fps_since = 0, 0, 0.0, time.monotonic()
        flash_until = 0.0
        while self._running:
            try:
                frame = source.read()
            except EOFError:
                print('Video finished.')
                break
            except OSError as exc:
                self.error = f'Robot camera unavailable ({exc}). Check SSH tunnel and robot_camera.py.'
                time.sleep(1.0)
                continue
            if frame is None:
                time.sleep(0.01)
                continue
            self.error = None
            # Video files use their own clock so the result does not depend on CPU speed.
            stamp = frames / source.fps if source.fps else time.monotonic() - origin
            stamp_ms = int(stamp * 1000)
            if stamp_ms <= last_ms:
                continue
            last_ms = stamp_ms
            points = detector.detect(frame, stamp_ms)
            if self.algorithm == 'foot_motion':
                self.gait, events = self.stream.update(stamp, frame, points)
            else:
                self.gait, events = self.stream.update(stamp, points, frame.shape[1] / frame.shape[0])
            frames += 1
            window += 1
            now = time.monotonic()
            if now - fps_since >= 1.0:  # processed frames per second, over the last second
                fps, window, fps_since = window / (now - fps_since), 0, now
            for event in events:
                flash_until = now + 0.25
                log.write(json.dumps(dict(time_s=round(event.stamp_s, 3), step=event.event_id,
                                          foot=event.foot)) + '\n')
                log.flush()
            image = draw(frame, points, self.gait, fps, now < flash_until, self.min_visibility)
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                with self._new_jpeg:
                    self._jpeg = jpeg.tobytes()
                    self._new_jpeg.notify_all()
        self._running = False

    def _run(self):
        source = detector = None
        try:
            source = FrameSource(self.source_name)
            detector = PoseDetector(self.model, self.model_dir, image_size=self.image_size)
            self.output_dir.mkdir(parents=True, exist_ok=True)
            name = datetime.now().strftime('robot_steps_%Y%m%d_%H%M%S.jsonl')
            self.log_path = self.output_dir / name
            with self.log_path.open('w', encoding='utf-8') as log:
                self._loop(source, detector, log)
        except BaseException as exc:  # shown in status(); a thread cannot raise to the notebook
            self.error = f'{type(exc).__name__}: {exc}'
            self._running = False
        finally:
            if detector is not None:
                detector.close()
            if source is not None:
                source.close()

    def start(self):
        if self._running:
            print('Already running.')
            return
        try:
            self._server = ThreadingHTTPServer(('127.0.0.1', self.port), self._handler())
        except OSError:
            raise SystemExit(f'Port {self.port} is busy: an earlier run is still going. '
                             'Run the stop cell, or restart the notebook kernel.') from None
        self.stream.reset()
        self.gait = self.error = None
        self._running = True
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print(f'Open http://127.0.0.1:{self.port} in your browser.')

    def status(self):
        if self.error:
            return self.error
        if self.gait is None:
            return 'Waiting for the first frame (the model can take a few seconds to load)...'
        g = self.gait
        cadence = 'unknown' if math.isnan(g.cadence_spm) else f'{g.cadence_spm:.0f} steps/min'
        return f'steps {g.steps}, cadence {cadence}, legs visible {g.legs_visible}'

    def reset_count(self):
        """Start counting from zero again, e.g. before a new walk."""
        self.stream.reset()

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=10)
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
        print('Stopped.', self.status())
        if getattr(self, 'log_path', None):
            print('Steps saved to', self.log_path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', default=ROBOT_URL,
                        help='robot frame URL (default), video file, or webcam index')
    parser.add_argument('--model', default='yolov8n')
    parser.add_argument('--model-dir', required=True, type=Path)
    parser.add_argument('--image-size', type=int, default=480)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--algorithm', default='foot_motion', choices=['foot_motion', 'ankle_spread'])
    args = parser.parse_args(argv)
    live = LiveSteps(args.model_dir, args.source, args.model, args.image_size, args.port,
                     algorithm=args.algorithm)
    live.start()
    try:
        while live._running:
            time.sleep(2)
            print(live.status(), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        live.stop()


if __name__ == '__main__':
    main()
