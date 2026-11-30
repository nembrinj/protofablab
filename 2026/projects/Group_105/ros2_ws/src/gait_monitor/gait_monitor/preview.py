"""Serve a live skeleton preview to the browser on the processing computer."""

from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import logging
from threading import Event, Thread
from time import monotonic

import cv2
import numpy as np


PORT = 8766
POSE_CONNECTIONS = (
    (11, 12), (11, 13), (13, 15), (12, 14), (14, 16),
    (11, 23), (12, 24), (23, 24), (23, 25), (25, 27),
    (24, 26), (26, 28), (27, 29), (29, 31), (28, 30), (30, 32),
)


class PosePreview:
    """Render at most five frames per second and keep only the current JPEG."""

    def __init__(self, timeout, min_visibility):
        self._timeout = timeout
        self._min_visibility = min_visibility
        self._latest = (float('-inf'), None)
        self._last_encoded = float('-inf')
        self._stopped = Event()
        waiting = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(waiting, 'Waiting for camera frames', (24, 48),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self._waiting = cv2.imencode('.jpg', waiting)[1].tobytes()
        self._server = ThreadingHTTPServer(('127.0.0.1', PORT), partial(PreviewRequest, self))
        self._thread = Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def submit(self, frame, points, gait):
        """Draw results from the existing detector after its gait update."""
        now = monotonic()
        if now - self._last_encoded < 0.2:
            return
        self._last_encoded = now
        try:
            height, width = frame.shape[:2]
            scale = min(1.0, 640 / width, 480 / height)
            size = max(1, round(width * scale)), max(1, round(height * scale))
            image = cv2.resize(frame, size, interpolation=cv2.INTER_AREA) if scale < 1 else frame.copy()
            width, height = size
            joints = {
                index: (round(point.x * (width - 1)), round(point.y * (height - 1)))
                for index, point in enumerate(points)
                if 0 <= point.x <= 1 and 0 <= point.y <= 1
                and self._min_visibility <= point.visibility <= 1
            }
            for first, second in POSE_CONNECTIONS:
                if first in joints and second in joints:
                    cv2.line(image, joints[first], joints[second], (80, 255, 80), 2, cv2.LINE_AA)
            for joint in joints.values():
                cv2.circle(image, joint, 3, (0, 215, 255), -1, cv2.LINE_AA)
            label = f'Camera step candidates: {gait.steps}'
            if not gait.legs_visible:
                label += ' | legs unavailable' if gait.pose_detected else ' | no pose'
            cv2.rectangle(image, (0, 0), (width, 32), (0, 0, 0), -1)
            cv2.putText(image, label, (10, 23), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 255), 1, cv2.LINE_AA)
            encoded, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if encoded:
                self._latest = (now, jpeg.tobytes())
        except cv2.error as error:
            logging.getLogger(__name__).warning('Could not render camera preview: %s', error)

    def frames(self):
        """Yield current frames and periodically resend the waiting image."""
        previous = None
        last_sent = float('-inf')
        while not self._stopped.is_set():
            now = monotonic()
            updated, jpeg = self._latest
            frame = jpeg if now - updated <= self._timeout else self._waiting
            if frame is not previous or now - last_sent >= 1.0:
                yield frame
                previous = frame
                last_sent = now
            self._stopped.wait(0.1)

    def close(self):
        self._stopped.set()
        self._server.shutdown()
        self._server.server_close()
        self._thread.join()


class PreviewRequest(BaseHTTPRequestHandler):
    """Serve a multipart JPEG stream that needs no browser code or Grafana plugin."""

    timeout = 5.0

    def __init__(self, preview, *args):
        self._preview = preview
        super().__init__(*args)

    def do_GET(self):
        if self.path != '/live.mjpg':
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            for jpeg in self._preview.frames():
                self.wfile.write(
                    f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n'.encode()
                    + jpeg + b'\r\n'
                )
        except OSError:
            return  # The browser closed or stopped reading the preview.
