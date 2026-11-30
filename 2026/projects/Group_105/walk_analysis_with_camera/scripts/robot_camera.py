"""Serve the latest USB camera frame on the TurtleBot's loopback interface."""

import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--port", type=int, default=8081)
    args = parser.parse_args()

    camera = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    latest_jpeg = None

    class CameraHandler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path != "/frame.jpg":
                return self.send_error(404)
            jpeg = latest_jpeg
            if jpeg is None:
                return self.send_error(503, "Camera frame unavailable")
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpeg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpeg)

    try:
        if not camera.isOpened():
            raise SystemExit(f"Cannot open {args.device}. Check the camera device and access.")
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        camera.set(cv2.CAP_PROP_FPS, 15)
        with ThreadingHTTPServer(("127.0.0.1", args.port), CameraHandler) as server:
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            print(f"Serving {args.device} at http://127.0.0.1:{args.port}/frame.jpg", flush=True)
            try:
                next_encode = 0.0
                while True:
                    ok, frame = camera.read()
                    if not ok:
                        latest_jpeg = None
                        time.sleep(0.1)
                        continue
                    now = time.monotonic()
                    if now >= next_encode:
                        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                        latest_jpeg = encoded.tobytes() if ok else None
                        next_encode = now + 1 / 15
            except KeyboardInterrupt:
                pass
            finally:
                server.shutdown()
                worker.join()
    finally:
        camera.release()


if __name__ == "__main__":
    main()
