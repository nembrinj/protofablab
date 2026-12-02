"""Run the shared streaming pipeline on a local webcam or saved video, without ROS."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

from .streaming import StreamingGait


def json_values(value):
    """Encode unknown measurements as JSON null, including nested event lists."""
    if isinstance(value, dict):
        return {key: json_values(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_values(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main(argv=None):
    """Write one JSON record per processed frame to stdout or --output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', default='0', help='camera index or video filename')
    parser.add_argument('--model', default='lite')
    parser.add_argument('--model-dir', required=True, type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    # Keep --help and pure measurement imports usable without OpenCV/MediaPipe.
    import cv2
    from .pose_models import PoseDetector

    webcam = args.source.isdecimal()
    capture = cv2.VideoCapture(int(args.source) if webcam else args.source)
    if not capture.isOpened():
        capture.release()
        parser.error(f'cannot open source {args.source}')
    detector = None
    output = None
    try:
        fps = capture.get(cv2.CAP_PROP_FPS)
        if not webcam and (not math.isfinite(fps) or fps <= 0):
            parser.error('video must have a valid frame rate')
        detector = PoseDetector(args.model, args.model_dir)
        if args.output:
            output = args.output.open('w', encoding='utf-8')
        stream = StreamingGait()
        origin = time.monotonic()
        frame_number = 0
        last_ms = -1
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            stamp = time.monotonic() - origin if webcam else frame_number / fps
            frame_number += 1
            timestamp_ms = int(stamp * 1000)
            if timestamp_ms <= last_ms:
                continue
            last_ms = timestamp_ms
            gait, events = stream.update(stamp, detector.detect(frame, timestamp_ms),
                                         frame.shape[1] / frame.shape[0])
            row = dict(model=args.model, algorithm=stream.algorithm, state=asdict(gait),
                       events=[asdict(event) for event in events])
            line = json.dumps(json_values(row), allow_nan=False)
            if output:
                output.write(line + '\n')
            else:
                print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        capture.release()
        if detector is not None:
            detector.close()
        if output is not None:
            output.close()


if __name__ == '__main__':
    main()
