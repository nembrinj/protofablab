"""
The camera's frames of a recording as an .mp4, in the recording's folder.

    python3 camera_video.py <recording folder> [--fps 10]

Writes <folder>/<name>_camera.mp4; demo.sh runs it for each recording it has
copied. Each frame is shown from its own time stamp until the next one, so
frames lost on the way leave the picture standing instead of speeding the video
up. The frames go to ffmpeg as the JPEGs they are. A recording without camera
frames gets no video, and nothing is said. Needs ROS (rosbag2_py) and ffmpeg.
"""

import argparse
from pathlib import Path
import subprocess
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage

TOPIC = '/camera/image_raw/compressed'


def read_frames(folder):
    """Return the camera's frames of a recording as (time in ns, JPEG), in time order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    if TOPIC not in {topic.name for topic in reader.get_all_topics_and_types()}:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    frames = []
    while reader.has_next():
        _, data, received_ns = reader.read_next()
        message = deserialize_message(data, CompressedImage)
        stamp_ns = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        frames.append((stamp_ns or received_ns, bytes(message.data)))
    frames.sort(key=lambda frame: frame[0])
    return frames


def frame_per_tick(stamps_ns, fps):
    """Return, for each tick of the video, the index of the frame shown then."""
    step_ns = 10**9 / fps
    ticks = int((stamps_ns[-1] - stamps_ns[0]) / step_ns) + 1
    shown = 0
    for tick in range(ticks):
        now_ns = stamps_ns[0] + tick * step_ns
        while shown + 1 < len(stamps_ns) and stamps_ns[shown + 1] <= now_ns:
            shown += 1
        yield shown


def write_video(frames, output, fps):
    """Write the video to a hidden file next to output, then rename it: never half a video."""
    partial = output.with_name(f'.{output.name}.partial')
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'image2pipe', '-framerate', str(fps),
         '-c:v', 'mjpeg', '-i', '-', '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p',
         '-movflags', '+faststart', '-f', 'mp4', str(partial)],
        stdin=subprocess.PIPE)
    try:
        for index in frame_per_tick([stamp for stamp, _ in frames], fps):
            ffmpeg.stdin.write(frames[index][1])
        ffmpeg.stdin.close()
        if ffmpeg.wait() != 0:
            raise RuntimeError('ffmpeg failed')
        partial.rename(output)
    finally:
        if ffmpeg.poll() is None:
            ffmpeg.kill()
        partial.unlink(missing_ok=True)


def main():
    """Make the video of the recording named on the command line."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('folder', type=Path, help='the folder of a recording')
    parser.add_argument('--fps', type=float, default=10.0, help='frames per second of the video')
    args = parser.parse_args()
    folder = args.folder.resolve()
    output = folder / f'{folder.name}_camera.mp4'

    frames = read_frames(folder)
    if not frames:
        return
    print(f"Making the camera's video of {folder.name} (Ctrl+C: later, at the next demo)...",
          flush=True)
    try:
        write_video(frames, output, args.fps)
    except (OSError, RuntimeError) as error:
        sys.exit(f'{folder.name}: no video: {error}')
    seconds = (frames[-1][0] - frames[0][0]) / 1e9
    gaps = [(b[0] - a[0]) / 1e9 for a, b in zip(frames, frames[1:])]
    print(f'{output.name}: {len(frames)} frames over {seconds:.0f} s, '
          f'longest gap {max(gaps, default=0):.1f} s')


if __name__ == '__main__':
    main()
