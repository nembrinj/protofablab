"""Carry the robot's sensor topics to a processing computer over an SSH pipe."""

import argparse
from functools import partial
import os
from struct import Struct
import sys
from time import time_ns

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, LaserScan


TOPICS = (
    ('/scan', LaserScan),
    ('/odom', Odometry),
    ('/camera/image_raw/compressed', CompressedImage),
)
STREAM_HEADER = Struct('!8sQ')
FRAME_HEADER = Struct('!BI')
MAGIC = b'PFLSENS1'
MAX_MESSAGE_SIZE = 8 * 1024 * 1024
NANOSECONDS = 1_000_000_000


def write_frame(output, topic_index, message):
    payload = serialize_message(message)
    if len(payload) > MAX_MESSAGE_SIZE:
        return
    output.write(FRAME_HEADER.pack(topic_index, len(payload)))
    output.write(payload)
    output.flush()


def send(node, output):
    for index, (topic, message_type) in enumerate(TOPICS):
        node.create_subscription(
            message_type, topic, partial(write_frame, output, index), qos_profile_sensor_data)
    output.write(STREAM_HEADER.pack(MAGIC, time_ns()))
    output.flush()
    print('Relaying scan, odometry and compressed camera from the robot', file=sys.stderr)
    rclpy.spin(node)


def read_exact(source, size):
    data = source.read(size)
    if len(data) != size:
        raise ValueError('sensor relay stream ended unexpectedly')
    return data


def relay_frames(source, publishers, clock):
    magic, robot_time = STREAM_HEADER.unpack(read_exact(source, STREAM_HEADER.size))
    if magic != MAGIC:
        raise ValueError('sensor relay did not receive a compatible stream on stdin')
    # Shift every topic by one estimated offset so acquisition intervals and
    # the camera/scan time relationship survive the hop to the processing VM.
    offset_ns = clock() - robot_time
    print('Connected to the robot sensor relay', file=sys.stderr)
    seen = set()
    while header := source.read(FRAME_HEADER.size):
        if len(header) != FRAME_HEADER.size:
            raise ValueError('sensor relay frame header was truncated')
        index, length = FRAME_HEADER.unpack(header)
        if index >= len(TOPICS) or not 0 < length <= MAX_MESSAGE_SIZE:
            raise ValueError('invalid sensor relay frame header')
        message = deserialize_message(read_exact(source, length), TOPICS[index][1])
        stamp = message.header.stamp
        if stamp.sec or stamp.nanosec:
            stamp.sec, stamp.nanosec = divmod(
                stamp.sec * NANOSECONDS + stamp.nanosec + offset_ns, NANOSECONDS)
        publishers[index].publish(message)
        if index not in seen:
            print(f'Receiving {TOPICS[index][0]}', file=sys.stderr)
            seen.add(index)


def receive(node, source):
    publishers = [
        node.create_publisher(message_type, topic, qos_profile_sensor_data)
        for topic, message_type in TOPICS
    ]
    relay_frames(source, publishers, lambda: node.get_clock().now().nanoseconds)
    print('Robot sensor relay disconnected', file=sys.stderr)


def run(handler, stream):
    rclpy.init(args=[])
    node = rclpy.create_node(f'robot_sensor_relay_{handler.__name__}')
    try:
        handler(node, stream)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass
    except RuntimeError:
        # A shutdown signal can invalidate a publisher with a frame in flight.
        if rclpy.ok():
            raise
    except ValueError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('send', 'receive'))
    args = parser.parse_args()
    if args.mode == 'send':
        # Reserve the SSH stdout pipe for frames. DDS libraries can write
        # diagnostics to the process stdout even with ROS logs sent to stderr.
        with os.fdopen(os.dup(sys.stdout.fileno()), 'wb') as output:
            os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
            return run(send, output)
    return run(receive, sys.stdin.buffer)


if __name__ == '__main__':
    sys.exit(main())
