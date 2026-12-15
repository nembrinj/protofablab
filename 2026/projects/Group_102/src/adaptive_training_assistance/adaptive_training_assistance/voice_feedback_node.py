"""Speak /training/feedback on the Pi with Piper (espeak-ng if Piper fails).

Runs on the Pi (copied there with scp). Voice and speed come from the dashboard
on /training/voice. Piper keeps running, so the voice is loaded only once.
"""

import json
import os
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

PIPER = '/home/ubuntu/piper/piper'  # Piper program.
VOICE_DIR = '/home/ubuntu/piper'  # <voice>.onnx and <voice>.onnx.json.
DEFAULT_VOICE = 'en_US-amy-low'  # Until the dashboard's choice arrives.
DEFAULT_LENGTH_SCALE = 0.85  # Speed: smaller = faster.
SAMPLE_TEXT = "Hey! This is my new voice."  # Said after a voice change.
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # Gets the last choice.


def sample_rate(voice):
    """The voice's sample rate from its .onnx.json (16000 if unknown)."""
    try:
        with open(os.path.join(VOICE_DIR, voice + '.onnx.json')) as f:
            return int(json.load(f)['audio']['sample_rate'])
    except (OSError, ValueError, KeyError):
        return 16000


class VoiceFeedbackNode(Node):
    def __init__(self):
        super().__init__('voice_feedback_node')  # training_logic looks for this name.
        self.voice = DEFAULT_VOICE
        self.length_scale = DEFAULT_LENGTH_SCALE
        self.voice_received = False  # First choice (start-up): no sample.
        self.piper = None
        self.player = None
        self.start_piper()

        self.create_subscription(String, '/training/feedback', self.feedback_callback, 10)
        self.create_subscription(String, '/training/voice', self.voice_callback, LATCHED_QOS)
        self.get_logger().info(f'Voice feedback started ({self.voice})')

    def start_piper(self):
        """Piper (text in, raw sound out) piped into the player."""
        model = os.path.join(VOICE_DIR, self.voice + '.onnx')
        try:
            self.player = subprocess.Popen(
                ['pacat', '--playback', '--raw', f'--rate={sample_rate(self.voice)}',
                 '--format=s16le', '--channels=1', '--latency-msec=100'],
                stdin=subprocess.PIPE, stderr=subprocess.DEVNULL,
            )
            self.piper = subprocess.Popen(
                [PIPER, '--model', model, '--length_scale', str(self.length_scale), '--output-raw'],
                stdin=subprocess.PIPE, stdout=self.player.stdin, stderr=subprocess.DEVNULL,
            )
            self.player.stdin.close()  # Only Piper writes to the player.
        except Exception as e:
            self.get_logger().error(f'Could not start Piper: {e}')
            self.piper = None

    def stop_piper(self):
        for process in (self.piper, self.player):
            if process is not None and process.poll() is None:
                process.terminate()
        self.piper = None
        self.player = None

    def voice_callback(self, msg):
        """Voice and/or speed chosen on the dashboard."""
        try:
            choice = json.loads(msg.data)
            voice = str(choice.get('voice', self.voice))
            length_scale = float(choice.get('length_scale', self.length_scale))
        except (ValueError, TypeError, AttributeError):
            self.get_logger().warn(f'Ignoring invalid voice choice: {msg.data}')
            return
        first = not self.voice_received
        self.voice_received = True
        if (voice, length_scale) == (self.voice, self.length_scale):
            return
        if not os.path.exists(os.path.join(VOICE_DIR, voice + '.onnx')):
            self.get_logger().error(f'Voice {voice} is not in {VOICE_DIR}; keeping {self.voice}')
            return
        self.voice, self.length_scale = voice, length_scale
        self.get_logger().info(f'Voice: {voice}, speed {length_scale:g}')
        self.stop_piper()
        self.start_piper()
        if not first:
            self.speak(SAMPLE_TEXT)

    def feedback_callback(self, msg):
        text = ' '.join(msg.data.split())  # One line: Piper speaks line by line.
        if text:
            self.get_logger().info(f'Speaking: {text}')
            self.speak(text)

    def speak(self, text):
        running = all(p is not None and p.poll() is None for p in (self.piper, self.player))
        if not running:  # Piper stopped: restart it.
            self.stop_piper()
            self.start_piper()
        try:
            self.piper.stdin.write((text + '\n').encode())
            self.piper.stdin.flush()
        except Exception as e:
            self.get_logger().warn(f'Piper failed ({e}), using espeak-ng')
            subprocess.run(['espeak-ng', text], check=False)


def main():
    rclpy.init()
    node = VoiceFeedbackNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_piper()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
