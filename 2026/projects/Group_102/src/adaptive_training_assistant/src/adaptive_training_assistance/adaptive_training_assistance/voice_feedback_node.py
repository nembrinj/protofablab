import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import subprocess


class VoiceFeedbackNode(Node):

    def __init__(self):
        super().__init__('voice_feedback_node')

        self.subscription = self.create_subscription(
            String,
            '/training/feedback',
            self.feedback_callback,
            10
        )

        self.get_logger().info('Voice Feedback Node started. Waiting for feedback...')

    def feedback_callback(self, msg):
        feedback = msg.data.strip()

        if not feedback:
            return

        self.get_logger().info(f'Speaking: {feedback}')

        try:
            subprocess.run(['espeak-ng', feedback], check=False)
        except Exception as e:
            self.get_logger().error(f'Voice error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VoiceFeedbackNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
