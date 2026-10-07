"""Small ROS node for checking the edit, build, source, and run workflow."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class SmokeNode(Node):
    def __init__(self):
        super().__init__('mapping_smoke')
        self.declare_parameter('message', 'coop_slam_mapping is running.')
        self.timer = self.create_timer(2.0, self.report)
        self.report()

    def report(self):
        self.get_logger().info(self.get_parameter('message').value)


def main(args=None):
    rclpy.init(args=args)
    node = SmokeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
