"""Initialize a shared map frame from one time-matched reference pose."""

from collections import deque
from math import atan2, cos, sin

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener


def yaw(rotation) -> float:
    return atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y ** 2 + rotation.z ** 2),
    )


class AlignOdometry(Node):
    def __init__(self) -> None:
        super().__init__("align_odometry")
        self.declare_parameter("ground_truth_topic", "/ground_truth/stinger/odometry")
        self.declare_parameter("odom_frame", "stinger_odom")
        self.declare_parameter("base_frame", "stinger_base_link")
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.references = deque(maxlen=100)
        self.subscription = self.create_subscription(
            Odometry, self.get_parameter("ground_truth_topic").value,
            self.receive_reference, qos_profile_sensor_data,
        )
        self.timer = self.create_timer(0.2, self.try_align)
        self.get_logger().info(
            f"Waiting for matching ground truth and EKF TF for {self.base_frame}"
        )

    def receive_reference(self, reference: Odometry) -> None:
        self.references.append(reference)

    def try_align(self) -> None:
        for reference in reversed(self.references):
            stamp = Time.from_msg(reference.header.stamp)
            if stamp.nanoseconds == 0:
                continue
            try:
                estimate = self.buffer.lookup_transform(
                    self.odom_frame, self.base_frame, stamp,
                ).transform
            except TransformException:
                continue

            pose = reference.pose.pose
            angle = yaw(pose.orientation) - yaw(estimate.rotation)
            x, y = estimate.translation.x, estimate.translation.y
            alignment = TransformStamped()
            alignment.header.stamp = reference.header.stamp
            alignment.header.frame_id = "map"
            alignment.child_frame_id = self.odom_frame
            alignment.transform.translation.x = pose.position.x - (cos(angle) * x - sin(angle) * y)
            alignment.transform.translation.y = pose.position.y - (sin(angle) * x + cos(angle) * y)
            alignment.transform.translation.z = pose.position.z - estimate.translation.z
            alignment.transform.rotation.z = sin(angle / 2)
            alignment.transform.rotation.w = cos(angle / 2)
            self.broadcaster.sendTransform(alignment)
            self.timer.cancel()
            self.destroy_subscription(self.subscription)
            self.references.clear()
            self.get_logger().info(f"Initialized map -> {self.odom_frame} from one pose pair")
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AlignOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
