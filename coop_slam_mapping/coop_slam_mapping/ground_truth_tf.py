import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GroundTruthTf(Node):
    def __init__(self) -> None:
        super().__init__("ground_truth_tf")
        self.declare_parameter(
            "odometry_topic", "/ground_truth/stinger/odometry"
        )
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("child_frame_override", "")

        self.map_frame = self.get_parameter("map_frame").value
        self.child_frame_override = self.get_parameter("child_frame_override").value
        self.tf_broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry,
            self.get_parameter("odometry_topic").value,
            self.odometry_callback,
            10,
        )

    def odometry_callback(self, odometry: Odometry) -> None:
        if not odometry.header.frame_id or not odometry.child_frame_id:
            self.get_logger().error(
                "Ground-truth odometry must provide header.frame_id and child_frame_id"
            )
            return

        transform = TransformStamped()
        transform.header.stamp = odometry.header.stamp
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.child_frame_override or odometry.child_frame_id
        transform.transform.translation.x = odometry.pose.pose.position.x
        transform.transform.translation.y = odometry.pose.pose.position.y
        transform.transform.translation.z = odometry.pose.pose.position.z
        transform.transform.rotation = odometry.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundTruthTf()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
