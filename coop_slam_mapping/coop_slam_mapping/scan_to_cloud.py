from laser_geometry import LaserProjection
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


class ScanToCloud(Node):
    def __init__(self) -> None:
        super().__init__("scan_to_cloud")
        self.declare_parameter("scan_topic", "/stinger/laser/scan")
        self.declare_parameter("cloud_topic", "/baseline/scan_cloud")
        self.declare_parameter("range_cutoff", 12.0)

        scan_topic = self.get_parameter("scan_topic").value
        cloud_topic = self.get_parameter("cloud_topic").value
        self.range_cutoff = float(self.get_parameter("range_cutoff").value)
        self.projector = LaserProjection()

        self.cloud_publisher = self.create_publisher(
            PointCloud2, cloud_topic, qos_profile_sensor_data
        )
        self.scan_subscription = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

    def scan_callback(self, scan: LaserScan) -> None:
        # Infinite/no-return beams are intentionally omitted; OctoMap only clears
        # along rays represented by finite points in this cloud.
        cloud = self.projector.projectLaser(scan, self.range_cutoff)
        self.cloud_publisher.publish(cloud)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanToCloud()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
