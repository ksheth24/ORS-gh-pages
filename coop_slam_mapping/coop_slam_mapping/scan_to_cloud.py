from array import array
from math import inf, nan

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
        self.declare_parameter("cloud_frame_override", "")
        self.declare_parameter("range_cutoff", 12.0)
        self.declare_parameter("clear_no_return", False)
        self.declare_parameter("isolated_hit_range_tolerance", 0.0)

        scan_topic = self.get_parameter("scan_topic").value
        cloud_topic = self.get_parameter("cloud_topic").value
        self.cloud_frame_override = self.get_parameter("cloud_frame_override").value
        self.range_cutoff = float(self.get_parameter("range_cutoff").value)
        self.clear_no_return = self.get_parameter("clear_no_return").value
        self.isolated_hit_range_tolerance = (
            self.get_parameter("isolated_hit_range_tolerance").value
        )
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
        cutoff = self.range_cutoff
        tolerance = self.isolated_hit_range_tolerance
        if tolerance > 0.0:
            hit_limit = min(cutoff, scan.range_max) if cutoff > 0.0 else scan.range_max
            ranges = scan.ranges
            filtered = array("f", ranges)
            for index, distance in enumerate(ranges):
                if not scan.range_min <= distance < hit_limit:
                    continue
                neighbors = ranges[max(0, index - 1):index] + ranges[index + 1:index + 2]
                if not any(
                    scan.range_min <= neighbor < hit_limit
                    and abs(neighbor - distance) <= tolerance
                    for neighbor in neighbors
                ):
                    # An unconfirmed hit provides no evidence of free space.
                    filtered[index] = nan
            scan.ranges = filtered
        if self.clear_no_return and 0.0 < cutoff <= scan.range_max:
            # OctoMap clips endpoints beyond sensor_model.max_range and only
            # uses them for clearing. Keep invalid readings such as NaN omitted.
            clearing_endpoint = cutoff + 0.1
            scan.ranges = array(
                "f",
                (
                    clearing_endpoint if distance == inf else
                    (distance if distance < cutoff else nan)
                    for distance in scan.ranges
                ),
            )
            scan.range_max = max(scan.range_max, clearing_endpoint + 0.1)
            cutoff = clearing_endpoint + 0.1
        cloud = self.projector.projectLaser(scan, cutoff)
        if self.cloud_frame_override:
            cloud.header.frame_id = self.cloud_frame_override
        self.cloud_publisher.publish(cloud)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanToCloud()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
