import argparse
import re

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class BoatMappingRelay(Node):
    def __init__(self, source_context: Context, destination: Node, boat: str) -> None:
        super().__init__(f"{boat}_mapping_relay_source", context=source_context)
        self.boat = boat
        static_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.scan_out = destination.create_publisher(
            LaserScan, f"/{boat}/scan", qos_profile_sensor_data
        )
        self.tf_out = destination.create_publisher(TFMessage, "/tf", 100)
        self.static_tf_out = destination.create_publisher(TFMessage, "/tf_static", static_qos)
        self.static_transforms = {}

        self.create_subscription(LaserScan, "/scan", self.relay_scan, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self.relay_tf, 100)
        self.create_subscription(TFMessage, "/tf_static", self.relay_static_tf, static_qos)

    def relay_scan(self, scan: LaserScan) -> None:
        scan.header.frame_id = self.prefixed_frame(scan.header.frame_id)
        self.scan_out.publish(scan)

    def prefixed_frame(self, frame_id: str) -> str:
        return f"{self.boat}/{frame_id.lstrip('/')}"

    def prefix_transforms(self, message: TFMessage) -> TFMessage:
        transforms = []
        for transform in message.transforms:
            # The mapper publishes the parent of the remote odom frame.
            if transform.child_frame_id.lstrip("/") == "odom":
                continue
            transform.header.frame_id = self.prefixed_frame(transform.header.frame_id)
            transform.child_frame_id = self.prefixed_frame(transform.child_frame_id)
            transforms.append(transform)
        return TFMessage(transforms=transforms)

    def relay_tf(self, message: TFMessage) -> None:
        prefixed = self.prefix_transforms(message)
        if prefixed.transforms:
            self.tf_out.publish(prefixed)

    def relay_static_tf(self, message: TFMessage) -> None:
        for transform in self.prefix_transforms(message).transforms:
            self.static_transforms[transform.child_frame_id] = transform

        # Keep the full set in the latched sample for late-joining listeners.
        if self.static_transforms:
            self.static_tf_out.publish(
                TFMessage(transforms=list(self.static_transforms.values()))
            )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Relay one boat's scan and TF to a mapping ROS domain."
    )
    parser.add_argument("--source-domain", required=True, type=int, help="Boat ROS domain ID")
    parser.add_argument(
        "--destination-domain", required=True, type=int, help="Mapper ROS domain ID"
    )
    parser.add_argument("--boat", required=True, help="Prefix for the scan topic and TF frames")
    args = parser.parse_args()
    if min(args.source_domain, args.destination_domain) < 0:
        parser.error("ROS domain IDs must be nonnegative")
    if args.source_domain == args.destination_domain:
        parser.error("source and destination domains must differ")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", args.boat):
        parser.error("--boat must be a single ROS name, such as tug06")

    source_context = Context()
    destination_context = Context()
    rclpy.init(
        context=source_context,
        domain_id=args.source_domain,
        signal_handler_options=SignalHandlerOptions.NO,
    )
    try:
        rclpy.init(
            context=destination_context,
            domain_id=args.destination_domain,
            signal_handler_options=SignalHandlerOptions.NO,
        )
        destination = Node(
            f"{args.boat}_mapping_relay_destination", context=destination_context
        )
        relay = BoatMappingRelay(source_context, destination, args.boat)
        executor = SingleThreadedExecutor(context=source_context)
        executor.add_node(relay)
        try:
            while source_context.ok():
                executor.spin_once(timeout_sec=0.5)
        except KeyboardInterrupt:
            pass
        finally:
            executor.shutdown()
            relay.destroy_node()
            destination.destroy_node()
    finally:
        destination_context.try_shutdown()
        source_context.try_shutdown()


if __name__ == "__main__":
    main()
