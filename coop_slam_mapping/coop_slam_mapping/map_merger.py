"""Live merge: subscribes to each boat's map and publishes their sum (like merge_maps, but while running).
On shutdown, saves the merged map to save_prefix (if set)."""
from array import array

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from coop_slam_mapping.grid import Grid, MapConfig, to_occupancy_data
from coop_slam_mapping.merge_maps import merge
from coop_slam_mapping.replay import RunData
from coop_slam_mapping.save_map import save_map


def grid_from_msg(msg: OccupancyGrid, config: MapConfig) -> Grid:
    # turn a published map (0..100 probability, -1 unknown) back into log-odds scores
    info = msg.info
    grid = Grid(info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height)
    data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width).astype(float)
    grid.observed = data >= 0
    p = np.clip(data / 100.0, 1e-6, 1 - 1e-6)  # 0 and 100 would be -inf / +inf
    grid.logodds = np.where(grid.observed, np.log(p / (1 - p)), 0.0)
    np.clip(grid.logodds, config.l_min, config.l_max, out=grid.logodds)
    return grid


class MapMerger(Node):
    def __init__(self):
        super().__init__('map_merger')
        p = self.declare_parameter
        self.input_topics = list(p('input_topics', ['/baseline/stinger/map', '/baseline/stinger2/map']).value)
        output_topic = p('output_topic', '/baseline/combined/map').value
        publish_period = p('publish_period', 1.0).value
        self.config = MapConfig(l_min=p('l_min', MapConfig.l_min).value, l_max=p('l_max', MapConfig.l_max).value)
        self.save_prefix = p('save_prefix', '').value  # '' = don't save on shutdown

        # transient local + reliable, same as the mappers' map topics
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.latest = {}  # topic -> newest map from that boat
        self.dirty = False
        for topic in self.input_topics:
            self.create_subscription(OccupancyGrid, topic, lambda msg, t=topic: self.on_map(t, msg), qos)
        self.pub = self.create_publisher(OccupancyGrid, output_topic, qos)
        self.create_timer(publish_period, self.on_timer)
        self.get_logger().info(f'merging {self.input_topics} -> {output_topic}')

    def on_map(self, topic: str, msg: OccupancyGrid):
        self.latest[topic] = msg
        self.dirty = True

    def merge_latest(self) -> Grid | None:
        # sum of the newest map from each boat, or None if they can't be merged
        msgs = list(self.latest.values())
        if not msgs:
            return None
        if len({m.header.frame_id for m in msgs}) > 1:
            self.get_logger().warning('input maps are in different frames; not merging', throttle_duration_sec=5.0)
            return None
        try:
            return merge([grid_from_msg(m, self.config) for m in msgs], self.config)
        except ValueError as e:  # different size, resolution or origin
            self.get_logger().warning(str(e), throttle_duration_sec=5.0)
            return None

    def on_timer(self):
        if not self.dirty:
            return
        merged = self.merge_latest()
        if merged is None:
            return
        msgs = list(self.latest.values())
        out = OccupancyGrid()
        out.header.frame_id = msgs[0].header.frame_id
        out.header.stamp = max((m.header.stamp for m in msgs), key=lambda s: (s.sec, s.nanosec))
        out.info = msgs[0].info
        out.data = array('b', to_occupancy_data(merged))
        self.pub.publish(out)
        self.dirty = False

    def shutdown(self):
        # on Ctrl-C: save the shared map, like each boat's mapper does
        if not self.save_prefix:
            return
        merged = self.merge_latest()
        if merged is None:
            self.get_logger().warning('no maps received; nothing to save')
            return
        frame_id = next(iter(self.latest.values())).header.frame_id
        try:
            save_map(self.save_prefix, merged, self.config, RunData(), frame_id,
                     extra={'merged_from': self.input_topics, 'source': 'live map_merger (published 0-100 maps)'})
            self.get_logger().info(f'saved {self.save_prefix}.pgm/.yaml/_manifest.json')
        except OSError as e:
            self.get_logger().error(f'saving map to {self.save_prefix} failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = MapMerger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
