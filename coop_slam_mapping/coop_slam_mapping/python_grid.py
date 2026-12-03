# Known-pose LaserScan mapper

# Subscribes to LaserScan and a ground-truth Odometry, integrates each scan at map_from_body(scan stamp) @ body_from_lidar(scan stamp) 
# with the ROS-independent grid core, and publishes nav_msgs/OccupancyGrid in the fixed map frame.

from array import array

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from coop_slam_mapping.grid import Grid, MapConfig, Scan, pose2d, to_occupancy_data, pose3d
from coop_slam_mapping.known_pose_mapper import KnownPoseMapper, rpy_from_quaternion
from coop_slam_mapping.save_map import save_map


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class PythonGrid(Node):
    def __init__(self):
        super().__init__('python_grid')
        p = self.declare_parameter
        self.scan_topic = p('scan_topic', '/stinger/laser/scan').value
        self.pose_topic = p('pose_topic', '/ground_truth/stinger/odometry').value
        self.map_topic = p('map_topic', '/baseline/map').value
        self.map_frame = p('map_frame', 'map').value
        self.body_frame = p('body_frame', 'base_link').value
        self.lidar_frame = p('lidar_frame', '').value  # '' = accept the scan's frame_id
        self.publish_gt_tf = p('publish_gt_tf', False).value
        self.save_prefix = p('save_prefix', '').value
        pose_timeout = p('pose_timeout', 1.0).value
        publish_period = p('publish_period', 1.0).value
        stats_period = p('stats_period', 5.0).value
        self.grid = Grid(resolution=p('resolution', 0.1).value,
                         origin_x=p('origin_x', -50.0).value, origin_y=p('origin_y', -50.0).value,
                         width=p('width', 1000).value, height=p('height', 1000).value)
        self.config = MapConfig(
            l_free=p('l_free', MapConfig.l_free).value, l_occ=p('l_occ', MapConfig.l_occ).value,
            l_min=p('l_min', MapConfig.l_min).value, l_max=p('l_max', MapConfig.l_max).value,
            occ_threshold=p('occ_threshold', MapConfig.occ_threshold).value,
            clear_on_max_range=p('clear_on_max_range', MapConfig.clear_on_max_range).value,
            min_hit_range=p('min_hit_range', MapConfig.min_hit_range).value,
            tilt_filter=p('tilt_filter', MapConfig.tilt_filter).value,
            water_z=p('water_z', MapConfig.water_z).value,
            min_hit_height=p('min_hit_height', MapConfig.min_hit_height).value,
            max_clear_height=p('max_clear_height', 
        MapConfig.max_clear_height).value)

        self.mapper = KnownPoseMapper(self.grid, self.config, self.lookup_body_from_lidar, pose_timeout)
        self.seen = {}  # frames and scan limits actually observed, for the manifest
        self.dirty = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_gt_tf else None

        # transient local so RViz / late subscribers get the latest map
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, self.map_topic, map_qos)
        sensor_qos = QoSProfile(depth=200, reliability=qos_profile_sensor_data.reliability,
                                durability=qos_profile_sensor_data.durability)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, sensor_qos)
        self.create_subscription(Odometry, self.pose_topic, self.on_pose, sensor_qos)
        self.create_service(Trigger, '~/save_map', self.on_save)
        self.create_timer(publish_period, self.on_publish_timer)
        self.create_timer(stats_period, self.log_stats)

        self.get_logger().info(
            f'known-pose mapping (not SLAM): {self.scan_topic} + {self.pose_topic} -> '
            f'{self.map_topic} in "{self.map_frame}", {self.grid.width}x{self.grid.height} '
            f'@ {self.grid.resolution} m, origin ({self.grid.origin_x}, {self.grid.origin_y})')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: Odometry):
        if 'pose_frame' not in self.seen:
            self.seen['pose_frame'] = msg.header.frame_id
            self.seen['pose_child_frame'] = msg.child_frame_id
            self.get_logger().info(
                f'ground truth "{msg.header.frame_id}" -> "{msg.child_frame_id}" is used as '
                f'"{self.map_frame}" -> "{self.body_frame}"')
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        roll, pitch, yaw = rpy_from_quaternion(q.x, q.y, q.z, q.w)
        self.mapper.add_pose(stamp_to_sec(msg.header.stamp), pos.x, pos.y, yaw, pos.z, roll, pitch)
        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.map_frame
            t.child_frame_id = self.body_frame
            t.transform.translation.x, t.transform.translation.y = pos.x, pos.y
            t.transform.rotation.z, t.transform.rotation.w = np.sin(yaw / 2), np.cos(yaw / 2)
            self.tf_broadcaster.sendTransform(t)

    def on_scan(self, msg: LaserScan):
        if 'scan_frame' not in self.seen:
            self.seen.update(scan_frame=msg.header.frame_id, range_min=msg.range_min,
                             range_max=msg.range_max, angle_min=msg.angle_min,
                             angle_increment=msg.angle_increment, beams=len(msg.ranges))
            self.get_logger().info(
                f'scan frame "{msg.header.frame_id}", {len(msg.ranges)} beams, '
                f'range [{msg.range_min}, {msg.range_max}] m')
        if self.lidar_frame and msg.header.frame_id != self.lidar_frame:
            self.mapper.stats.dropped_frame_mismatch += 1
            return
        scan = Scan(angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                    range_min=msg.range_min, range_max=msg.range_max,
                    ranges=np.asarray(msg.ranges, dtype=float))
        self.mapper.add_scan(stamp_to_sec(msg.header.stamp), msg.header.frame_id, scan)
        self.step()

    def lookup_body_from_lidar(self, frame_id: str, stamp: float):
        # scan-time body->lidar extrinsic from TF; never falls back to latest or an assumed offset
        try:
            t = self.tf_buffer.lookup_transform(self.body_frame, frame_id,
                                                Time(nanoseconds=round(stamp * 1e9)))
        except TransformException as e:
            self.get_logger().warning(f'missing TF {self.body_frame} <- {frame_id} at {stamp:.3f}: {e}',
                                      throttle_duration_sec=5.0)
            return None
        tr, q = t.transform.translation, t.transform.rotation
        return pose3d(tr.x, tr.y, tr.z, *rpy_from_quaternion(q.x, q.y, q.z, q.w))

    def step(self, flush: bool = False):
        if self.mapper.step(self.now_sec(), flush=flush):
            self.dirty = True

    def on_publish_timer(self):
        self.step()
        if self.dirty:
            self.publish_map()

    def publish_map(self):
        msg = OccupancyGrid()
        last = self.mapper.last_integrated
        msg.header.stamp = Time(nanoseconds=round(last * 1e9)).to_msg() if last else self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(self.grid.resolution)
        msg.info.width, msg.info.height = self.grid.width, self.grid.height
        msg.info.origin.position.x = float(self.grid.origin_x)
        msg.info.origin.position.y = float(self.grid.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', to_occupancy_data(self.grid))
        self.map_pub.publish(msg)
        self.dirty = False

    def log_stats(self):
        s = self.mapper.stats
        self.get_logger().info(
            f'processed {s.processed_scans} | missing_pose {s.dropped_no_pose} | missing_tf '
            f'{s.dropped_missing_tf} | off_map {s.dropped_off_map} | frame_mismatch '
            f'{s.dropped_frame_mismatch} | out_of_order {s.dropped_out_of_order} | '
            f'pending {self.mapper.pending()}')

    def save(self) -> str:
        save_map(self.save_prefix, self.grid, self.config, self.mapper.stats, self.map_frame, extra={
            'inputs': {'scan_topic': self.scan_topic, 'pose_topic': self.pose_topic,
                       'body_frame': self.body_frame, **self.seen},
            'map_topic': self.map_topic,
            'scan_stamps': {'first': self.mapper.first_integrated, 'last': self.mapper.last_integrated},
            'ignored_pose_samples': self.mapper.ignored_poses,
            'pending_scans_at_save': self.mapper.pending(),
        })
        return self.save_prefix

    def on_save(self, request, response):
        if not self.save_prefix:
            response.success, response.message = False, 'save_prefix parameter is empty'
            return response
        self.step()
        try:
            self.save()
        except OSError as e:
            self.get_logger().error(f'saving map to {self.save_prefix} failed: {e}')
            response.success, response.message = False, f'save failed: {e}'
            return response
        response.success, response.message = True, f'saved {self.save_prefix}.pgm/.yaml/_manifest.json'
        return response

    def shutdown(self):
        self.step(flush=True)
        self.log_stats()
        if self.save_prefix:
            try:
                self.save()
                self.get_logger().info(f'saved {self.save_prefix}.pgm/.yaml/_manifest.json')
            except OSError as e:
                self.get_logger().error(f'saving map to {self.save_prefix} failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = PythonGrid()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
