from dataclasses import dataclass
import numpy as np
from coop_slam_mapping.grid import Grid, MapConfig, Scan, pose2d, pose3d, update, update_3d, world_to_cell
from coop_slam_mapping.pose_interpolation import interpolate_pose


@dataclass
class RunData:
    processed_scans: int = 0
    dropped_no_pose: int = 0 # scan time outside the pose buffer
    dropped_off_map: int = 0 # lidar position outside the grid
    dropped_frame_mismatch: int = 0 # message frame_id differs from the configured one
    dropped_missing_tf: int = 0 # body->lidar transform unavailable at the scan stamp
    dropped_out_of_order: int = 0 # scan stamp not newer than the last integrated scan


def process_scan(grid, stamp, scan, pose_stamps, poses, T_body_from_lidar, config, stats) -> bool:
    # integrate one scan using the pose at its stamp. returns True if integrated

    pose = interpolate_pose(pose_stamps, poses, stamp)
    if pose is None:
        stats.dropped_no_pose += 1 # counted, never replaced by the latest pose
        return False
    T_map_from_lidar = pose2d(*pose) @ T_body_from_lidar
    return integrate(grid, scan, T_map_from_lidar, config, stats)

def process_scan_3d(grid, stamp, scan, pose_stamps, poses, tilts, T_body_from_lidar, config, stats) -> bool:
    # like process_scan, but with z/roll/pitch too; T_body_from_lidar is 4x4
    pose = interpolate_pose(pose_stamps, poses, stamp)
    if pose is None:
        stats.dropped_no_pose += 1
        return False
    z, roll, pitch = interpolate_pose(pose_stamps, tilts, stamp)  # same linear interpolation
    x, y, yaw = pose
    T_map_from_lidar = pose3d(x, y, z, roll, pitch, yaw) @ T_body_from_lidar
    if world_to_cell(grid, T_map_from_lidar[0, 3], T_map_from_lidar[1, 3]) is None:
        stats.dropped_off_map += 1
        return False
    update_3d(grid, scan, T_map_from_lidar, config)
    stats.processed_scans += 1
    return True

def integrate(grid, scan, T_map_from_lidar, config, stats) -> bool:
    # off-map check + update + counting; shared by the replay loop and the ROS node
    col = int(np.floor((T_map_from_lidar[0, 2] - grid.origin_x) / grid.resolution))
    row = int(np.floor((T_map_from_lidar[1, 2] - grid.origin_y) / grid.resolution))
    if not (0 <= col < grid.width and 0 <= row < grid.height):
        stats.dropped_off_map += 1
        return False
    update(grid, scan, T_map_from_lidar, config)
    stats.processed_scans += 1
    return True


def run(grid, scans, pose_stamps, poses, body_from_lidar, config=None) -> RunData:
    stats = RunData()
    T_body_from_lidar = pose2d(*body_from_lidar)
    for stamp, scan in sorted(scans, key=lambda s: s[0]):
        process_scan(grid, stamp, scan, pose_stamps, poses, T_body_from_lidar, config, stats)
    return stats