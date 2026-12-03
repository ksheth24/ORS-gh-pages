# ROS-independent scheduler for known-pose mapping

"""
Holds scans until a supplied pose newer than the scan stamp has arrived, then
integrates them in timestamp order with the pose interpolated at the scan
stamp. Never substitutes the latest pose for a missing one.
"""

import bisect
import heapq
from typing import Callable

import numpy as np

from coop_slam_mapping.grid import Grid, MapConfig, Scan, planar_from_3d
from coop_slam_mapping.replay import RunData, process_scan, process_scan_3d

# (lidar frame_id, stamp seconds) -> 4x4 T_body_from_lidar, or None if unavailable
ExtrinsicLookup = Callable[[str, float], np.ndarray | None]


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    # heading about map +z; roll and pitch are dropped by the planar map
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

def rpy_from_quaternion(x, y, z, w) -> tuple[float, float, float]:
    roll = float(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch = float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
    return roll, pitch, yaw_from_quaternion(x, y, z, w)

def planar(T: np.ndarray) -> tuple[float, float, float]:
    # 3x3 homogeneous 2D transform -> (x, y, yaw)
    return float(T[0, 2]), float(T[1, 2]), float(np.arctan2(T[1, 0], T[0, 0]))


class KnownPoseMapper:
    def __init__(self, grid: Grid, config: MapConfig, lookup_body_from_lidar: ExtrinsicLookup,
                 pose_timeout: float = 1.0):
        self.grid = grid
        self.config = config
        self.lookup_body_from_lidar = lookup_body_from_lidar
        self.pose_timeout = pose_timeout  # seconds to wait for a pose newer than a scan
        self.stats = RunData()
        self.pose_stamps: list[float] = []
        self.poses: list[tuple[float, float, float]] = []
        self.tilts: list[tuple[float, float, float]] = []  # (z, roll, pitch), same stamps as poses
        self.ignored_poses = 0            # pose samples not newer than the previous one
        self.last_processed : float | None = None # newest scan
        self.last_integrated: float | None = None
        self.first_integrated: float | None = None
        self._pending: list = []          # heap of (stamp, seq, frame_id, scan)
        self._seq = 0

    def add_pose(self, stamp, x, y, yaw, z=0.0, roll=0.0, pitch=0.0) -> None:
        if self.pose_stamps and stamp <= self.pose_stamps[-1]:
            self.ignored_poses += 1
            return
        self.pose_stamps.append(stamp)
        self.poses.append((x, y, yaw))
        self.tilts.append((z, roll, pitch))

    def add_scan(self, stamp: float, frame_id: str, scan: Scan) -> None:
        heapq.heappush(self._pending, (stamp, self._seq, frame_id, scan))
        self._seq += 1  # tie-break equal stamps by arrival so ordering is deterministic

    def pending(self) -> int:
        return len(self._pending)

    def step(self, now: float, flush: bool = False) -> int:
        # integrate every scan whose pose is resolvable; returns how many were integrated
        done = 0
        while self._pending:
            stamp = self._pending[0][0]
            if self.last_processed is not None and stamp <= self.last_processed:
                heapq.heappop(self._pending)
                self.stats.dropped_out_of_order += 1
                continue
            pose_ready = bool(self.pose_stamps) and stamp <= self.pose_stamps[-1]
            if not pose_ready and not flush and now - stamp <= self.pose_timeout:
                break  # wait for a pose after this stamp; later scans wait behind it
            _, _, frame_id, scan = heapq.heappop(self._pending)
            if not pose_ready:
                self.stats.dropped_no_pose += 1
                continue
            T_body_from_lidar = self.lookup_body_from_lidar(frame_id, stamp)
            if T_body_from_lidar is None:
                self.stats.dropped_missing_tf += 1
                continue
            if self.config.tilt_filter:
                integrated = process_scan_3d(self.grid, stamp, scan, self.pose_stamps, self.poses, self.tilts,
                                             T_body_from_lidar, self.config, self.stats)
            else:
                integrated = process_scan(self.grid, stamp, scan, self.pose_stamps, self.poses,
                                          planar_from_3d(T_body_from_lidar), self.config, self.stats)
            self.last_processed = stamp
            if integrated:
                done += 1
                self.last_integrated = stamp
                if self.first_integrated is None:
                    self.first_integrated = stamp
        self._prune_poses()
        return done

    def _prune_poses(self) -> None:
        # later scans are newer than last_integrated, so keep one sample at or before it
        if self.last_processed is None:
            return
        i = bisect.bisect_right(self.pose_stamps, self.last_processed) - 1
        if i > 1000:
            del self.pose_stamps[:i]
            del self.poses[:i]
            del self.tilts[:i]
