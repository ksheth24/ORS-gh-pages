"""
estimation/slam_backend.py
GTSAM 2D landmark SLAM backend wrapper.
"""

from typing import Optional
import gtsam
from gtsam import symbol, Pose2, Point2, Rot2
import numpy as np

from common.types import MeasurementRecord, VesselState


class LandmarkSLAMBackend:
    """GTSAM landmark factor graph solver for multi-robot state estimation."""

    def __init__(self):
        self.graph = gtsam.NonlinearFactorGraph()
        self.initials = gtsam.Values()
        self.results: Optional[gtsam.Values] = None

    def add_prior(self, char: str, step: int, state: VesselState, sigmas=(0.1, 0.1, 0.05)):
        key = symbol(char, step)
        pose = Pose2(state.x, state.y, state.yaw)
        self.graph.add(gtsam.PriorFactorPose2(key, pose, gtsam.noiseModel.Diagonal.Sigmas(np.array(sigmas))))
        self.initials.insert(key, pose)

    def add_odometry(self, char: str, from_step: int, to_step: int, rel_pose: Pose2, sigmas=(0.2, 0.2, 0.1)):
        k1, k2 = symbol(char, from_step), symbol(char, to_step)
        self.graph.add(gtsam.BetweenFactorPose2(k1, k2, rel_pose, gtsam.noiseModel.Diagonal.Sigmas(np.array(sigmas))))
        self.initials.insert(k2, self.initials.atPose2(k1).compose(rel_pose))

    def add_measurement(self, char: str, step: int, meas: MeasurementRecord, sigmas=(0.05, 0.2)):
        if not meas.detected or np.isnan(meas.range_m):
            return
        p_key, l_key = symbol(char, step), symbol('l', meas.landmark_id)
        self.graph.add(gtsam.BearingRangeFactor2D(
            p_key, l_key, Rot2(meas.bearing_rad), meas.range_m, gtsam.noiseModel.Diagonal.Sigmas(np.array(sigmas))
        ))
        if not self.initials.exists(l_key):
            p = self.initials.atPose2(p_key)
            lx = p.x() + meas.range_m * np.cos(p.theta() + meas.bearing_rad)
            ly = p.y() + meas.range_m * np.sin(p.theta() + meas.bearing_rad)
            self.initials.insert(l_key, Point2(lx, ly))

    def optimize(self) -> gtsam.Values:
        self.results = gtsam.LevenbergMarquardtOptimizer(self.graph, self.initials).optimize()
        return self.results
