"""
envs/sim_marine.py
2D continuous marine environment with multi-robot communication topology.
"""

import math
from typing import List, Optional, Tuple
import numpy as np

from common.types import CandidateAction, Landmark, MeasurementRecord, VesselClass, VesselState


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class MarineEnvironment:
    """Simulates 2D vessel kinematics, dynamic communication graphs, and marine sensor degradation."""

    def __init__(self, landmarks: Optional[List[Landmark]] = None, dt: float = 0.1):
        self.landmarks = landmarks or [
            Landmark(id=i, position=np.array([x, y]))
            for i, (x, y) in enumerate(
                [(-15, -15), (0, -15), (15, -15), (-15, 0), (0, 0), (15, 0), (-15, 15), (0, 15), (15, 15)],
                start=1,
            )
        ]
        self.dt = dt

    def step_kinematics(self, state: VesselState, action: CandidateAction, vessel_class: VesselClass) -> VesselState:
        """3-DOF boat kinematic step towards candidate waypoint."""
        dx = action.target_waypoint[0] - state.x
        dy = action.target_waypoint[1] - state.y
        dist = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx) if dist > 0.1 else state.yaw
        yaw_err = wrap_angle(target_yaw - state.yaw)

        max_speed = 2.0 if vessel_class == VesselClass.HULL_3FT else 1.2
        speed = min(action.surge_speed, max_speed)
        yaw_rate = float(np.clip(1.5 * yaw_err, -1.2, 1.2))

        new_yaw = wrap_angle(state.yaw + yaw_rate * self.dt)
        new_x = state.x + speed * math.cos(new_yaw) * self.dt
        new_y = state.y + speed * math.sin(new_yaw) * self.dt
        return VesselState(new_x, new_y, new_yaw, speed, 0.0, yaw_rate)

    def get_ground_truth_observation(
        self, state: VesselState, landmark: Landmark, vessel_class: VesselClass, t: float = 0.0, vid: str = "boat"
    ) -> MeasurementRecord:
        """Perception model with FOV limits, range decay, and action-induced bow spray."""
        dx, dy = float(landmark.position[0]) - state.x, float(landmark.position[1]) - state.y
        true_r = math.hypot(dx, dy)
        true_b = wrap_angle(math.atan2(dy, dx) - state.yaw)

        in_fov = math.fabs(true_b) <= math.radians(60.0)
        max_r = 35.0 if vessel_class == VesselClass.HULL_3FT else 20.0

        # Action-induced bow spray on 18-in hull at speed
        spray_penalty = 0.6 if (vessel_class == VesselClass.HULL_18IN and state.surge_u > 1.0) else 0.0
        p_detect = max(0.0, 1.0 - (true_r / max_r) - spray_penalty) if (in_fov and true_r <= max_r) else 0.0
        detected = (p_detect > 0.0) and (np.random.rand() < p_detect)

        sigma_r = 0.1 + 0.01 * true_r + (0.3 if spray_penalty > 0 else 0.0)
        sigma_b = 0.02 + 0.001 * true_r

        noisy_r = max(0.01, true_r + np.random.normal(0.0, sigma_r)) if detected else float("nan")
        noisy_b = wrap_angle(true_b + np.random.normal(0.0, sigma_b)) if detected else float("nan")

        return MeasurementRecord(t, vid, landmark.id, noisy_r, noisy_b, true_r, true_b, detected)

    def get_communication_graph(self, robot_states: List[VesselState], max_comm_range: float = 35.0) -> List[Tuple[int, int]]:
        """Constructs communication edges E for multi-robot GNN message passing."""
        edges = []
        n = len(robot_states)
        for i in range(n):
            for j in range(i + 1, n):
                dist = math.hypot(robot_states[i].x - robot_states[j].x, robot_states[i].y - robot_states[j].y)
                if dist <= max_comm_range:
                    edges.extend([(i, j), (j, i)])
        return edges
