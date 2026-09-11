"""
planning/gnn_active_planner.py
GNN-grounded active trajectory planner for cooperative multi-robot teams.
"""

from typing import List, Tuple
import math
import numpy as np
import torch

from common.types import CandidateAction, VesselClass, VesselState
from models.neural_slam_gnn import NeuralSLAM_GNN


class GNNActivePlanner:
    """Selects cooperative exploration actions using GNN spatial message passing."""

    def __init__(self, gnn_model: NeuralSLAM_GNN):
        self.model = gnn_model

    @staticmethod
    def sample_candidate_actions(state: VesselState, vessel_class: VesselClass) -> List[CandidateAction]:
        """Generates a reachable candidate waypoint fan."""
        speed = 1.5 if vessel_class == VesselClass.HULL_3FT else 1.0
        angles = [-0.6, -0.3, 0.0, 0.3, 0.6]  # Heading offsets
        dist = speed * 2.0

        return [
            CandidateAction(
                target_waypoint=(state.x + dist * math.cos(state.yaw + da), state.y + dist * math.sin(state.yaw + da)),
                surge_speed=speed,
                lookahead_time=2.0,
            )
            for da in angles
        ]

    def select_best_joint_action(
        self,
        robot_nodes: List[Tuple[VesselState, VesselClass, np.ndarray]],
        edges: List[Tuple[int, int]],
    ) -> List[CandidateAction]:
        """
        Evaluates candidate action combinations using the GNN and picks optimal team actions.
        """
        # Node features: [x, y, yaw, surge, c_mast, c_max_u, c_turn, c_spray]
        node_feats = torch.tensor(
            [[s.x, s.y, s.yaw, s.surge_u, *cap] for s, _, cap in robot_nodes],
            dtype=torch.float32,
        )

        selected_actions = []
        for i, (state, vclass, _) in enumerate(robot_nodes):
            candidates = self.sample_candidate_actions(state, vclass)
            best_act = candidates[0]
            best_score = -float("inf")

            for act in candidates:
                act_feat = torch.zeros(len(robot_nodes), 3)
                act_feat[i] = torch.tensor([act.target_waypoint[0] - state.x, act.target_waypoint[1] - state.y, act.surge_speed])

                with torch.no_grad():
                    score, _, _ = self.model(node_feats, edges, act_feat)
                if score[i].item() > best_score:
                    best_score = score[i].item()
                    best_act = act

            selected_actions.append(best_act)

        return selected_actions
