"""
models/neural_slam_gnn.py
Graph Neural Network (GNN) for decentralized multi-robot active Neural SLAM.
Inspired by I-GBNet (Tzes et al., ICRA 2023) and Active Neural SLAM.
"""

from typing import List, Tuple
import torch
import torch.nn as nn


class GNNMessagePassingLayer(nn.Module):
    """Spatial message passing layer over dynamic communication topology G=(V, E)."""

    def __init__(self, node_dim: int = 32, edge_dim: int = 16):
        super().__init__()
        self.msg_net = nn.Sequential(nn.Linear(node_dim * 2, edge_dim), nn.ReLU())
        self.update_net = nn.Sequential(nn.Linear(node_dim + edge_dim, node_dim), nn.ReLU())

    def forward(self, h: torch.Tensor, edges: List[Tuple[int, int]]) -> torch.Tensor:
        """Passes compressed latent intention tokens m_ij between neighboring robots."""
        num_nodes = h.shape[0]
        agg_msgs = torch.zeros(num_nodes, self.msg_net[0].out_features if hasattr(self.msg_net[0], 'out_features') else 16, device=h.device)

        for src, dst in edges:
            msg = self.msg_net(torch.cat([h[src], h[dst]]))
            agg_msgs[dst] = agg_msgs[dst] + msg

        return self.update_net(torch.cat([h, agg_msgs], dim=-1))


class NeuralSLAM_GNN(nn.Module):
    """
    Action-conditioned Neural SLAM module:
    1. Encodes heterogeneous robot states & capabilities into node latents.
    2. Runs spatial GNN message passing over inter-robot communication links.
    3. Action-conditioned query head predicts future information gain and sensor quality.
    """

    def __init__(self, state_dim: int = 8, action_dim: int = 3, latent_dim: int = 32):
        super().__init__()
        self.node_encoder = nn.Sequential(nn.Linear(state_dim, latent_dim), nn.ReLU())
        self.gnn_layer = GNNMessagePassingLayer(node_dim=latent_dim, edge_dim=16)

        # Action-conditioned prediction heads
        self.info_gain_head = nn.Linear(latent_dim + action_dim, 1)        # Expected map entropy reduction
        self.p_detect_head = nn.Sequential(nn.Linear(latent_dim + action_dim, 1), nn.Sigmoid())  # Detection likelihood
        self.cov_head = nn.Linear(latent_dim + action_dim, 2)              # Measurement variance [log_var_r, log_var_b]

    def forward(self, node_features: torch.Tensor, edges: List[Tuple[int, int]], candidate_actions: torch.Tensor):
        """
        Forward pass:
          node_features: (N, state_dim) -> [x, y, yaw, surge, c_mast, c_max_u, c_turn, c_spray]
          edges: list of (i, j) active communication links
          candidate_actions: (N, action_dim) -> [target_dx, target_dy, target_speed]
        """
        h = self.node_encoder(node_features)
        h_coordinated = self.gnn_layer(h, edges)  # Spatial coordination via message passing

        query = torch.cat([h_coordinated, candidate_actions], dim=-1)
        expected_info = self.info_gain_head(query)
        p_detect = self.p_detect_head(query)
        cov_diag = torch.exp(self.cov_head(query))

        return expected_info, p_detect, cov_diag
