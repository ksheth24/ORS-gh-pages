"""
common/types.py
Core data types for GNN-grounded cooperative Neural SLAM.
"""

from dataclasses import dataclass
from enum import Enum
from typing import List, Tuple
import numpy as np


class VesselClass(Enum):
    HULL_3FT = "HULL_3FT"    # High stability, elevated sensor mast, open-water anchor
    HULL_18IN = "HULL_18IN"  # Agile micro-USV, waterline sensor, spray prone


@dataclass
class VesselState:
    x: float
    y: float
    yaw: float
    surge_u: float
    sway_v: float
    yaw_rate_r: float


@dataclass
class CandidateAction:
    target_waypoint: Tuple[float, float]
    surge_speed: float
    lookahead_time: float


@dataclass
class Landmark:
    id: int
    position: np.ndarray  # (2,)
    landmark_type: str = "buoy"


@dataclass
class RobotNode:
    """GNN node representation for multi-robot spatial coordination."""
    robot_id: str
    state: VesselState
    vessel_class: VesselClass
    capability_vector: np.ndarray  # [z_mast, max_speed, turn_rate, spray_sensitivity]


@dataclass
class GraphMessage:
    """Compressed latent token exchanged between robots over graph edges E."""
    sender_id: str
    receiver_id: str
    latent_token: np.ndarray  # R^16 intention/belief embedding


@dataclass
class PredictedObservation:
    landmark_id: int
    p_detect: float
    predicted_cov: np.ndarray  # (2, 2)


@dataclass
class MeasurementRecord:
    timestamp: float
    vessel_id: str
    landmark_id: int
    range_m: float
    bearing_rad: float
    true_range_m: float
    true_bearing_rad: float
    detected: bool
