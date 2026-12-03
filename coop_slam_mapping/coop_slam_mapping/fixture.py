import numpy as np
from dataclasses import dataclass
from coop_slam_mapping.grid import Scan

# lidar mounted 0.5 m forward of the body center, no rotation. (x, y, yaw)
BODY_FROM_LIDAR = (0.5, 0.0, 0.0)


@dataclass
class WallFixture:
    name: str
    timestamp: float # seconds
    boat_pose: tuple[float, float, float] # x, y, yaw in the map
    expected_lidar_xy: tuple[float, float] # hand-computed: boat + yaw*(0.5, 0)
    wall_axis: str # x or y: which coordinate the wall fixes
    wall_value: float # wall is the line axis = value
    wall_distance: float #computed distance from lidar to wall


WALL_FIXTURES = [
    WallFixture(name="wall_y8_yaw90", timestamp=10.0, boat_pose=(5.05, 2.0, np.pi / 2), expected_lidar_xy=(5.05, 2.5),
                wall_axis="y", wall_value=8.0, wall_distance=5.5), # 8.0 - 2.5
    WallFixture(name="wall_x8_yaw0", timestamp=11.0, boat_pose=(2.0, 3.05, 0.0), expected_lidar_xy=(2.5, 3.05), 
                wall_axis="x", wall_value=8.0, wall_distance=5.5), # 8.0 - 2.5
]


def make_fixture_scan(fx: WallFixture, half_fov_deg: int = 30) -> Scan:
    # fake scan of a flat wall: range = distance / cos(angle)
    angles = np.deg2rad(np.arange(-half_fov_deg, half_fov_deg + 1, 1.0))
    return Scan(angle_min=angles[0], angle_increment=np.deg2rad(1.0), range_min=0.1, range_max=10.0, ranges=fx.wall_distance / np.cos(angles))