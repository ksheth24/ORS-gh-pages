from dataclasses import dataclass, field
import numpy as np

@dataclass
class Grid:
    resolution: float # cell measures how many meters (0.1 x 0.1)
    origin_x: float # map-frame x of cell (0,0)
    origin_y: float # map-frame y of cell (0,0)
    width: int # number of colmns of map
    height: int # number of rows of map
    logodds: np.ndarray = field(init=False) # shape (height and width)
    observed: np.ndarray = field(init=False) # shape (same as above)

    def __post_init__(self):
        self.logodds = np.zeros((self.height, self.width))
        self.observed = np.zeros((self.height, self.width), dtype=bool)

@dataclass
class MapConfig:
    l_free: float = -0.4        # added to cells a ray passes through
    l_occ: float = 0.9          # added to the endpoint cell
    l_min: float = -5.0         # lower clamp
    l_max: float = 5.0          # upper clamp
    occ_threshold: float = 0.5  # > threshold = occupied, < -threshold = free
    clear_on_max_range: bool = True  # if there's no endpoint in the laser's scan, mark all cells in path clear
    # false = ignore the ray completely
    min_hit_range: float = 0.0  # hits closer than this (m) clear their ray but never mark occupied; 0 = off
    # filters near-boat returns (water when the hull tilts, the boat itself)

def world_to_cell(grid, x, y) -> tuple[int,int] | None:
    col = int(np.floor((x - grid.origin_x) / grid.resolution)) # finds column that each point is in
    row = int(np.floor((y - grid.origin_y) / grid.resolution)) # finds row that each point is in
    if 0 <= col < grid.width and 0 <= row < grid.height: # range check
        return col, row
    return None

def bresenham(cell1: tuple[int, int], cell2: tuple[int, int]) -> list[tuple[int, int]]: 
    # returns list of cells that are between two given cells in order
    x1, y1 = cell1
    x2, y2 = cell2

    distance_x = abs(x2 - x1)
    distance_y = abs(y2 - y1)

    # step direction in x axis
    if x2 - x1 > 0:
        step_x = 1
    else:
        step_x = -1
    
    #step direction in y axis
    if y2 - y1 > 0:
        step_y = 1
    else:
        step_y = -1

    error = distance_x - distance_y # error used in bresenham to prevent using slope - causes floating point issues

    cells = []
    while ((x1,y1) != (x2, y2)):
        cells.append((x1,y1))

        e2 = 2 * error # doubled so we never need fractions
        if e2 > -distance_y: # error says we are behind in x axis so step x
            error -= distance_y
            x1 += step_x
        if e2 < distance_x: # error says we are behind in y axis so step y
            error += distance_x
            y1 += step_y 
        # both ifs can fire = a diagonal step
    cells.append((x2,y2))
    return cells

@dataclass
class Scan:
    # used for ROS-independence; data of sensor_msgs/LaserScan
    angle_min: float # first angle in lidar frame (radians)
    angle_increment: float # radians between consecutive beams
    range_min: float # readings below this are invalid
    range_max: float # readings at/above this mean no obstacle
    ranges: np.ndarray # one distance (meters) per beam


def pose2d(x: float, y: float, yaw: float) -> np.ndarray:
    # 3x3 homogeneous transform: rotate by yaw (radians), then translate by (x, y)
    c = np.cos(yaw)
    s = np.sin(yaw)
    return np.array([[c, -s, x],
                     [s,  c, y],
                     [0.0, 0.0, 1.0]])


def _raw_cell(grid: Grid, x: float, y: float) -> tuple[int, int]:
    # finds cell for beam values - no bounds check so that scans with no return can still provide data about points inside bounds
    col = int(np.floor((x - grid.origin_x) / grid.resolution))
    row = int(np.floor((y - grid.origin_y) / grid.resolution))
    return col, row


def _add_evidence(grid: Grid, cell: tuple[int, int], delta: float, mapcfg: MapConfig) -> None:
    # add log-odds to a cell, clamp it, and mark it observed
    # off grid cells are skipped
    col, row = cell
    if 0 <= col < grid.width and 0 <= row < grid.height:
        new_value = grid.logodds[row, col] + delta # delta is value added to determine the value of a cell from multiple scans
        grid.logodds[row, col] = min(mapcfg.l_max, max(mapcfg.l_min, new_value))  # clamp - keeps it between max and min - makes it alterable after data changes
        grid.observed[row, col] = True


def update(grid: Grid, scan: Scan, T_map_from_lidar: np.ndarray, config: MapConfig | None = None) -> Grid:
    # integrate one scan into the grid; modifies it in place and returns it
    if config is None: # checks config
        config = MapConfig()

    # sensor origin in the map frame = translation part of the transform.
    origin_cell = _raw_cell(grid, T_map_from_lidar[0, 2], T_map_from_lidar[1, 2]) # gets cells of lidar position
    
    if not (0 <= origin_cell[0] < grid.width and 0 <= origin_cell[1] < grid.height):
        return grid  # sensor is off the map -- unresolved issue

    free_cells = [] # cells to mark free
    hit_cells = [] # cells to mark occupied

    for inc, beam_len in enumerate(scan.ranges):
        if np.isnan(beam_len) or beam_len < scan.range_min:
            continue # invalid reading: ignore

        is_hit = bool(np.isfinite(beam_len)) and beam_len < scan.range_max
        if is_hit:
            use_range = beam_len
        elif config.clear_on_max_range:
            use_range = scan.range_max # no return: clear out to max range
        else:
            continue # no return- ignore scan

        # calc endpoint in the lidar frame (x = r cos, y = r sin)
        theta = scan.angle_min + inc * scan.angle_increment # angle calc

        point_lidar = np.array([use_range * np.cos(theta), use_range * np.sin(theta), 1.0])
        
        # the map frame matrix
        point_map = T_map_from_lidar @ point_lidar
        '''
        [ c  -s  tx ]   [ x ]   [ c*x + (-s)*y + tx*1 ] = map frame x
        [ s   c  ty ] @ [ y ] = [ s*x +   c*y  + ty*1 ] = map frame y
        [ 0   0   1 ]   [ 1 ]   [ 0*x +   0*y  + 1*1  ]
        '''

        end_cell = _raw_cell(grid, point_map[0], point_map[1])
        line = bresenham(origin_cell, end_cell) 

        if is_hit:
            free_cells.extend(line[:-1]) # everything before the endpoint
            if beam_len >= config.min_hit_range:
                hit_cells.append(end_cell) # the endpoint; too-close hits are not obstacles
        else:
            free_cells.extend(line) # full beam is free

    for cell in free_cells:
        _add_evidence(grid, cell, config.l_free, config)
    for cell in hit_cells:
        _add_evidence(grid, cell, config.l_occ, config)
    return grid

def to_occupancy_data(grid: Grid) -> list[int]:
    # nav_msgs/OccupancyGrid data: -1 = unknown, 0..100 occupancy probability
    # converts current logodds and observed into occupancy grid format
    prob = 1.0 / (1.0 + np.exp(-grid.logodds)) # log-odds -> probability - sigmoid function
    data = np.round(prob * 100).astype(int) 
    data[~grid.observed] = -1 # never observed stays unknown
    return data.ravel().tolist()

