import bisect
import numpy as np

def interpolate_pose(stamps: list[float], poses: list[tuple[float, float, float]], t: float) -> tuple[float, float, float] | None:
    # gets pose (x, y, yaw) at time t from timestamp-sorted samples - helpful when delay in data arrival - will draw obstacles from new location, not location data was measured at
    if not stamps or t < stamps[0] or t > stamps[-1]:
        return None

    i = bisect.bisect_right(stamps, t) # bisect is a quick way to get the index right after value in stamps
    if i == len(stamps): # t equals the last stamp exactly
        return poses[-1]

    tA, tB = stamps[i - 1], stamps[i]
    xA, yA, yawA = poses[i - 1]
    xB, yB, yawB = poses[i]
    alpha = (t - tA) / (tB - tA) 
    dyaw = (yawB - yawA + np.pi) % (2 * np.pi) - np.pi
    return (xA + alpha * (xB - xA), yA + alpha * (yB - yA), yawA + alpha * dyaw)