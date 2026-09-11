#!/usr/bin/env python3
"""
scripts/generate_synthetic_dataset.py
Data generator: sweeps waypoints with heterogeneous boats, logs communication edges and observations.
"""

import math
from pathlib import Path
import numpy as np

from common.types import CandidateAction, VesselClass, VesselState
from envs.sim_marine import MarineEnvironment


def main():
    env = MarineEnvironment()
    steps = 500

    wps_3ft = [(-20.0, -20.0), (-20.0, 20.0), (20.0, 20.0), (20.0, -20.0)]
    wps_18in = [(-15.0, 0.0), (15.0, 0.0), (0.0, 15.0), (0.0, -15.0)]

    s_3ft = VesselState(-20.0, -20.0, 0.0, 1.5, 0.0, 0.0)
    s_18in = VesselState(-15.0, 0.0, math.pi / 2.0, 1.0, 0.0, 0.0)

    wp_idx_3ft, wp_idx_18in = 0, 0
    records = []

    print(f"Generating synthetic multi-robot dataset over {steps} steps...")

    for step in range(steps):
        t = step * env.dt

        # Advance waypoints upon arrival
        if math.hypot(wps_3ft[wp_idx_3ft][0] - s_3ft.x, wps_3ft[wp_idx_3ft][1] - s_3ft.y) < 2.0:
            wp_idx_3ft = (wp_idx_3ft + 1) % len(wps_3ft)
        if math.hypot(wps_18in[wp_idx_18in][0] - s_18in.x, wps_18in[wp_idx_18in][1] - s_18in.y) < 1.5:
            wp_idx_18in = (wp_idx_18in + 1) % len(wps_18in)

        act_3ft = CandidateAction(wps_3ft[wp_idx_3ft], 1.5, 2.0)
        act_18in = CandidateAction(wps_18in[wp_idx_18in], 1.0, 2.0)

        # Record landmark observations
        for lm in env.landmarks:
            records.append(env.get_ground_truth_observation(s_3ft, lm, VesselClass.HULL_3FT, t, "bbx_3ft"))
            records.append(env.get_ground_truth_observation(s_18in, lm, VesselClass.HULL_18IN, t, "stinger_18in"))

        # Step kinematics
        s_3ft = env.step_kinematics(s_3ft, act_3ft, VesselClass.HULL_3FT)
        s_18in = env.step_kinematics(s_18in, act_18in, VesselClass.HULL_18IN)

    out_file = Path(__file__).resolve().parent.parent / "data" / "synthetic_train.npz"
    out_file.parent.mkdir(exist_ok=True)

    np.savez_compressed(
        out_file,
        timestamps=np.array([r.timestamp for r in records]),
        vessel_ids=np.array([r.vessel_id for r in records]),
        landmark_ids=np.array([r.landmark_id for r in records]),
        range_m=np.array([r.range_m for r in records]),
        bearing_rad=np.array([r.bearing_rad for r in records]),
        detected=np.array([r.detected for r in records]),
    )
    print(f"Saved {len(records)} measurement records to {out_file}.")


if __name__ == "__main__":
    main()
