import json
import os
from dataclasses import asdict
import numpy as np
from coop_slam_mapping.grid import Grid, MapConfig
from coop_slam_mapping.replay import RunData

OCCUPIED, FREE, UNKNOWN = 0, 254, 205


def grid_to_pixels(grid: Grid, config: MapConfig) -> np.ndarray:
    # (height, width) uint8 image
    img = np.full(grid.logodds.shape, UNKNOWN, dtype=np.uint8)
    seen = grid.observed
    img[seen & (grid.logodds > config.occ_threshold)] = OCCUPIED
    img[seen & (grid.logodds < -config.occ_threshold)] = FREE
    # observed but within +-occ_threshold stays UNKNOWN (too uncertain to call)
    return np.flipud(img) # top row of the image is highest y but log odds starts with lowest y


def save_map(prefix: str, grid: Grid, config: MapConfig, stats: RunData, frame_id: str = "map", extra: dict | None = None) -> None:
    """Writes prefix.pgm, prefix.yaml (map_server format), prefix_manifest.json and prefix_scores.npz."""
    os.makedirs(os.path.dirname(prefix) or ".", exist_ok=True)
    img = grid_to_pixels(grid, config)
    with open(prefix + ".pgm", "wb") as f:
        f.write(f"P5\n{grid.width} {grid.height}\n255\n".encode())
        f.write(img.tobytes())

    pgm_name = prefix.split("/")[-1] + ".pgm"
    with open(prefix + ".yaml", "w") as f:
        f.write(f"image: {pgm_name}\n")
        f.write("mode: trinary\n")
        f.write(f"resolution: {grid.resolution}\n")
        f.write(f"origin: [{grid.origin_x}, {grid.origin_y}, 0.0]\n")
        f.write("negate: 0\n")
        f.write("occupied_thresh: 0.65\n")
        f.write("free_thresh: 0.196\n")

    manifest = {
        "label": "known-pose mapping (supplied poses), not SLAM",
        "frame_id": frame_id,
        "width": grid.width, "height": grid.height,
        "resolution": grid.resolution,
        "bounds": {"x_min": grid.origin_x, "x_max": grid.origin_x + grid.width * grid.resolution, "y_min": grid.origin_y, "y_max": grid.origin_y + grid.height * grid.resolution},
        "config": asdict(config),
        "stats": asdict(stats),
    }
    np.savez_compressed(prefix + "_scores.npz", logodds=grid.logodds, observed=grid.observed)
    manifest["scores_file"] = prefix.split("/")[-1] + "_scores.npz"
    manifest.update(extra or {}) # caller-supplied inputs, e.g. topics, frames, revisions
    with open(prefix + "_manifest.json", "w") as f:
        json.dump(manifest, f, indent=2)