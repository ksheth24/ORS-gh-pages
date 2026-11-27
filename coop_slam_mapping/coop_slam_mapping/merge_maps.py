"""Combine maps saved by python_grid (e.g. one per boat) by adding their log-odds cell by cell."""
import argparse
import json
from dataclasses import fields

import numpy as np

from coop_slam_mapping.grid import Grid, MapConfig
from coop_slam_mapping.replay import RunData
from coop_slam_mapping.save_map import save_map


def load_map(prefix: str) -> tuple[Grid, dict]:
    # rebuild a Grid from <prefix>_manifest.json and <prefix>_scores.npz
    with open(prefix + "_manifest.json") as f:
        manifest = json.load(f)
    b = manifest["bounds"]
    grid = Grid(resolution=manifest["resolution"], origin_x=b["x_min"], origin_y=b["y_min"],
                width=manifest["width"], height=manifest["height"])
    scores = np.load(prefix + "_scores.npz")
    grid.logodds = scores["logodds"]
    grid.observed = scores["observed"]
    return grid, manifest


def merge(grids: list[Grid], config: MapConfig) -> Grid:
    # same cell = same spot only if every map shares size, resolution and origin
    first = grids[0]
    for g in grids[1:]:
        if (g.width, g.height) != (first.width, first.height) or not np.isclose(g.resolution, first.resolution) \
                or not np.isclose(g.origin_x, first.origin_x) or not np.isclose(g.origin_y, first.origin_y):
            raise ValueError("maps must share size, resolution and origin to be merged")
    out = Grid(first.resolution, first.origin_x, first.origin_y, first.width, first.height)
    for g in grids:
        out.logodds += g.logodds      # evidence adds up, like one boat seeing a cell twice
        out.observed |= g.observed    # seen by any boat = known
    np.clip(out.logodds, config.l_min, config.l_max, out=out.logodds)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="Merge maps saved by python_grid into one map.")
    ap.add_argument("inputs", nargs="+", help="save prefixes of the maps, e.g. ~/bags/maps/two_boat/stinger")
    ap.add_argument("-o", "--output", required=True, help="save prefix for the merged map")
    args = ap.parse_args(argv)

    loaded = [load_map(p) for p in args.inputs]
    frames = {m["frame_id"] for _, m in loaded}
    if len(frames) > 1:
        raise SystemExit(f"maps are in different frames {sorted(frames)}; they can't be added directly")
    config = MapConfig(**loaded[0][1]["config"])
    merged = merge([g for g, _ in loaded], config)
    stats = RunData(**{f.name: sum(m["stats"][f.name] for _, m in loaded) for f in fields(RunData)})
    save_map(args.output, merged, config, stats, frames.pop(), extra={"merged_from": args.inputs})
    print(f"saved {args.output}.pgm/.yaml/_manifest.json/_scores.npz from {len(args.inputs)} maps")