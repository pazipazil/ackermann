"""Cartographer survey -> PCT tomography and GPMP -> steering-limited spline."""

import pickle
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"
sys.path.insert(0, str(ROOT.parent / "PCT_planner"))
from run_ros2_interactive import PlanCfg, Tomogram, TomogramPlanner, _tomo_cfg

RES = 0.15
# The upstream height optimizer has a -1 m lower bound.
SHIFT = 4.0


def rasterize(points):
    # Aggregate 3D returns, preserving multiple heights in a single XY cell.
    from scipy.spatial import cKDTree

    pts = points[np.isfinite(points).all(axis=1)].copy()
    pts[:, 2] += SHIFT
    grid = np.rint(pts / [RES, RES, 0.06]).astype(int)
    keys, inv, counts = np.unique(grid, axis=0, return_inverse=True, return_counts=True)
    z = np.bincount(inv, weights=pts[:, 2]) / counts
    # Merge nearby returns from noisy repeats of a surface. Preserve vertical
    # structures by retaining their upper and lower bounds.
    xy = keys[:, :2]
    cuts = np.r_[
        0,
        np.flatnonzero(np.any(np.diff(xy, axis=0), axis=1) | (np.diff(z) > 0.14)) + 1,
        len(z),
    ]
    first = cuts[:-1]
    last = cuts[1:] - 1
    weights = np.add.reduceat(counts, first)
    means = np.add.reduceat(z * counts, first) / weights
    wall = z[last] - z[first] > 0.32
    valid = (weights >= 2) & ~wall
    merged = np.c_[xy[first[valid]] * RES, means[valid]]
    tree = cKDTree(merged)
    _, ids = tree.query(merged, k=9, distance_upper_bound=0.245)
    smooth = np.nanmedian(np.r_[merged[:, 2], np.nan][ids], axis=1)
    use = np.abs(smooth - merged[:, 2]) < 0.10
    merged[use, 2] = smooth[use]
    keep = np.repeat(wall, np.diff(cuts))
    return np.vstack((merged, np.c_[xy[keep] * RES, z[keep]])).astype(np.float32)


def build(points):
    pts = rasterize(points)
    scene = _tomo_cfg.SceneBuilding()
    from copy import deepcopy

    scene.map = deepcopy(scene.map)
    scene.trav = deepcopy(scene.trav)
    scene.map.resolution = RES
    scene.map.slice_dh = 0.4
    scene.trav.inflation = 0.32
    scene.trav.safe_margin = 0.28
    scene.trav.step_max = 0.09
    scene.trav.interval_min = 0.6
    tom = Tomogram(scene)
    center = np.round((pts.max(0)[:2] + pts.min(0)[:2]) / (2 * RES)) * RES
    dims = 2 * np.ceil(np.max(abs(pts[:, :2] - center), axis=0) / RES).astype(int) + 11
    h0 = np.floor(pts[:, 2].min() / 0.4) * 0.4 + 0.4
    layers = int(np.ceil((pts[:, 2].max() - h0) / 0.4)) + 3
    tom.initMappingEnv(center, *dims, layers, h0)
    cost, gx, gy, ground, ceiling, _ = tom.point2map(pts)
    cost[~np.isfinite(ground)] = 50
    data = {
        "data": np.stack([cost, gx, gy, ground, ceiling]),
        "center": center,
        "resolution": RES,
        "slice_h0": h0,
        "slice_dh": 0.4,
    }
    with open(DATA / "garage.pickle", "wb") as f:
        pickle.dump(data, f)
    print("tomogram", ground.shape, "valid cells", np.sum(cost <= 20))
    return data


def plan(data, start, goal, *, save=True):
    planner = TomogramPlanner(PlanCfg())
    planner.tomo_dir = str(DATA) + "/"
    planner.loadTomogram("garage")

    def layer(pos):
        j, i = planner.pos2idx(np.array(pos[:2])).astype(int)
        if not (0 <= i < planner.map_dim[0] and 0 <= j < planner.map_dim[1]):
            raise ValueError("Outside map")
        c, _, _, h, _ = data["data"][:, :, i, j]
        ok = np.flatnonzero((abs(h - SHIFT - pos[2]) < 0.22) & (c <= 20))
        if not len(ok):
            raise ValueError(f"No traversable cell at {pos}: {c} {h - SHIFT}")
        return min(ok, key=lambda k: (c[k], abs(h[k] - SHIFT - pos[2])))

    planner.start_idx[0] = layer(start)
    planner.end_idx[0] = layer(goal)
    print("slices", planner.start_idx[0], planner.end_idx[0])
    raw = planner.plan(np.array(start[:2]), np.array(goal[:2]))
    if raw is None:
        raise RuntimeError("No PCT route")
    raw[:, 2] -= SHIFT + 0.6
    if save:
        np.savetxt(DATA / "pct.csv", raw, delimiter=",", header="x,y,z")
    return raw


if __name__ == "__main__":
    # A failed rebuild must not leave a route associated with the old map.
    (DATA / "route.csv").unlink(missing_ok=True)
    points = np.asarray(o3d.io.read_point_cloud(str(DATA / "garage.pcd")).points)
    if len(points) < 1000:
        raise ValueError("Missing or empty lidar survey")
    data = build(points)
    from steering import optimize

    start = (-0.3, 0.0, 0.0)
    goal = (29.0, 3.4, -2.7)
    raw = plan(data, start, goal)
    path = optimize(raw, start, goal, data, SHIFT)
    np.savetxt(DATA / "route.csv", path, delimiter=",", header="x,y,z,yaw,curvature")
