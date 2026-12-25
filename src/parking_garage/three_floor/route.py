import argparse
import sys
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
import numpy as np
import open3d as o3d
from terrain import ROOT, LEVELS, select, clearance, ORIGIN, RES
from hybrid import search, smooth, margin

sys.path.insert(0, str(ROOT.parent))
from steering import RMIN


def build(
    reference,
    points,
    start=(0.0, 0.0, np.pi / 2),
    goal=(0.0, 0.0, np.pi),
    obstacles=(),
    floor=3,
):
    links = select(reference, floor - 1)
    segments = []
    landings = []
    for level, z in enumerate(LEVELS[:floor]):
        d = clearance(points, level, links)
        for x, y, h, radius in obstacles:
            if abs(z - h) > 0.2:
                continue
            u, v = np.ogrid[: d.shape[0], : d.shape[1]]
            d = np.minimum(
                d, np.hypot(ORIGIN[0] + u * RES - x, ORIGIN[1] + v * RES - y) - radius
            )
        if level:
            r = links[level - 1]
            start = (*r.exit[:2], r.heading)
        if level < len(links):
            r = links[level]
            target = (*r.entry[:2], r.heading)
        else:
            target = goal
        print(
            "deck",
            level + 1,
            start,
            target,
            "margin",
            margin(d, np.array([start, target])),
        )
        flat = smooth(search(start, target, d), d)
        print("Clearance", margin(d, flat))
        landings.append(d)
        segments.append(np.c_[flat[:, :2], np.full(len(flat), z)])
        if level < len(links):
            segments.append(
                np.linspace(
                    r.entry, r.exit, round(np.linalg.norm(r.exit - r.entry) / 0.05) + 1
                )
            )
    xyz = np.vstack([part[:-1] for part in segments] + [segments[-1][-1]])
    pad = np.pad(xyz[:, :2], ((20, 20), (0, 0)), mode="reflect", reflect_type="odd")
    xyz[:, :2] = gaussian_filter1d(pad, 4.0, axis=0)[20:-20]
    dx, dy = np.gradient(xyz[:, :2], axis=0).T
    yaw = np.unwrap(np.arctan2(dy, dx))
    k = np.gradient(yaw) / np.hypot(dx, dy)
    print(
        "length",
        np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum(),
        "max k",
        max(abs(k)),
        np.argmax(abs(k)),
    )
    route = np.c_[xyz, yaw, k]
    if not np.isfinite(route).all() or max(abs(k)) > min(0.48, 0.9 / RMIN):
        raise ValueError("Curvature limit exceeded")
    for z, d in zip(LEVELS, landings):
        poses = route[np.isclose(xyz[:, 2], z)][:, [0, 1, 3]]
        if margin(d, poses) < 0.49:
            raise ValueError("Unsafe deck clearance")
    tree = cKDTree(points)
    for ramp in links:
        section = xyz[(xyz[:, 2] > ramp.entry[2]) & (xyz[:, 2] < ramp.exit[2])]
        if max(abs(section[:, 1] - ramp.entry[1])) + 0.55 > ramp.width / 2:
            raise ValueError("Ramp boundary violation")
        if tree.query(section)[0].max() > 0.19:
            raise ValueError("Missing ramp support")
        h = points[:, 2] - ramp.height(points[:, 0])
        if np.any(
            (h > 0.15)
            & (h < 0.85)
            & (abs(points[:, 1] - ramp.entry[1]) < 0.6)
            & (points[:, 0] > section[:, 0].min())
            & (points[:, 0] < section[:, 0].max())
        ):
            raise ValueError("Ramp obstruction")
    return route


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cross", action="store_true")
    args = parser.parse_args()
    prefix = "cross_" if args.cross else ""
    a = np.loadtxt(ROOT / (prefix + "candidate.csv"), delimiter=",")
    points = np.asarray(
        o3d.io.read_point_cloud(str(ROOT / "parking_garage.pcd")).points
    )
    if args.cross and [np.sign(r.entry[1]) for r in select(a)] != [1, -1]:
        raise ValueError("PCT did not switch sides")
    route = build(a, points)
    np.savetxt(
        ROOT / (prefix + "drive.csv"), route, delimiter=",", header="x,y,z,yaw,k"
    )
