"""Offline connectivity test. Never drives a robot or reads the two-level route."""

from pathlib import Path
import argparse
import pickle
import sys
import tempfile
import numpy as np
import open3d as o3d

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root.parent))
import plan

parser = argparse.ArgumentParser()
parser.add_argument(
    "--cross", action="store_true", help="close the upper north and lower south ramps"
)
args = parser.parse_args()
plan.RES = 0.30 if args.cross else 0.25
from steering import RMIN

cloud = o3d.io.read_point_cloud(str(root / "parking_garage.pcd"))
points = np.asarray(cloud.points)
if len(points) != 697553 or not np.isfinite(points).all():
    raise ValueError("Expected the complete EasyNav point cloud")
with tempfile.TemporaryDirectory() as folder:
    plan.DATA = Path(folder)
    # The input has already been voxelized by EasyNav. Preserve single returns.
    plan.rasterize = lambda pts: (pts + [0, 0, plan.SHIFT]).astype(np.float32)
    data = plan.build(points)
    if args.cross:
        # Block only the unused ramp midsections in the PCT cost volume.
        cost, _, _, height, _ = data["data"]
        y = (np.arange(cost.shape[2]) - cost.shape[2] // 2) * plan.RES + data["center"][
            1
        ]
        h = height - plan.SHIFT
        cost[((h > 3.1) & (h < 3.9) & (y > 6)) | ((h > 0.8) & (h < 1.6) & (y < -6))] = (
            50
        )
        with open(plan.DATA / "garage.pickle", "wb") as f:
            pickle.dump(data, f)
    path = plan.plan(data, (0.0, 0.0, 0.0), (0.0, 0.0, 4.7), save=False)
diff = np.diff(path, axis=0)
xy = diff[:, :2]
a, b = xy[:-1], xy[1:]


def norm(x):
    return np.linalg.norm(x, axis=1)


curvature = (
    2
    * np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
    / (norm(a) * norm(b) * norm(a + b))
)
radius = 1 / np.max(curvature)
if (
    not np.isfinite(path).all()
    or abs(diff[:, 2]).max() > 0.2
    or not np.any(abs(path[:, 2] - 2.35) < 0.05)
):
    raise ValueError("Discontinuous floor transition")
print(
    f"{len(path)} points, {norm(diff).sum():.2f} m, peak vertical step {abs(diff[:, 2]).max():.3f} m"
)
print(f"Minimum sampled radius {radius:.3f} m. Vehicle minimum {RMIN:.3f} m.")
print("Offline PCT path only. No tracking commands.")
np.savetxt(
    root / ("cross_candidate.csv" if args.cross else "candidate.csv"),
    path,
    delimiter=",",
    header="x,y,z",
)
