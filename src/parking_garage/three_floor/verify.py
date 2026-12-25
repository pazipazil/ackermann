"""Post-run acceptance checks. No ROS dependencies or command publishers."""

import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial import cKDTree
from terrain import LEVELS, select


def verify(folder):
    path, obs, control = [
        np.loadtxt(folder / f"{name}.csv", delimiter=",")
        for name in ["drive", "truth", "tracking"]
    ]
    xyz = obs[:, 1:4]
    dist, index = cKDTree(path[:, :3]).query(xyz)
    custom = (folder / "goal.json").exists()
    target = (
        json.loads((folder / "goal.json").read_text())
        if custom
        else dict(floor=3, x=0, y=0, yaw_deg=180)
    )
    floor = target["floor"]
    goal = np.linalg.norm(xyz[-1, :2] - [target["x"], target["y"]])
    stopped = xyz[obs[:, 0] > obs[-1, 0] - 0.45]
    drift = np.linalg.norm(stopped - stopped[-1], axis=1).max()
    err_yaw = np.degrees(
        np.angle(np.exp(1j * (obs[-1, 4] - np.deg2rad(target["yaw_deg"] % 360))))
    )
    ramps = select(path, floor - 1)
    crossings = []
    for i, ramp in enumerate(ramps):
        lo, hi = LEVELS[i : i + 2]
        on = (xyz[:, 2] > lo + 0.4) & (xyz[:, 2] < hi - 0.4)
        if not on.any():
            raise ValueError("Missing crossing")
        crossings.append(float(np.median(xyz[on, 1])))
        if abs(crossings[-1] - ramp.entry[1]) > 0.4:
            raise ValueError("Wrong ramp")
    middle = (xyz[:, 2] > 2.25) & (xyz[:, 2] < 2.45)
    middle_heading = np.unwrap(obs[middle, 4])
    turn = np.degrees(np.ptp(middle_heading)) if len(middle_heading) else 0.0
    switch = len(crossings) == 2 and np.sign(crossings[0]) != np.sign(crossings[1])
    checks = dict(
        start=np.linalg.norm(xyz[0] - path[0, :3]) < 0.15,
        continuous=np.max(np.linalg.norm(np.diff(xyz, axis=0), axis=1)) < 0.25,
        progress=index[-1] >= len(path) - 7 and np.diff(index).min() > -5,
        route=dist.max() < 0.5,
        goal=goal < 0.25 and abs(xyz[-1, 2] - LEVELS[floor - 1]) < 0.10,
        heading=abs(err_yaw) < 20,
        parked=obs[-1, 0] - control[-1, 0] > 0.5 and len(stopped) >= 4 and drift < 0.02,
    )
    if not custom:
        checks["turns"] = turn > (150 if switch else 335)
    result = dict(
        passed=all(checks.values()),
        checks={k: bool(v) for k, v in checks.items()},
        ramp_y_m=crossings,
        middle_yaw_span_deg=turn,
        planned_m=np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1).sum(),
        measured_m=np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum(),
        min_planned_radius_m=1 / max(abs(path[:, 4])) if np.any(path[:, 4]) else None,
        peak_route_distance_m=dist.max(),
        p95_route_distance_m=np.percentile(dist, 95),
        end_xyz_m=xyz[-1].tolist(),
        goal_xy_error_m=goal,
        yaw_error_deg=err_yaw,
        stop_drift_m=drift,
    )
    if (folder / "crate").exists():
        # Conservative circular cover of the crate and three vehicle disks.
        near = obs[obs[:, 3] < 0.5]
        forward = np.c_[np.cos(near[:, 4]), np.sin(near[:, 4])]
        gap = (
            min(
                np.linalg.norm(
                    near[:, 1:3] + offset * forward - [-3.89, 4.31], axis=1
                ).min()
                for offset in (-0.02, 0.29, 0.60)
            )
            - 0.42
            - 0.40
        )
        result["crate_clearance_estimate_m"] = gap
        result["checks"]["crate"] = bool(gap > 0 and (folder / "original.csv").exists())
        result["passed"] = all(result["checks"].values())
    report = json.dumps(result, indent=2)
    print(report)
    (folder / "report.json").write_text(report + "\n")
    return result["passed"]


if __name__ == "__main__":
    sys.exit(0 if verify(Path(sys.argv[1])) else 1)
