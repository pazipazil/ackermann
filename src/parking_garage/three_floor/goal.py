"""Plan one user-selected deck pose from the known 1F spawn."""

import argparse
import json
import tempfile
from pathlib import Path
import numpy as np
import open3d as o3d
from terrain import ROOT, LEVELS, clearance, select
from route import build


def destination(floor, x, y, degrees):
    if floor not in (1, 2, 3) or not np.isfinite([x, y, degrees]).all():
        raise ValueError("请选择 1、2 或 3 层和有限坐标")
    if abs(x) > 20 or abs(y) > 16:
        raise ValueError("目标在车库范围外")
    if floor == 1 and np.hypot(x, y) < 0.5:
        raise ValueError("目标过于接近起点，请选择至少 0.5 米外的目标")
    return (x, y, np.deg2rad(degrees % 360))


def generate(points, folder, floor, x, y, degrees):
    goal = destination(floor, x, y, degrees)
    z = LEVELS[floor - 1]
    if floor == 1:
        # Same-deck search needs no ramp selection.
        ref = np.array([[0.0, 0.0, 0.0], [x, y, z]])
    else:
        import plan

        with tempfile.TemporaryDirectory() as tmp:
            plan.DATA = Path(tmp)
            plan.RES = 0.25
            plan.rasterize = lambda pts: (pts + [0, 0, plan.SHIFT]).astype(np.float32)
            data = plan.build(points)
            # Only the ramp sequence comes from PCT. If GPMP jumps between
            # overlapping decks, retry with a central waypoint on the same floor.
            for end in [(x, y, z), (0.0, 0.0, z)]:
                try:
                    ref = plan.plan(data, (0.0, 0.0, 0.0), end, save=False)
                    if (
                        abs(ref[-1, 2] - z) > 0.22
                        or np.max(abs(np.diff(ref[:, 2]))) > 0.2
                    ):
                        raise ValueError("PCT 未找到连续的跨层路线")
                    select(ref, floor - 1)
                    break
                except (ValueError, RuntimeError) as exc:
                    if end == (0.0, 0.0, z):
                        raise
                    print("PCT 重试选坡，最终停车目标保持不变", exc)
        np.savetxt(folder / "candidate.csv", ref, delimiter=",", header="x,y,z")
    path = build(ref, points, goal=goal, floor=floor)
    np.savetxt(folder / "drive.csv", path, delimiter=",", header="x,y,z,yaw,k")
    (folder / "goal.json").write_text(
        json.dumps(dict(floor=floor, x=x, y=y, yaw_deg=degrees)) + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("floor", type=int, choices=(1, 2, 3))
    parser.add_argument("pose", nargs="*", type=float)
    args = parser.parse_args()
    points = np.asarray(
        o3d.io.read_point_cloud(str(ROOT / "parking_garage.pcd")).points
    )
    if not args.pose:
        from pick import choose

        args.pose = choose(args.floor, clearance(points, args.floor - 1, []))
    if len(args.pose) != 3:
        parser.error("需要 X Y 航向角(度)")
    print("目标", args.floor, *args.pose, flush=True)
    generate(points, args.folder, args.floor, *args.pose)
