"""Track the three-deck route using lidar, IMU and wheel odometry."""

import sys
import json
import time
import contextlib
from pathlib import Path
import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from scipy.spatial import cKDTree
from terrain import ROOT

sys.path.insert(0, str(ROOT.parent))
from localize import Localizer
from steering import RMIN

clock = time.monotonic


def replan_target(filename):
    f = Path(filename).with_name("goal.json")
    if not f.exists():
        return {}
    target = json.loads(f.read_text())
    return dict(
        floor=target["floor"],
        goal=(target["x"], target["y"], np.deg2rad(target["yaw_deg"] % 360)),
    )


def main():
    path = np.loadtxt(
        sys.argv[1] if len(sys.argv) > 1 else ROOT / "drive.csv", delimiter=","
    )
    loc = Localizer(
        o3d.io.read_point_cloud(str(ROOT / "parking_garage.pcd")).voxel_down_sample(0.1)
    )
    loc.xyz = np.zeros(3)
    rclpy.init()
    n = rclpy.create_node("deck_driver")
    pub = n.create_publisher(Twist, "/cmd_vel", 1)
    fresh = np.zeros(3)
    hits = None

    def imu(m):
        loc.orient(m.orientation)
        fresh[0] = clock()

    def odom(m):
        loc.advance(m)
        fresh[1] = clock()

    def scan(m):
        nonlocal hits
        if not fresh[0]:
            return
        p = read_points_numpy(m, field_names=["x", "y", "z"], skip_nans=True)
        # The open top deck has too few vertical surfaces within 8 m.
        radius = 22.0 if loc.xyz[2] > 4.5 else 8.0
        hits = loc.scan(p[np.linalg.norm(p, axis=1) < radius])
        fresh[2] = clock()

    n.create_subscription(Imu, "/imu/data", imu, 5)
    n.create_subscription(Odometry, "/odom_wheel", odom, 10)
    n.create_subscription(PointCloud2, "/points_raw", scan, 1)
    i = 0
    last = 0
    moved = clock()
    checked = False
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            t = clock()
            if t - last < 0.05:
                continue
            last = t
            if t - min(fresh) > 0.55 or loc.inliers < 120:
                pub.publish(Twist())
                if t - moved > 10:
                    raise RuntimeError("sensor timeout")
                continue
            if not checked:
                if loc.updates < 5:
                    continue
                checked = True
                # Inspect the departure corridor before moving. Keep unknown
                # objects out of the static cloud used by ICP.
                above = hits[(hits[:, 2] > 0.2) & (hits[:, 2] < 0.78)]
                near = above[cKDTree(path[:135, :2]).query(above[:, :2])[0] < 0.48]
                new = near[loc.tree.query(near)[0] > 0.25]
                if len(new) >= 10:
                    from route import build

                    center = np.median(new[:, :2], axis=0)
                    radius = 0.48 + max(np.linalg.norm(new[:, :2] - center, axis=1))
                    if radius > 1.3:
                        raise RuntimeError("Departure corridor blocked")
                    cloud = o3d.io.read_point_cloud(str(ROOT / "parking_garage.pcd"))
                    with contextlib.redirect_stdout(sys.stderr):
                        print("Lidar detour", center, radius)
                        path = build(
                            path,
                            np.asarray(cloud.points),
                            **replan_target(
                                sys.argv[1] if len(sys.argv) > 1 else ROOT / "drive.csv"
                            ),
                            obstacles=[(*center, 0.0, radius)],
                        )
                    if len(sys.argv) > 1:
                        dst = Path(sys.argv[1])
                        dst.rename(dst.with_name("original.csv"))
                        np.savetxt(dst, path, delimiter=",", header="x,y,z,yaw,k")
                    continue
            j = max(0, i - 6)
            idx = j + np.argmin(np.linalg.norm(path[j : i + 25, :3] - loc.xyz, axis=1))
            if idx > i:
                moved = t
            i = max(i, idx)
            err = np.linalg.norm(path[idx, :3] - loc.xyz)
            if err > 0.5 or t - moved > 10:
                raise RuntimeError(f"lost route or stalled at {i} err {err}")
            dx, dy = path[min(i + 15, len(path) - 1), :2] - loc.xyz[:2]
            a = loc.yaw
            k = 2 * (dy * np.cos(a) - dx * np.sin(a)) / max(0.01, dx**2 + dy**2)
            end = np.linalg.norm(path[-1, :3] - loc.xyz)
            if i > len(path) - 10 and end < 0.105:
                return
            v = min(0.75 - 0.4 * max(abs(path[i : i + 24, 4])), max(0.12, end * 0.85))
            future = path[i + 6 : i + 43 : 3, :3]
            if len(future):
                dist, j = cKDTree(future[:, :2]).query(
                    hits[:, :2], distance_upper_bound=0.43
                )
                ok = dist < 0.43
                h = hits[ok, 2] - future[j[ok], 2]
                if np.count_nonzero((h > 0.16) & (h < 0.85)) >= 5:
                    v = 0.0
            cmd = Twist()
            cmd.linear.x = float(v)
            # Measured Gazebo understeer on the two 180-degree bends.
            cmd.angular.z = float(v * np.clip(1.32 * k, -0.99 / RMIN, 0.99 / RMIN))
            pub.publish(cmd)
            print(
                t,
                i,
                *loc.xyz,
                a,
                err,
                v,
                cmd.angular.z,
                loc.inliers,
                sep=",",
                flush=True,
            )
    finally:
        if rclpy.ok():
            pub.publish(Twist())
            n.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
