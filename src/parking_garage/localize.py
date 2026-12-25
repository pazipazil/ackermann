"""Local tracking in the recorded 3D cloud from a known B2 spawn."""

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


class Localizer:
    def __init__(self, cloud):
        self.xyz = np.array([30.30449, 0.0, -2.7])  # initial rear tyre contact
        self.rot = Rotation.from_euler("z", np.pi)
        self.t = None
        self.updates = 0
        self.inliers = 0
        cloud.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=0.32, max_nn=24)
        )
        self.points = np.asarray(cloud.points)
        self.normals = np.asarray(cloud.normals)
        self.tree = cKDTree(self.points)

    def orient(self, q):
        self.rot = Rotation.from_quat([q.x, q.y, q.z, q.w])

    def advance(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + 1e-9 * stamp.nanosec
        if self.t is not None and 0 < t - self.t < 0.25:
            speed = msg.twist.twist.linear.x
            if abs(speed) > 0.008:
                self.xyz += self.rot.apply([speed * (t - self.t), 0, 0])
        self.t = t

    def scan(self, points):
        # Rigid offset between the rear axle and laser from the car xacro.
        offset = self.rot.apply(
            [0.30449 - 0.07777, 0.00081, 0.054 + 0.3842 - 0.099]
        ) + [0, 0, 0.093]
        hits = self.rot.apply(points) + offset
        self.updates += 1
        if self.updates % 3 == 1:
            # Robust point-to-plane translation correction; IMU fixes attitude.
            sampled = hits[::9] + self.xyz
            dist, idx = self.tree.query(sampled, distance_upper_bound=0.39)
            ok = dist < 0.39
            normal = self.normals[idx[ok]]
            error = np.sum(normal * (self.points[idx[ok]] - sampled[ok]), axis=1)
            self.inliers = len(error)
            if self.inliers > 120:
                w = 1 / (1 + (error / 0.1) ** 2)
                mat = normal.T * w
                correction = np.linalg.solve(
                    mat @ normal + np.diag([14.0, 10.0, 8.0]), mat @ error
                )
                self.xyz += np.clip(correction * 0.33, -0.03, 0.03)
        return hits + self.xyz

    @property
    def yaw(self):
        return self.rot.as_euler("xyz")[2]
