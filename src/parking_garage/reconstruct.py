"""Reproject laser returns using one Cartographer trajectory snapshot."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"


def reconstruct():
    data = np.load(DATA / "survey.npz")
    trajectory = data["track"]
    t = trajectory[:, 0]
    if len(t) < 3 or (np.diff(t) <= 0).any():
        raise ValueError("Invalid trajectory timestamps")
    sensors = ET.parse(ROOT.parent / "ackermann_robot/xacro/sensors_3d.xacro")

    def origin(name):
        joint = sensors.find(f".//joint[@name='{name}']/origin")
        if np.any(np.fromstring(joint.get("rpy"), sep=" ")):
            raise ValueError("Expected parallel IMU and lidar axes")
        return np.fromstring(joint.get("xyz"), sep=" ")

    offset = origin("laser_joint") - origin("gyro_joint")
    # Transform each SLAM increment into its tracking frame, level roll
    # and pitch with the measured IMU attitude, keep Cartographer yaw.
    raw = Rotation.from_quat(trajectory[:, 4:])
    angles = raw.as_euler("xyz")
    imu = data["imu"]
    tilt = Slerp(imu[:, 0], Rotation.from_quat(imu[:, 1:]))(
        np.clip(t, imu[0, 0], imu[-1, 0])
    ).as_euler("xyz")
    angles[:, :2] = tilt[:, :2]
    angles[:, 2] -= angles[0, 2]
    aligned = Rotation.from_euler("xyz", angles)
    delta = np.diff(trajectory[:, 1:4], axis=0)
    local = raw[:-1].inv().apply(delta)
    level = aligned[:-1].apply(local)
    # Origin at the nominal rear tyre contact plane of the starting car.
    positions = np.vstack((np.zeros(3), np.cumsum(level, axis=0))) + [0, 0, 0.112]
    rotations = Slerp(t, aligned)
    np.save(DATA / "poses.npy", positions)
    frames = np.split(data["xyz"], np.cumsum(data["counts"])[:-1])
    hits = []
    for stamp, points in zip(data["stamps"], frames):
        if not t[0] <= stamp <= t[-1]:
            continue
        xyz = [np.interp(stamp, t, c) for c in positions.T]
        points = points[np.linalg.norm(points, axis=1) < 9]
        hits.append(rotations(stamp).apply(points + offset) + xyz)
    if len(hits) < 10:
        raise ValueError("Insufficient overlapping scans")
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.vstack(hits)))
    cloud = cloud.voxel_down_sample(0.04)
    if not o3d.io.write_point_cloud(str(DATA / "garage.pcd"), cloud):
        raise OSError("PCD export failed")
    print(
        len(hits),
        "scans,",
        len(cloud.points),
        "voxels. IMU endpoints:",
        positions[[0, -1]],
    )


if __name__ == "__main__":
    reconstruct()
