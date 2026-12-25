"""Gazebo-only survey. Model states steer the car, never generate map points."""

import math
import time
from pathlib import Path

import numpy as np
import rclpy
from cartographer_ros_msgs.srv import TrajectoryQuery, WriteState
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy

OUT = Path(__file__).resolve().parent / "data"


def main():
    rclpy.init()
    node = rclpy.create_node("garage_survey")
    cmd = node.create_publisher(Twist, "/cmd_vel", 10)
    poses = []
    scans = []
    stamps = []
    imu = []

    def orientation(m):
        q = m.orientation
        imu.append(
            [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, q.x, q.y, q.z, q.w]
        )

    node.create_subscription(Imu, "/imu/data", orientation, 50)

    def state(msg):
        if "ackermann_robot" in msg.name:
            p = msg.pose[msg.name.index("ackermann_robot")]
            q = p.orientation
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
            poses.append(
                (p.position.x, p.position.y, p.position.z, yaw, time.monotonic())
            )

    def cloud(msg):
        if msg.header.frame_id != "laser_link":
            raise ValueError(msg.header.frame_id)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamps and stamp - stamps[-1] < 0.14:
            return
        stamps.append(stamp)
        scans.append(
            read_points_numpy(msg, field_names=["x", "y", "z"], skip_nans=True)[
                ::3
            ].copy()
        )

    node.create_subscription(ModelStates, "/garage/model_states", state, 10)
    node.create_subscription(PointCloud2, "/points_raw", cloud, 10)
    start = time.monotonic()
    reported = -1
    try:
        query = node.create_client(TrajectoryQuery, "/trajectory_query")
        if not query.wait_for_service(timeout_sec=30):
            raise RuntimeError("Cartographer unavailable")
        while not poses or len(scans) < 4:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() - start > 30:
                raise RuntimeError("No Gazebo state or Cartographer scan")
        if abs(poses[-1][0]) > 0.4 or abs(poses[-1][1]) > 0.3:
            raise RuntimeError("Restart simulation at the B1 spawn")
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            x, y, z, yaw, t = poses[-1]
            if int(x) > reported:
                print(
                    "xyz/yaw",
                    np.round([x, y, z, yaw], 3),
                    "scans",
                    len(scans),
                    flush=True,
                )
                reported = int(x)
            if (
                abs(y) > 1.2
                or abs(yaw) > 0.6
                or time.monotonic() - t > 1
                or time.monotonic() - start > 140
            ):
                raise RuntimeError("Survey left the corridor, stalled or lost feedback")
            if x > 31:
                break
            msg = Twist()
            msg.linear.x = 0.74
            msg.angular.z = float(np.clip(-0.45 * y - 1.1 * yaw, -0.3, 0.3))
            cmd.publish(msg)
        cmd.publish(Twist())
        if abs(z + 2.7) > 0.12:
            raise RuntimeError("B2 not reached")
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        OUT.mkdir(exist_ok=True)
        result = query.call_async(TrajectoryQuery.Request(trajectory_id=0))
        rclpy.spin_until_future_complete(node, result, timeout_sec=15)
        track = []
        for m in result.result().trajectory:
            p = m.pose.position
            q = m.pose.orientation
            track.append(
                [
                    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    p.x,
                    p.y,
                    p.z,
                    q.x,
                    q.y,
                    q.z,
                    q.w,
                ]
            )
        (OUT / "route.csv").unlink(missing_ok=True)
        np.savez(
            OUT / "survey.npz",
            xyz=np.concatenate(scans),
            stamps=stamps,
            counts=list(map(len, scans)),
            track=track,
            imu=imu,
        )
        np.savetxt(
            OUT / "survey.csv", poses, delimiter=",", header="x,y,z,yaw,wall_time"
        )
        service = node.create_client(WriteState, "/write_state")
        if not service.wait_for_service(timeout_sec=5):
            raise RuntimeError("Missing /write_state")
        req = WriteState.Request(
            filename=str(OUT / "garage.pbstream"), include_unfinished_submaps=True
        )
        future = service.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done() or future.result().status.code:
            raise RuntimeError("Cartographer state export failed")
        print("Saved", len(scans), "lidar scans, Cartographer poses and pbstream")
    finally:
        cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
